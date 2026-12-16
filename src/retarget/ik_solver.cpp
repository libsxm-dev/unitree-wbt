// 阻尼最小二乘逆运动学求解器（带关节限位的盒约束），复刻 GMR / mink 的做法。
//
// 每轮以增量 Δq 为变量：
//   H = Σ Jᵀ W² J + (damping + lm_damping · Σ‖W e‖²) · I
//   c = Σ Jᵀ W² e          解 H Δq = c
// 其中 e = [R_bᵀ(p_t − p_b); log(R_bᵀ R_t)]（机体系，目标减当前），
// J = diag(R_bᵀ, R_bᵀ) · J_world 是刚体的几何雅可比，线性化后 e_new ≈ e − J Δq，
// 因此最小化 ½ Σ‖W (e − J Δq)‖² 得到 H Δq = c。
// （mink 内部用 J_task = −J、c_task = −JᵀW²e、解 H Δq = −c_task，与上式等价。）
// 盒约束 0.95·(q_min − q) ≤ Δq ≤ 0.95·(q_max − q) 用 active-set 近似处理。
#include "retarget/ik_solver.h"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <mutex>

#include "common/logging.h"

namespace wbc::retarget {

namespace {

constexpr const char* kTag = "retarget";

// 高频路径的限频日志：同一类日志两次放行之间至少间隔 interval，并累计被省略的次数。
// IK 求解在 50 Hz 主循环上被反复调用（冷启动预热时单帧可达数百次），不限频会刷屏并拖慢主循环。
class FailureLog {
 public:
  explicit FailureLog(std::chrono::nanoseconds interval) : interval_(interval) {}

  bool allow() {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = std::chrono::steady_clock::now();
    if (last_ != std::chrono::steady_clock::time_point{} && now - last_ < interval_) {
      ++suppressed_;
      return false;
    }
    last_ = now;
    return true;
  }

  // 自上次放行以来被省略的次数；读取后清零。
  int64_t takeSuppressed() {
    std::lock_guard<std::mutex> lock(mutex_);
    const int64_t count = suppressed_;
    suppressed_ = 0;
    return count;
  }

 private:
  const std::chrono::nanoseconds interval_;
  std::mutex mutex_;
  std::chrono::steady_clock::time_point last_{};
  int64_t suppressed_ = 0;
};

constexpr auto kLogInterval = std::chrono::seconds(1);

FailureLog& choleskyFailureLog() {
  static FailureLog log(kLogInterval);
  return log;
}

FailureLog& solveEndLog() {
  static FailureLog log(kLogInterval);
  return log;
}

FailureLog& invalidInputLog() {
  static FailureLog log(kLogInterval);
  return log;
}

constexpr int kDim = G1Model::kDofCount;  // 35
constexpr int kRootDof = 6;
constexpr int kJointOffset = G1Model::kQposSize - G1Model::kJointCount;  // 关节角在 qpos 中的起点
constexpr int kTaskDim = 6;
constexpr int kMaxActiveSetRounds = 5;
constexpr double kBoundTolerance = 1e-9;
// 对角线上额外加的极小正则，保证 H 在阻尼为 0 时仍然正定。
constexpr double kRidge = 1e-9;
// 判定"越界"时忽略的数值噪声。
constexpr double kViolationTolerance = 1e-9;

using Matrix = std::array<std::array<double, kDim>, kDim>;
using Vector = std::array<double, kDim>;

// 一次正运动学的结果以及各关节在世界系下的转轴与原点。
struct Kinematics {
  std::vector<Vec3> positions;
  std::vector<Quat> orientations;
  std::array<Vec3, G1Model::kJointCount> joint_axis{};
  std::array<Vec3, G1Model::kJointCount> joint_origin{};
};

// 某个任务当前的 6 维误差（机体系）。
struct TaskError {
  Vec3 position;
  Vec3 orientation;
};

// 任务雅可比的非零列（根 6 列 + 根到该刚体链上的关节列）及其数值。
struct TaskJacobian {
  std::vector<int> columns;
  std::vector<std::array<double, kTaskDim>> values;  // 与 columns 一一对应
};

void computeKinematics(const G1Model& model, const std::array<double, G1Model::kQposSize>& qpos,
                       Kinematics& kin) {
  model.forwardKinematics(qpos, kin.positions, kin.orientations);
  const std::vector<G1Body>& bodies = model.bodies();
  for (int joint = 0; joint < G1Model::kJointCount; ++joint) {
    const int body = model.jointBody(joint);
    const Quat& orientation = kin.orientations[static_cast<std::size_t>(body)];
    kin.joint_axis[static_cast<std::size_t>(joint)] = rotate(orientation, bodies[body].axis);
    const std::size_t index = static_cast<std::size_t>(body);
    kin.joint_origin[static_cast<std::size_t>(joint)] = kin.positions[index];
  }
}

TaskError computeTaskError(const IkTask& task, const Kinematics& kin) {
  const std::size_t body = static_cast<std::size_t>(task.body);
  const Quat inverse_body = conjugate(kin.orientations[body]);
  TaskError error;
  error.position = rotate(inverse_body, task.target_position - kin.positions[body]);
  error.orientation = rotVecFromQuat(inverse_body * normalized(task.target_orientation));
  return error;
}

// 所有任务 6 维误差拼接后的未加权 L2 范数。
double computeError(const std::vector<IkTask>& tasks, const Kinematics& kin) {
  double sum = 0.0;
  for (const IkTask& task : tasks) {
    const TaskError error = computeTaskError(task, kin);
    sum += dot(error.position, error.position) + dot(error.orientation, error.orientation);
  }
  return std::sqrt(sum);
}

bool validateInputs(const G1Model& model, const std::vector<IkTask>& tasks,
                    const std::array<double, G1Model::kQposSize>& qpos, const IkOptions& options) {
  const bool qpos_ok = allFinite(qpos.data(), qpos.size());
  const int body_count = static_cast<int>(model.bodies().size());
  bool tasks_ok = true;
  for (const IkTask& task : tasks) {
    if (task.body < 0 || task.body >= body_count) {
      tasks_ok = false;
      break;
    }
    if (!isFinite(task.target_position) || !isFinite(task.target_orientation) ||
        !std::isfinite(task.position_weight) || !std::isfinite(task.orientation_weight)) {
      tasks_ok = false;
      break;
    }
  }
  const bool options_ok = std::isfinite(options.damping) && std::isfinite(options.lm_damping) &&
                          std::isfinite(options.limit_gain) && std::isfinite(options.tolerance) &&
                          options.damping >= 0.0 && options.lm_damping >= 0.0 &&
                          options.limit_gain > 0.0 && options.limit_gain <= 1.0 &&
                          options.tolerance >= 0.0;
  if (qpos_ok && tasks_ok && options_ok) {
    return true;
  }
  // 输入非法在主循环上会逐帧重复：限频记录，避免刷屏。
  if (invalidInputLog().allow()) {
    WBC_LOG_WARN(kTag,
                 "IK 输入非法（qpos 有限: {}，任务有效: {}，参数有效: {}；期间另有 {} 次未记录）",
                 qpos_ok, tasks_ok, options_ok, invalidInputLog().takeSuppressed());
  }
  return false;
}

// 收集根到该刚体链上的自由度列。
std::vector<int> collectChain(const G1Model& model, int body) {
  std::vector<int> chain;
  for (int current = body; current >= 0; current = model.bodies()[current].parent) {
    const int joint = model.bodies()[current].joint;
    if (joint >= 0) {
      chain.push_back(kRootDof + joint);
    }
  }
  for (int column = kRootDof - 1; column >= 0; --column) {
    chain.push_back(column);
  }
  return chain;
}

Vec3 unitVector(int index) {
  return {index == 0 ? 1.0 : 0.0, index == 1 ? 1.0 : 0.0, index == 2 ? 1.0 : 0.0};
}

// 某自由度在世界系下对刚体原点产生的线速度与角速度。
void worldColumn(int column, const Kinematics& kin, const Vec3& body_position, Vec3& linear,
                 Vec3& angular) {
  if (column < 3) {
    linear = unitVector(column);
    angular = {};
    return;
  }
  if (column < kRootDof) {
    // 根的角速度：v = ω × (p − p_root) = −(p − p_root) × ω。
    const Vec3 omega = unitVector(column - 3);
    linear = -cross(body_position - kin.positions[0], omega);
    angular = omega;
    return;
  }
  const std::size_t joint = static_cast<std::size_t>(column - kRootDof);
  angular = kin.joint_axis[joint];
  linear = cross(angular, body_position - kin.joint_origin[joint]);
}

// 把一个任务的 JᵀW²J 与 JᵀW²e 累加进 H 与 c，并累加 Σ‖W e‖²。
void accumulateTask(const IkTask& task, const TaskError& error, TaskJacobian& jacobian,
                    const Kinematics& kin, double& weighted_error_sum, Matrix& h, Vector& c) {
  const Quat inverse_body = conjugate(kin.orientations[static_cast<std::size_t>(task.body)]);
  const Vec3 body_position = kin.positions[static_cast<std::size_t>(task.body)];
  const double pw2 = task.position_weight * task.position_weight;
  const double rw2 = task.orientation_weight * task.orientation_weight;
  const double w2[kTaskDim] = {pw2, pw2, pw2, rw2, rw2, rw2};
  const double e[kTaskDim] = {error.position.x,    error.position.y,    error.position.z,
                              error.orientation.x, error.orientation.y, error.orientation.z};

  for (std::size_t a = 0; a < jacobian.columns.size(); ++a) {
    Vec3 linear;
    Vec3 angular;
    worldColumn(jacobian.columns[a], kin, body_position, linear, angular);
    // 世界系几何雅可比左乘 diag(R_bᵀ, R_bᵀ)。
    linear = rotate(inverse_body, linear);
    angular = rotate(inverse_body, angular);
    jacobian.values[a] = {linear.x, linear.y, linear.z, angular.x, angular.y, angular.z};
  }

  for (std::size_t a = 0; a < jacobian.columns.size(); ++a) {
    const int ca = jacobian.columns[a];
    double gradient = 0.0;
    for (int k = 0; k < kTaskDim; ++k) {
      gradient += w2[k] * jacobian.values[a][k] * e[k];
    }
    c[ca] += gradient;
    for (std::size_t b = 0; b < jacobian.columns.size(); ++b) {
      const int cb = jacobian.columns[b];
      double block = 0.0;
      for (int k = 0; k < kTaskDim; ++k) {
        block += w2[k] * jacobian.values[a][k] * jacobian.values[b][k];
      }
      h[ca][cb] += block;
    }
  }
  for (int k = 0; k < kTaskDim; ++k) {
    weighted_error_sum += w2[k] * e[k] * e[k];
  }
}

// 原地 Cholesky 分解（A = L·Lᵀ）并回代求解 A·x = b；A 不正定时返回 false。
bool choleskySolve(Matrix& a, Vector& b) {
  for (int i = 0; i < kDim; ++i) {
    for (int j = 0; j <= i; ++j) {
      double sum = a[i][j];
      for (int k = 0; k < j; ++k) {
        sum -= a[i][k] * a[j][k];
      }
      if (i == j) {
        if (!(sum > 0.0) || !std::isfinite(sum)) {
          return false;
        }
        a[i][i] = std::sqrt(sum);
      } else {
        a[i][j] = sum / a[j][j];
      }
    }
  }
  for (int i = 0; i < kDim; ++i) {
    double sum = b[i];
    for (int k = 0; k < i; ++k) {
      sum -= a[i][k] * b[k];
    }
    b[i] = sum / a[i][i];
  }
  for (int i = kDim - 1; i >= 0; --i) {
    double sum = b[i];
    for (int k = i + 1; k < kDim; ++k) {
      sum -= a[k][i] * b[k];
    }
    b[i] = sum / a[i][i];
  }
  return true;
}

// 盒约束下的求解：先解无约束，把越界的变量固定在边界后对剩余自由变量重解，
// 最多 kMaxActiveSetRounds 轮；最后再整体截断一次作为保险。
bool solveBoxConstrained(const Matrix& h, const Vector& c, const Vector& lower, const Vector& upper,
                         Vector& dq) {
  // 0 = 自由，-1 = 固定在下界，+1 = 固定在上界。
  std::array<int, kDim> state{};
  for (int round = 0; round < kMaxActiveSetRounds; ++round) {
    Matrix a = h;
    Vector b{};
    for (int i = 0; i < kDim; ++i) {
      b[i] = c[i];
    }
    for (int i = 0; i < kDim; ++i) {
      if (state[i] == 0) {
        continue;
      }
      const double bound = state[i] < 0 ? lower[i] : upper[i];
      // 固定变量 i 的贡献移到右端：H_ff·Δq_f = c_f − H_fa·bound（用原始 h，不能用已清零的副本）。
      for (int k = 0; k < kDim; ++k) {
        if (state[k] == 0) {
          b[k] -= h[k][i] * bound;
        }
      }
      for (int k = 0; k < kDim; ++k) {
        a[i][k] = 0.0;
        a[k][i] = 0.0;
      }
      a[i][i] = 1.0;
      b[i] = bound;
    }
    if (!choleskySolve(a, b)) {
      return false;
    }
    dq = b;

    bool violated = false;
    for (int i = 0; i < kDim; ++i) {
      if (state[i] != 0) {
        continue;
      }
      if (dq[i] < lower[i] - kViolationTolerance) {
        state[i] = -1;
        violated = true;
      } else if (dq[i] > upper[i] + kViolationTolerance) {
        state[i] = 1;
        violated = true;
      }
    }
    if (!violated) {
      break;
    }
  }
  for (int i = 0; i < kDim; ++i) {
    dq[i] = clampValue(dq[i], lower[i], upper[i]);
  }
  return true;
}

// 计算每个自由度的盒约束；未激活的自由度固定为 0。
void computeBounds(const G1Model& model, const std::array<double, G1Model::kQposSize>& qpos,
                   const std::array<bool, kDim>& active_dofs, double limit_gain, Vector& lower,
                   Vector& upper) {
  const double inf = std::numeric_limits<double>::infinity();
  for (int i = 0; i < kDim; ++i) {
    lower[i] = 0.0;
    upper[i] = 0.0;
    if (!active_dofs[i]) {
      continue;
    }
    if (i < kRootDof) {
      lower[i] = -inf;
      upper[i] = inf;
      continue;
    }
    const int joint = i - kRootDof;
    const double q = qpos[static_cast<std::size_t>(kJointOffset + joint)];
    lower[i] = limit_gain * (model.jointLower(joint) - q);
    upper[i] = limit_gain * (model.jointUpper(joint) - q);
    if (lower[i] > upper[i]) {
      // 当前关节角已在限位之外：上下界倒置，改为固定到较近一侧的界，把关节拉回限位内。
      lower[i] = upper[i];
    }
  }
}

// 把增量积分到 qpos：关节角相加后 clamp，根位置相加，四元数左乘 exp(ω)。
void integrate(const G1Model& model, const Vector& dq, const std::array<bool, kDim>& active_dofs,
               std::array<double, G1Model::kQposSize>& qpos) {
  bool root_active = false;
  for (int i = 0; i < kRootDof; ++i) {
    root_active = root_active || active_dofs[i];
  }
  if (root_active) {
    qpos[0] += dq[0];
    qpos[1] += dq[1];
    qpos[2] += dq[2];
    const Quat rotation = quatFromRotVec({dq[3], dq[4], dq[5]});
    const Quat root = normalized({qpos[3], qpos[4], qpos[5], qpos[6]});
    const Quat updated = normalized(rotation * root);
    qpos[3] = updated.w;
    qpos[4] = updated.x;
    qpos[5] = updated.y;
    qpos[6] = updated.z;
  }
  for (int joint = 0; joint < G1Model::kJointCount; ++joint) {
    if (!active_dofs[kRootDof + joint]) {
      continue;
    }
    const std::size_t index = static_cast<std::size_t>(kJointOffset + joint);
    qpos[index] = clampValue(qpos[index] + dq[kRootDof + joint], model.jointLower(joint),
                             model.jointUpper(joint));
  }
}

}  // namespace

IkSolver::IkSolver(const G1Model& model) : model_(model) {}

bool IkSolver::solve(const std::vector<IkTask>& tasks, std::array<double, G1Model::kQposSize>& qpos,
                     const std::array<bool, G1Model::kDofCount>& active_dofs,
                     const IkOptions& options) {
  if (!validateInputs(model_, tasks, qpos, options)) {
    return false;
  }

  // 在副本上迭代，失败时保持调用方的 qpos 不变。
  std::array<double, G1Model::kQposSize> work = qpos;

  std::vector<TaskJacobian> jacobians;
  jacobians.reserve(tasks.size());
  for (const IkTask& task : tasks) {
    TaskJacobian jacobian;
    jacobian.columns = collectChain(model_, task.body);
    jacobian.values.resize(jacobian.columns.size());
    jacobians.push_back(std::move(jacobian));
  }

  Kinematics kin;
  computeKinematics(model_, work, kin);
  double previous_error = computeError(tasks, kin);

  for (int iteration = 0; iteration < options.max_iterations; ++iteration) {
    Matrix h{};
    Vector c{};
    double weighted_error_sum = 0.0;
    for (std::size_t i = 0; i < tasks.size(); ++i) {
      accumulateTask(tasks[i], computeTaskError(tasks[i], kin), jacobians[i], kin,
                     weighted_error_sum, h, c);
    }
    const double regularization = options.damping + options.lm_damping * weighted_error_sum;
    for (int i = 0; i < kDim; ++i) {
      h[i][i] += regularization + kRidge;
      if (!active_dofs[i]) {
        // 未激活的自由度：行列置零并用单位对角，解恒为 0。
        c[i] = 0.0;
        for (int k = 0; k < kDim; ++k) {
          h[i][k] = 0.0;
          h[k][i] = 0.0;
        }
        h[i][i] = 1.0;
      }
    }

    Vector lower;
    Vector upper;
    computeBounds(model_, work, active_dofs, options.limit_gain, lower, upper);
    Vector dq{};
    if (!solveBoxConstrained(h, c, lower, upper, dq)) {
      if (choleskyFailureLog().allow()) {
        WBC_LOG_ERROR(kTag, "IK 正规方程 Cholesky 分解失败（第 {} 轮；期间另有 {} 次失败未记录）",
                      iteration, choleskyFailureLog().takeSuppressed());
      }
      return false;
    }

    integrate(model_, dq, active_dofs, work);
    computeKinematics(model_, work, kin);
    const double error = computeError(tasks, kin);
    const double improvement = previous_error - error;
    previous_error = error;
    if (improvement < options.tolerance) {
      break;
    }
  }

  qpos = work;
  last_error_ = previous_error;
  if (solveEndLog().allow()) {
    WBC_LOG_DEBUG(kTag, "IK 结束：任务 {} 个，误差 {:.6f}（近 1 秒共 {} 次求解）", tasks.size(),
                  last_error_, solveEndLog().takeSuppressed() + 1);
  }
  return true;
}

}  // namespace wbc::retarget
