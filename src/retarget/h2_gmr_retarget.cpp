// 职责：GMR 风格的人体 → H2 运动重定向——目标准备、两张任务表依次求解、头部关节输出。
//
// 与 G1 版 gmr_retarget.cpp 的对应关系：
//   prepareTargets ↔ update_targets（坐标变换 + 缩放 + 偏置 + 落地）
//   retarget       ↔ retargetFullBody（先表 1 后表 2，warm start，冷启动预热）
//   Solver         ↔ IkSolver（同一套阻尼最小二乘 + 盒约束 active-set，改成运行期尺寸）
// 任务与选项沿用 ik_solver.h 中的 IkTask / IkOptions 数据结构，求解器本身不实例化 G1 版本。
#include "retarget/h2_gmr_retarget.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>

#include "common/logging.h"
#include "retarget/h2_model_data.h"
#include "retarget/ik_solver.h"

namespace wbc::retarget {

namespace {

using h2_gmr_config::MatchEntry;

constexpr const char* kLogTag = "retarget";
constexpr int kQpos = H2Model::kQposSize;
constexpr int kDof = H2Model::kDofCount;
constexpr int kJointOffset = kQpos - H2Model::kJointCount;
constexpr int kRootDof = 6;

static_assert(H2GmrRetargeter::kJointCount == H2Model::kJointCount, "关节数量不一致");
static_assert(H2GmrRetargeter::kHeadPitchJoint == H2Model::kHeadPitchJoint, "head_pitch 序号不一致");
static_assert(H2GmrRetargeter::kHeadYawJoint == H2Model::kHeadYawJoint, "head_yaw 序号不一致");
static_assert(h2_gmr_config::kIkMatchTable1.size() == h2_gmr_config::kIkMatchTable2.size(),
              "两张任务表必须一一对应");

// 冷启动预热：构造或 reset() 之后的第一帧，把常规求解序列（表 1 → 表 2）重复最多
// kWarmupMaxCycles 轮，直到相邻两轮的结果变化小于 kWarmupTolerance。
// 原因与 G1 版相同：每帧的常规求解本身就是这个序列，稳态是它的不动点。
constexpr int kWarmupMaxCycles = 200;
constexpr double kWarmupTolerance = 1e-6;
// 上肢重定向：自然姿态的关节角每帧（主循环 50 Hz）最多变化这么多弧度（约 2.5 rad/s）。
constexpr double kMaxPoseStep = 0.05;


// 相邻两轮求解结果的最大变化量（38 维 qpos 逐维比较）。
double maxAbsChange(const std::array<double, kQpos>& before,
                    const std::array<double, kQpos>& after) {
  double change = 0.0;
  for (std::size_t i = 0; i < before.size(); ++i) {
    change = std::max(change, std::fabs(after[i] - before[i]));
  }
  return change;
}

// 坐标变换并缩放后的人体关节（偏置与落地之前）。
struct AlignedJoint {
  bool valid = false;
  Vec3 aligned_position;  // Pico → 机器人坐标
  Quat aligned_orientation;
  Vec3 scaled_position;   // 以骨盆为基准缩放后
};

// 同一条警告每秒最多打印一次，避免 50 Hz 主循环刷屏。
bool shouldLogWarning() {
  static std::chrono::steady_clock::time_point last{};
  const auto now = std::chrono::steady_clock::now();
  if (now - last < std::chrono::seconds(1)) {
    return false;
  }
  last = now;
  return true;
}

bool isValidJoint(const vr::BodyState& body, int joint) {
  const Vec3& position = body.positions[static_cast<std::size_t>(joint)];
  const Quat& orientation = body.orientations[static_cast<std::size_t>(joint)];
  return isFinite(position) && isFinite(orientation) && dot(orientation, orientation) > 1e-12;
}

// 关节在缩放表中的系数；不在表中返回 0。
double scaleFor(int joint) {
  for (const h2_gmr_config::ScaleEntry& entry : h2_gmr_config::kHumanScaleTable) {
    if (entry.joint == joint) {
      return entry.scale;
    }
  }
  return 0.0;
}

// 关节在任务表 1 中的偏置；找不到返回 nullptr。
const MatchEntry* findTableEntry(int joint) {
  for (const MatchEntry& entry : h2_gmr_config::kIkMatchTable1) {
    if (entry.human_joint == joint) {
      return &entry;
    }
  }
  return nullptr;
}

// Pico → 机器人坐标变换，再以骨盆为基准按身高缩放。
bool alignAndScale(const vr::BodyState& body, double scale_ratio,
                   std::array<AlignedJoint, vr::kBodyJointCount>& joints) {
  if (!body.present) {
    if (shouldLogWarning()) {
      WBC_LOG_WARN(kLogTag, "H2 重定向：全身动捕数据缺失，跳过重定向");
    }
    return false;
  }
  for (const h2_gmr_config::ScaleEntry& entry : h2_gmr_config::kHumanScaleTable) {
    if (!isValidJoint(body, entry.joint)) {
      if (shouldLogWarning()) {
        WBC_LOG_WARN(kLogTag, "H2 重定向：人体关节 {} 的位姿无效，跳过重定向", entry.joint);
      }
      return false;
    }
  }

  const Quat& align = gmr_config::kAlignRotation;
  const Vec3& translation = gmr_config::kAlignTranslation;
  for (int joint = 0; joint < vr::kBodyJointCount; ++joint) {
    joints[static_cast<std::size_t>(joint)].valid = false;
  }
  for (const h2_gmr_config::ScaleEntry& entry : h2_gmr_config::kHumanScaleTable) {
    AlignedJoint& out = joints[static_cast<std::size_t>(entry.joint)];
    out.aligned_position = rotate(align, body.positions[entry.joint]) + translation;
    out.aligned_orientation = normalized(align * body.orientations[entry.joint]);
    out.valid = true;
  }

  // p_s = s_root · p_root' + s_k · (p_k' − p_root')：基准项始终用骨盆的缩放系数，
  // 相对项用各关节自己的缩放系数（手臂 0.8 与骨盆 0.9 不同，不能混用）。
  const AlignedJoint& root = joints[vr::kPelvis];
  const Vec3 scaled_root = root.aligned_position * (scaleFor(vr::kPelvis) * scale_ratio);
  for (const h2_gmr_config::ScaleEntry& entry : h2_gmr_config::kHumanScaleTable) {
    AlignedJoint& out = joints[static_cast<std::size_t>(entry.joint)];
    const double scale = entry.scale * scale_ratio;
    out.scaled_position = scaled_root + (out.aligned_position - root.aligned_position) * scale;
  }
  return true;
}

// 叠加各任务的旋转/位置偏置：q_t = q ⊗ rot_offset，p_t = p_s + R(q_t) · pos_offset。
void applyOffsets(const std::array<AlignedJoint, vr::kBodyJointCount>& joints,
                  std::array<Vec3, vr::kBodyJointCount>& positions,
                  std::array<Quat, vr::kBodyJointCount>& orientations) {
  for (int joint = 0; joint < vr::kBodyJointCount; ++joint) {
    const AlignedJoint& in = joints[static_cast<std::size_t>(joint)];
    const MatchEntry* entry = findTableEntry(joint);
    if (!in.valid || entry == nullptr) {
      continue;
    }
    Quat& orientation = orientations[static_cast<std::size_t>(joint)];
    orientation = normalized(in.aligned_orientation * entry->rotation_offset);
    positions[static_cast<std::size_t>(joint)] =
        in.scaled_position + rotate(orientation, entry->position_offset);
  }
}

// 按最低的脚落地：所有目标 z 减去最低脚 z。
void applyGroundOffset(std::array<Vec3, vr::kBodyJointCount>& positions) {
  const double lowest = std::min(positions[vr::kLeftFoot].z, positions[vr::kRightFoot].z);
  for (Vec3& position : positions) {
    position.z -= lowest;
  }
}

std::array<double, kQpos> standingQpos() {
  std::array<double, kQpos> qpos{};
  qpos[2] = kH2StandingRootPos[2];
  qpos[3] = 1.0;
  return qpos;
}

// 由正交基（基向量 x、y、z 在原坐标系下的分量）构造四元数。
Quat quatFromBasis(const Vec3& x, const Vec3& y, const Vec3& z) {
  const double m00 = x.x, m10 = x.y, m20 = x.z;
  const double m01 = y.x, m11 = y.y, m21 = y.z;
  const double m02 = z.x, m12 = z.y, m22 = z.z;
  const double trace = m00 + m11 + m22;
  Quat q;
  if (trace > 0.0) {
    const double s = std::sqrt(trace + 1.0) * 2.0;
    q = {0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s};
  } else if (m00 > m11 && m00 > m22) {
    const double s = std::sqrt(1.0 + m00 - m11 - m22) * 2.0;
    q = {(m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s};
  } else if (m11 > m22) {
    const double s = std::sqrt(1.0 + m11 - m00 - m22) * 2.0;
    q = {(m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s};
  } else {
    const double s = std::sqrt(1.0 + m22 - m00 - m11) * 2.0;
    q = {(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s};
  }
  return normalized(q);
}

// 变换到机器人坐标系、缩放、叠加偏置并落地之后的人体目标。
struct HumanTargets {
  std::array<AlignedJoint, vr::kBodyJointCount> joints;  // valid 标记该关节是否参与了重定向
  std::array<Vec3, vr::kBodyJointCount> positions;
  std::array<Quat, vr::kBodyJointCount> orientations;
};

// 对应 GMR 的 update_targets：坐标变换 + 缩放 + 偏置 + 落地。
bool prepareTargets(const vr::BodyState& body, double scale_ratio, HumanTargets& targets) {
  if (!alignAndScale(body, scale_ratio, targets.joints)) {
    return false;
  }
  applyOffsets(targets.joints, targets.positions, targets.orientations);
  applyGroundOffset(targets.positions);
  return true;
}

// 把任务表转换成求解器的任务列表。
template <std::size_t N>
bool buildTasks(const std::array<MatchEntry, N>& table, const HumanTargets& targets,
                std::vector<IkTask>& tasks) {
  const H2Model& model = H2Model::instance();
  tasks.clear();
  tasks.reserve(table.size());
  for (const MatchEntry& entry : table) {
    const int body = model.bodyIndex(entry.robot_frame);
    if (body < 0) {
      WBC_LOG_ERROR(kLogTag, "H2 任务表中的刚体 {} 不存在", entry.robot_frame);
      return false;
    }
    const std::size_t joint = static_cast<std::size_t>(entry.human_joint);
    if (!targets.joints[joint].valid) {
      WBC_LOG_ERROR(kLogTag, "H2 任务表中的人体关节 {} 没有经过坐标变换", entry.human_joint);
      return false;
    }
    IkTask task;
    task.body = body;
    task.target_position = targets.positions[joint];
    task.target_orientation = targets.orientations[joint];
    task.position_weight = entry.position_weight;
    task.orientation_weight = entry.orientation_weight;
    tasks.push_back(task);
  }
  return true;
}

}  // namespace

// ---------------------------------------------------------------------------
// 运行期尺寸的阻尼最小二乘 IK 求解器（IkSolver 的通用版本）。
//
// 每轮以增量 Δq 为变量：
//   H = Σ Jᵀ W² J + (damping + lm_damping · Σ‖W e‖²) · I
//   c = Σ Jᵀ W² e          解 H Δq = c
// 其中 e = [R_bᵀ(p_t − p_b); log(R_bᵀ R_t)]（机体系，目标减当前），
// J = diag(R_bᵀ, R_bᵀ) · J_world 是刚体的几何雅可比。
// 盒约束 0.95·(q_min − q) ≤ Δq ≤ 0.95·(q_max − q) 用 active-set 近似处理。
// 与 G1 版的差别只有两处：矩阵用一维数组按运行期维度分配（37 维），工作区跨调用复用。
// ---------------------------------------------------------------------------
struct H2GmrRetargeter::Solver {
  static constexpr int kTaskDim = 6;
  static constexpr int kMaxActiveSetRounds = 5;
  // 对角线上额外加的极小正则，保证 H 在阻尼为 0 时仍然正定。
  static constexpr double kRidge = 1e-9;
  // 判定"越界"时忽略的数值噪声。
  static constexpr double kViolationTolerance = 1e-9;

  using Qpos = std::array<double, H2Model::kQposSize>;
  using ActiveDofs = std::array<bool, H2Model::kDofCount>;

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

  explicit Solver(const H2Model& model)
      : model_(model),
        dim_(H2Model::kDofCount),
        h_(static_cast<std::size_t>(dim_) * static_cast<std::size_t>(dim_)),
        a_(static_cast<std::size_t>(dim_) * static_cast<std::size_t>(dim_)),
        c_(static_cast<std::size_t>(dim_)),
        b_(static_cast<std::size_t>(dim_)),
        lower_(static_cast<std::size_t>(dim_)),
        upper_(static_cast<std::size_t>(dim_)),
        dq_(static_cast<std::size_t>(dim_)),
        state_(static_cast<std::size_t>(dim_)) {}

  // 在 qpos 的基础上迭代求解（warm start：保留调用方传入的 qpos）。
  // 返回 true 表示求解正常结束（达到容差或用完迭代次数）。
  bool solve(const std::vector<IkTask>& tasks, Qpos& qpos, const ActiveDofs& active_dofs,
             const IkOptions& options) {
    if (!validateInputs(tasks, qpos, options)) {
      return false;
    }

    // 在副本上迭代，失败时保持调用方的 qpos 不变。
    Qpos work = qpos;

    jacobians_.resize(tasks.size());
    for (std::size_t i = 0; i < tasks.size(); ++i) {
      TaskJacobian& jacobian = jacobians_[i];
      collectChain(tasks[i].body, jacobian.columns);
      jacobian.values.resize(jacobian.columns.size());
    }

    computeKinematics(work);
    double previous_error = computeError(tasks);

    for (int iteration = 0; iteration < options.max_iterations; ++iteration) {
      std::fill(h_.begin(), h_.end(), 0.0);
      std::fill(c_.begin(), c_.end(), 0.0);
      double weighted_error_sum = 0.0;
      for (std::size_t i = 0; i < tasks.size(); ++i) {
        accumulateTask(tasks[i], computeTaskError(tasks[i]), jacobians_[i], weighted_error_sum);
      }
      const double regularization = options.damping + options.lm_damping * weighted_error_sum;
      for (int i = 0; i < dim_; ++i) {
        h_[index(i, i)] += regularization + kRidge;
        if (!active_dofs[static_cast<std::size_t>(i)]) {
          // 未激活的自由度：行列置零并用单位对角，解恒为 0。
          c_[static_cast<std::size_t>(i)] = 0.0;
          for (int k = 0; k < dim_; ++k) {
            h_[index(i, k)] = 0.0;
            h_[index(k, i)] = 0.0;
          }
          h_[index(i, i)] = 1.0;
        }
      }

      computeBounds(work, active_dofs, options.limit_gain);
      if (!solveBoxConstrained()) {
        if (shouldLogWarning()) {
          WBC_LOG_ERROR(kLogTag, "H2 IK 正规方程 Cholesky 分解失败（第 {} 轮）", iteration);
        }
        return false;
      }

      integrate(active_dofs, work);
      computeKinematics(work);
      const double error = computeError(tasks);
      const double improvement = previous_error - error;
      previous_error = error;
      if (improvement < options.tolerance) {
        break;
      }
    }

    qpos = work;
    last_error_ = previous_error;
    return true;
  }

  // 最近一次 solve 结束时的未加权误差范数。
  double lastError() const { return last_error_; }

 private:
  std::size_t index(int row, int column) const {
    return static_cast<std::size_t>(row) * static_cast<std::size_t>(dim_) +
           static_cast<std::size_t>(column);
  }

  // 正运动学，并记录各关节在世界系下的转轴与原点。
  void computeKinematics(const Qpos& qpos) {
    model_.forwardKinematics(qpos, positions_, orientations_);
    const std::vector<H2Body>& bodies = model_.bodies();
    for (int joint = 0; joint < H2Model::kJointCount; ++joint) {
      const std::size_t body = static_cast<std::size_t>(model_.jointBody(joint));
      joint_axis_[static_cast<std::size_t>(joint)] = rotate(orientations_[body], bodies[body].axis);
      joint_origin_[static_cast<std::size_t>(joint)] = positions_[body];
    }
  }

  TaskError computeTaskError(const IkTask& task) const {
    const std::size_t body = static_cast<std::size_t>(task.body);
    const Quat inverse_body = conjugate(orientations_[body]);
    TaskError error;
    error.position = rotate(inverse_body, task.target_position - positions_[body]);
    error.orientation = rotVecFromQuat(inverse_body * normalized(task.target_orientation));
    return error;
  }

  // 所有任务 6 维误差拼接后的未加权 L2 范数。
  double computeError(const std::vector<IkTask>& tasks) const {
    double sum = 0.0;
    for (const IkTask& task : tasks) {
      const TaskError error = computeTaskError(task);
      sum += dot(error.position, error.position) + dot(error.orientation, error.orientation);
    }
    return std::sqrt(sum);
  }

  bool validateInputs(const std::vector<IkTask>& tasks, const Qpos& qpos,
                      const IkOptions& options) const {
    const bool qpos_ok = allFinite(qpos.data(), qpos.size());
    const int body_count = static_cast<int>(model_.bodies().size());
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
    if (shouldLogWarning()) {
      WBC_LOG_WARN(kLogTag,
                   "H2 IK 输入非法（qpos 有限: {}，任务有效: {}，参数有效: {}）",
                   qpos_ok, tasks_ok, options_ok);
    }
    return false;
  }

  // 收集根到该刚体链上的自由度列。
  void collectChain(int body, std::vector<int>& chain) const {
    chain.clear();
    const std::vector<H2Body>& bodies = model_.bodies();
    for (int current = body; current >= 0; current = bodies[static_cast<std::size_t>(current)].parent) {
      const int joint = bodies[static_cast<std::size_t>(current)].joint;
      if (joint >= 0) {
        chain.push_back(kRootDof + joint);
      }
    }
    for (int column = kRootDof - 1; column >= 0; --column) {
      chain.push_back(column);
    }
  }

  static Vec3 unitVector(int axis_index) {
    return {axis_index == 0 ? 1.0 : 0.0, axis_index == 1 ? 1.0 : 0.0, axis_index == 2 ? 1.0 : 0.0};
  }

  // 某自由度在世界系下对刚体原点产生的线速度与角速度。
  void worldColumn(int column, const Vec3& body_position, Vec3& linear, Vec3& angular) const {
    if (column < 3) {
      linear = unitVector(column);
      angular = {};
      return;
    }
    if (column < kRootDof) {
      // 根的角速度：v = ω × (p − p_root) = −(p − p_root) × ω。
      const Vec3 omega = unitVector(column - 3);
      linear = -cross(body_position - positions_[0], omega);
      angular = omega;
      return;
    }
    const std::size_t joint = static_cast<std::size_t>(column - kRootDof);
    angular = joint_axis_[joint];
    linear = cross(angular, body_position - joint_origin_[joint]);
  }

  // 把一个任务的 JᵀW²J 与 JᵀW²e 累加进 H 与 c，并累加 Σ‖W e‖²。
  void accumulateTask(const IkTask& task, const TaskError& error, TaskJacobian& jacobian,
                      double& weighted_error_sum) {
    const std::size_t body = static_cast<std::size_t>(task.body);
    const Quat inverse_body = conjugate(orientations_[body]);
    const Vec3 body_position = positions_[body];
    const double pw2 = task.position_weight * task.position_weight;
    const double rw2 = task.orientation_weight * task.orientation_weight;
    const double w2[kTaskDim] = {pw2, pw2, pw2, rw2, rw2, rw2};
    const double e[kTaskDim] = {error.position.x,    error.position.y,    error.position.z,
                                error.orientation.x, error.orientation.y, error.orientation.z};

    for (std::size_t a = 0; a < jacobian.columns.size(); ++a) {
      Vec3 linear;
      Vec3 angular;
      worldColumn(jacobian.columns[a], body_position, linear, angular);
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
      c_[static_cast<std::size_t>(ca)] += gradient;
      for (std::size_t b = 0; b < jacobian.columns.size(); ++b) {
        const int cb = jacobian.columns[b];
        double block = 0.0;
        for (int k = 0; k < kTaskDim; ++k) {
          block += w2[k] * jacobian.values[a][k] * jacobian.values[b][k];
        }
        h_[index(ca, cb)] += block;
      }
    }
    for (int k = 0; k < kTaskDim; ++k) {
      weighted_error_sum += w2[k] * e[k] * e[k];
    }
  }

  // 原地 Cholesky 分解（a_ = L·Lᵀ）并回代求解 a_·x = b_；a_ 不正定时返回 false。
  bool choleskySolve() {
    for (int i = 0; i < dim_; ++i) {
      for (int j = 0; j <= i; ++j) {
        double sum = a_[index(i, j)];
        for (int k = 0; k < j; ++k) {
          sum -= a_[index(i, k)] * a_[index(j, k)];
        }
        if (i == j) {
          if (!(sum > 0.0) || !std::isfinite(sum)) {
            return false;
          }
          a_[index(i, i)] = std::sqrt(sum);
        } else {
          a_[index(i, j)] = sum / a_[index(j, j)];
        }
      }
    }
    for (int i = 0; i < dim_; ++i) {
      double sum = b_[static_cast<std::size_t>(i)];
      for (int k = 0; k < i; ++k) {
        sum -= a_[index(i, k)] * b_[static_cast<std::size_t>(k)];
      }
      b_[static_cast<std::size_t>(i)] = sum / a_[index(i, i)];
    }
    for (int i = dim_ - 1; i >= 0; --i) {
      double sum = b_[static_cast<std::size_t>(i)];
      for (int k = i + 1; k < dim_; ++k) {
        sum -= a_[index(k, i)] * b_[static_cast<std::size_t>(k)];
      }
      b_[static_cast<std::size_t>(i)] = sum / a_[index(i, i)];
    }
    return true;
  }

  // 盒约束下的求解：先解无约束，把越界的变量固定在边界后对剩余自由变量重解，
  // 最多 kMaxActiveSetRounds 轮；最后再整体截断一次作为保险。
  bool solveBoxConstrained() {
    // 0 = 自由，-1 = 固定在下界，+1 = 固定在上界。
    std::fill(state_.begin(), state_.end(), 0);
    for (int round = 0; round < kMaxActiveSetRounds; ++round) {
      a_ = h_;
      std::copy(c_.begin(), c_.end(), b_.begin());
      for (int i = 0; i < dim_; ++i) {
        if (state_[static_cast<std::size_t>(i)] == 0) {
          continue;
        }
        const double bound = state_[static_cast<std::size_t>(i)] < 0
                                 ? lower_[static_cast<std::size_t>(i)]
                                 : upper_[static_cast<std::size_t>(i)];
        // 固定变量 i 的贡献移到右端：H_ff·Δq_f = c_f − H_fa·bound（用原始 h_，不能用已清零的副本）。
        for (int k = 0; k < dim_; ++k) {
          if (state_[static_cast<std::size_t>(k)] == 0) {
            b_[static_cast<std::size_t>(k)] -= h_[index(k, i)] * bound;
          }
        }
        for (int k = 0; k < dim_; ++k) {
          a_[index(i, k)] = 0.0;
          a_[index(k, i)] = 0.0;
        }
        a_[index(i, i)] = 1.0;
        b_[static_cast<std::size_t>(i)] = bound;
      }
      if (!choleskySolve()) {
        return false;
      }
      dq_ = b_;

      bool violated = false;
      for (int i = 0; i < dim_; ++i) {
        if (state_[static_cast<std::size_t>(i)] != 0) {
          continue;
        }
        const double value = dq_[static_cast<std::size_t>(i)];
        if (value < lower_[static_cast<std::size_t>(i)] - kViolationTolerance) {
          state_[static_cast<std::size_t>(i)] = -1;
          violated = true;
        } else if (value > upper_[static_cast<std::size_t>(i)] + kViolationTolerance) {
          state_[static_cast<std::size_t>(i)] = 1;
          violated = true;
        }
      }
      if (!violated) {
        break;
      }
    }
    for (int i = 0; i < dim_; ++i) {
      dq_[static_cast<std::size_t>(i)] =
          clampValue(dq_[static_cast<std::size_t>(i)], lower_[static_cast<std::size_t>(i)],
                     upper_[static_cast<std::size_t>(i)]);
    }
    return true;
  }

  // 计算每个自由度的盒约束；未激活的自由度固定为 0。
  void computeBounds(const Qpos& qpos, const ActiveDofs& active_dofs, double limit_gain) {
    const double inf = std::numeric_limits<double>::infinity();
    for (int i = 0; i < dim_; ++i) {
      const std::size_t index_i = static_cast<std::size_t>(i);
      lower_[index_i] = 0.0;
      upper_[index_i] = 0.0;
      if (!active_dofs[index_i]) {
        continue;
      }
      if (i < kRootDof) {
        lower_[index_i] = -inf;
        upper_[index_i] = inf;
        continue;
      }
      const int joint = i - kRootDof;
      const double q = qpos[static_cast<std::size_t>(kJointOffset + joint)];
      lower_[index_i] = limit_gain * (model_.jointLower(joint) - q);
      upper_[index_i] = limit_gain * (model_.jointUpper(joint) - q);
      if (lower_[index_i] > upper_[index_i]) {
        // 当前关节角已在限位之外：上下界倒置，改为固定到较近一侧的界，把关节拉回限位内。
        lower_[index_i] = upper_[index_i];
      }
    }
  }

  // 把增量积分到 qpos：关节角相加后 clamp，根位置相加，四元数左乘 exp(ω)。
  void integrate(const ActiveDofs& active_dofs, Qpos& qpos) {
    bool root_active = false;
    for (int i = 0; i < kRootDof; ++i) {
      root_active = root_active || active_dofs[static_cast<std::size_t>(i)];
    }
    if (root_active) {
      qpos[0] += dq_[0];
      qpos[1] += dq_[1];
      qpos[2] += dq_[2];
      const Quat rotation = quatFromRotVec({dq_[3], dq_[4], dq_[5]});
      const Quat root = normalized({qpos[3], qpos[4], qpos[5], qpos[6]});
      const Quat updated = normalized(rotation * root);
      qpos[3] = updated.w;
      qpos[4] = updated.x;
      qpos[5] = updated.y;
      qpos[6] = updated.z;
    }
    for (int joint = 0; joint < H2Model::kJointCount; ++joint) {
      if (!active_dofs[static_cast<std::size_t>(kRootDof + joint)]) {
        continue;
      }
      const std::size_t index_i = static_cast<std::size_t>(kJointOffset + joint);
      qpos[index_i] = clampValue(qpos[index_i] + dq_[static_cast<std::size_t>(kRootDof + joint)],
                                 model_.jointLower(joint), model_.jointUpper(joint));
    }
  }

  const H2Model& model_;
  int dim_;
  // 正规方程 H 与其副本 a_（按行展开的一维数组）、右端 c_ 与其副本 b_、盒约束 lower_/upper_、
  // 增量 dq_、active-set 状态 state_。
  std::vector<double> h_;
  std::vector<double> a_;
  std::vector<double> c_;
  std::vector<double> b_;
  std::vector<double> lower_;
  std::vector<double> upper_;
  std::vector<double> dq_;
  std::vector<int> state_;
  // 一次正运动学的结果以及各关节在世界系下的转轴与原点。
  std::vector<Vec3> positions_;
  std::vector<Quat> orientations_;
  std::array<Vec3, H2Model::kJointCount> joint_axis_{};
  std::array<Vec3, H2Model::kJointCount> joint_origin_{};
  // 各任务的雅可比稀疏列（跨迭代、跨调用复用）。
  std::vector<TaskJacobian> jacobians_;
  double last_error_ = 0.0;
};

H2GmrRetargeter::H2GmrRetargeter(double actual_human_height)
    : scale_ratio_(actual_human_height / gmr_config::kHumanHeightAssumption),
      solver_(std::make_unique<Solver>(H2Model::instance())),
      left_arm_(makeArmChain("left")),
      right_arm_(makeArmChain("right")) {
  if (!std::isfinite(actual_human_height) || actual_human_height <= 0.0) {
    WBC_LOG_WARN(kLogTag, "H2 重定向：身高 {} 无效，缩放比例按 1 处理", actual_human_height);
    scale_ratio_ = 1.0;
  }
  reset();
}

H2GmrRetargeter::~H2GmrRetargeter() = default;

void H2GmrRetargeter::reset() {
  qpos_ = standingQpos();
  warmup_pending_ = true;
  upper_qpos_ = standingQpos();
  upper_warmup_pending_ = true;
  // 头显位姿无效时头部保持上一帧的目标；重新开始跟随时从头显的当前朝向重新计算。手臂上一帧的姿态只用于连续性（下一帧不受变化量限制）。
  // 肘轴（动捕肘关节系下的常值方向）是骨架本身的属性，保留。
  for (ArmState& state : arm_state_) {
    state.valid = false;
  }
  last_head_target_ = Quat{};
  last_head_target_valid_ = false;
}

bool H2GmrRetargeter::retarget(const vr::BodyState& body,
                               std::array<double, kJointCount>& q) const {
  HumanTargets targets;
  if (!prepareTargets(body, scale_ratio_, targets)) {
    return false;
  }

  std::vector<IkTask> tasks1;
  std::vector<IkTask> tasks2;
  if (!buildTasks(h2_gmr_config::kIkMatchTable1, targets, tasks1) ||
      !buildTasks(h2_gmr_config::kIkMatchTable2, targets, tasks2)) {
    return false;
  }

  std::array<bool, kDof> active_dofs;
  active_dofs.fill(true);

  // 表 1 与表 2 依次求解（顺序求解，不是同时求解），在副本上进行，失败时保持上一帧。
  // 冷启动的第一帧把这一序列重复多轮直到收敛（预热），使首帧即到达稳态；
  // 之后的帧只求解一轮。
  const IkOptions options;
  const int cycles = warmup_pending_ ? kWarmupMaxCycles : 1;
  std::array<double, kQpos> work = qpos_;
  for (int cycle = 0; cycle < cycles; ++cycle) {
    const std::array<double, kQpos> before = work;
    if (!solver_->solve(tasks1, work, active_dofs, options) ||
        !solver_->solve(tasks2, work, active_dofs, options)) {
      if (shouldLogWarning()) {
        WBC_LOG_WARN(kLogTag, "H2 重定向求解失败，保持上一帧结果");
      }
      return false;
    }
    if (cycles == 1 || maxAbsChange(before, work) < kWarmupTolerance) {
      break;
    }
  }
  if (!allFinite(work.data(), work.size())) {
    if (shouldLogWarning()) {
      WBC_LOG_WARN(kLogTag, "H2 重定向结果含非有限值，保持上一帧结果");
    }
    return false;
  }

  qpos_ = work;
  warmup_pending_ = false;
  for (int joint = 0; joint < kJointCount; ++joint) {
    q[static_cast<std::size_t>(joint)] = work[static_cast<std::size_t>(kJointOffset + joint)];
  }
  WBC_LOG_DEBUG(kLogTag, "H2 重定向：head_pitch {:.4f}，head_yaw {:.4f}，残差 {:.4f}",
                q[static_cast<std::size_t>(kHeadPitchJoint)],
                q[static_cast<std::size_t>(kHeadYawJoint)], solver_->lastError());
  return true;
}

H2GmrRetargeter::ArmChain H2GmrRetargeter::makeArmChain(const std::string& side) {
  const H2Model& model = H2Model::instance();
  const bool left = side == "left";
  std::vector<Vec3> positions;
  std::vector<Quat> orientations;
  model.forwardKinematics(standingQpos(), positions, orientations);
  const auto body = [&](const std::string& name) { return model.bodyIndex(side + "_" + name); };
  const int pitch = body("shoulder_pitch_link");
  const int roll = body("shoulder_roll_link");
  const int elbow = body("elbow_link");
  const int wrist = body("wrist_yaw_link");
  const int wrist_links[3] = {body("wrist_roll_link"), body("wrist_pitch_link"), body("wrist_yaw_link")};
  const int first = left ? H2Model::kLeftArmFirst : H2Model::kRightArmFirst;
  ArmChain chain;
  if (pitch < 0 || roll < 0 || elbow < 0 || wrist < 0 || wrist_links[0] < 0 || wrist_links[1] < 0 ||
      wrist_links[2] < 0) {
    WBC_LOG_ERROR(kLogTag, "H2 模型缺少 {} 手臂的肩 / 肘 / 腕刚体", side);
    return chain;
  }
  for (int i = 0; i < 3; ++i) {
    const H2Body& link = model.bodies()[static_cast<std::size_t>(wrist_links[i])];
    chain.wrist_origin[i] = link.pos;
    chain.wrist_axis[i] = link.axis;
    chain.wrist_lower[i] = model.jointLower(first + 4 + i);
    chain.wrist_upper[i] = model.jointUpper(first + 4 + i);
  }
  const auto at = [&](int index) { return positions[static_cast<std::size_t>(index)]; };
  const auto frame = [&](int index) { return orientations[static_cast<std::size_t>(index)]; };
  const auto axis = [&](int index) { return model.bodies()[static_cast<std::size_t>(index)].axis; };
  chain.shoulder = at(pitch);
  chain.pitch_axis = normalized(rotate(frame(pitch), axis(pitch)));
  chain.roll_origin = at(roll) - chain.shoulder;
  chain.roll_axis = normalized(rotate(frame(roll), axis(roll)));
  chain.pitch_lower = model.jointLower(first);
  chain.pitch_upper = model.jointUpper(first);
  chain.roll_lower = model.jointLower(first + 1);
  chain.roll_upper = model.jointUpper(first + 1);
  chain.upper_from_roll = at(elbow) - at(roll);
  chain.elbow_frame = frame(elbow);
  chain.elbow_axis_local = axis(elbow);
  chain.elbow_axis = normalized(rotate(chain.elbow_frame, chain.elbow_axis_local));
  // 骨骼对齐系（x 沿前臂指向手、y 为肘关节轴）在前臂连杆系下的三个轴。
  {
    const Quat forearm_frame = frame(wrist_links[0]);
    const Vec3 along = rotate(conjugate(forearm_frame), normalized(at(wrist) - at(elbow)));
    const Vec3 hinge = rotate(conjugate(forearm_frame), chain.elbow_axis);
    const Vec3 side = normalized(hinge - along * dot(hinge, along));
    chain.forearm_link_from_bone = quatFromBasis(along, side, cross(along, side));
  }
  const Vec3 fore = at(wrist) - at(elbow);
  chain.fore_parallel = dot(fore, chain.elbow_axis);
  chain.fore_perp = fore - chain.elbow_axis * chain.fore_parallel;
  chain.upper_length = norm(chain.upper_from_roll);
  chain.fore_length = norm(fore);
  if (chain.upper_length <= 0.0 || chain.fore_length <= 0.0 ||
      std::fabs(dot(chain.pitch_axis, chain.roll_axis)) > 1e-6) {
    WBC_LOG_ERROR(kLogTag, "H2 模型中 {} 手臂的几何无效（链长或肩关节轴）", side);
    return chain;
  }
  // upper_from_roll · (肘 → 腕)(θ) = a·cosθ + b·sinθ + c
  chain.a = dot(chain.upper_from_roll, chain.fore_perp);
  chain.b = dot(chain.upper_from_roll, cross(chain.elbow_axis, chain.fore_perp));
  chain.c = chain.fore_parallel * dot(chain.upper_from_roll, chain.elbow_axis);
  const double lower = model.jointLower(first + 3);
  const double upper_limit = model.jointUpper(first + 3);
  const auto reach = [&](double theta) {
    return std::sqrt(chain.upper_length * chain.upper_length + chain.fore_length * chain.fore_length +
                     2.0 * (chain.a * std::cos(theta) + chain.b * std::sin(theta) + chain.c));
  };
  // O 到腕的距离在 θ = atan2(b, a) 处最大（限制在肘关节限位内）：人体手臂伸直时机器人肘关节取这个角度，
  // 手臂伸到最长。H2 的上臂与肘轴不垂直，这个角度（约 1.45 rad）附近肩到腕的距离变化很小，
  // 肘关节上限 1.60 时的距离只短 1.6 mm。
  chain.elbow_lower = lower;
  chain.elbow_straight = std::clamp(std::atan2(chain.b, chain.a), lower, upper_limit);
  chain.reach_max = reach(chain.elbow_straight);
  chain.reach_min = reach(lower);
  return chain;
}

H2GmrRetargeter::ArmPose H2GmrRetargeter::armTargets(const ArmChain& chain, const Vec3& upper_dir,
                                                     const Vec3& fore_dir, const Quat& elbow_orientation,
                                                     const Quat& wrist_orientation, ArmState& state) {
  ArmPose pose;
  const Vec3 reach_vector = upper_dir * chain.upper_length + fore_dir * chain.fore_length;
  const double fraction = std::clamp(norm(reach_vector) / (chain.upper_length + chain.fore_length), 0.0, 1.0);
  const Vec3 direction = normalized(reach_vector);
  // 肘关节角：O 到腕的距离取"比例 × 最长距离"。
  const double reach = std::clamp(fraction * chain.reach_max, chain.reach_min, chain.reach_max);
  const double value = (reach * reach - chain.upper_length * chain.upper_length - chain.fore_length * chain.fore_length) /
                       2.0 - chain.c;
  const double amplitude = std::sqrt(chain.a * chain.a + chain.b * chain.b);
  double theta = chain.elbow_straight;
  if (amplitude > 1e-9) {
    theta = std::atan2(chain.b, chain.a) - std::acos(std::clamp(value / amplitude, -1.0, 1.0));
  }
  theta = std::clamp(theta, chain.elbow_lower, chain.elbow_straight);
  const Vec3 fore = chain.fore_perp * std::cos(theta) + cross(chain.elbow_axis, chain.fore_perp) * std::sin(theta) +
                    chain.elbow_axis * chain.fore_parallel;
  const Vec3 straight = chain.upper_from_roll + fore;  // O → 腕（肩 pitch、roll 为零时）

  // 在正交基 e1 = roll 轴、e2 = pitch 轴、e3 = e1 × e2 下（分量记作下标 1、2、3）：
  //   roll 绕 e1 转 r：O → 腕 = (s1, s2, s3) → (v1, v2, v3)，v1 = a1 + s1 不变，(v2, v3) 由 (a2, a3) + 旋转 (s2, s3) 得到；
  //   pitch 绕 e2 转 p：保持 v2 不变，把 (v1, v3) 转到与目标方向 d 的 (d1, d3) 平行。
  // 目标方向 d = (d1, d2, d3) 要求 v2·sqrt(d1² + d3²) = d2·sqrt(v1² + v3²)：这是 r 的一个标量方程，
  // 在 roll 限位内扫描求根（有上一帧时取离上一帧最近的根，否则取绝对值最小的根；无根时取最接近的）。
  const Vec3 e3 = cross(chain.roll_axis, chain.pitch_axis);
  const double s1 = dot(straight, chain.roll_axis), s2 = dot(straight, chain.pitch_axis), s3 = dot(straight, e3);
  const double a1 = dot(chain.roll_origin, chain.roll_axis), a2 = dot(chain.roll_origin, chain.pitch_axis),
               a3 = dot(chain.roll_origin, e3);
  const double d1 = dot(direction, chain.roll_axis), d2 = dot(direction, chain.pitch_axis),
               d3 = dot(direction, e3);
  const double v1 = a1 + s1;
  const double plane = std::sqrt(d1 * d1 + d3 * d3);
  const auto residual = [&](double r) {
    const double v2 = a2 + s2 * std::cos(r) - s3 * std::sin(r);
    const double v3 = a3 + s2 * std::sin(r) + s3 * std::cos(r);
    return v2 * plane - d2 * std::sqrt(v1 * v1 + v3 * v3);
  };
  double roll = state.valid ? std::clamp(state.roll, chain.roll_lower, chain.roll_upper) : 0.0;
  {
    constexpr int kSamples = 64;
    double best_abs = std::fabs(residual(roll));
    double best_roll = roll;
    int best_index = -1;
    bool found = false;
    double chosen = roll;
    double chosen_distance = 0.0;
    double previous_r = chain.roll_lower;
    double previous_f = residual(previous_r);
    for (int i = 1; i <= kSamples; ++i) {
      const double r = chain.roll_lower + (chain.roll_upper - chain.roll_lower) * i / kSamples;
      const double f = residual(r);
      if (std::fabs(f) < best_abs) {
        best_abs = std::fabs(f);
        best_roll = r;
        best_index = i;
      }
      if ((previous_f <= 0.0) != (f <= 0.0)) {
        double lo = previous_r, hi = r, flo = previous_f;
        for (int k = 0; k < 40; ++k) {
          const double mid = 0.5 * (lo + hi);
          const double fm = residual(mid);
          if ((flo <= 0.0) != (fm <= 0.0)) {
            hi = mid;
          } else {
            lo = mid;
            flo = fm;
          }
        }
        const double root = 0.5 * (lo + hi);
        const double distance = std::fabs(root - roll);
        if (!found || distance < chosen_distance) {
          found = true;
          chosen = root;
          chosen_distance = distance;
        }
      }
      previous_r = r;
      previous_f = f;
    }
    if (found) {
      roll = chosen;
    } else if (best_index == kSamples) {
      roll = chain.roll_upper;  // 方程在限位内无解：残差最小的位置在边界上，取边界
    } else if (best_index == 1 && std::fabs(residual(chain.roll_lower)) <= best_abs + 1e-12) {
      roll = chain.roll_lower;
    } else {
      roll = best_roll;
    }
  }
  const double v3 = a3 + s2 * std::sin(roll) + s3 * std::cos(roll);
  // pitch：原始值可能超出 (−π, π]，取 raw、raw ± 2π 中"截断到限位时移动最少"的那个。
  const double raw = std::atan2(d1, d3) - std::atan2(v1, v3);
  double pitch = 0.0;
  {
    double best = -1.0;
    for (const double shift : {0.0, 2.0 * M_PI, -2.0 * M_PI}) {
      const double candidate = raw + shift;
      const double clamped = std::clamp(candidate, chain.pitch_lower, chain.pitch_upper);
      const double moved = std::fabs(candidate - clamped);
      if (best < 0.0 || moved < best) {
        best = moved;
        pitch = clamped;
      }
    }
  }

  // 限制每帧的变化量（50 Hz 下 0.05 rad ≈ 2.5 rad/s）：目标方向在不可达区域里换到另一侧的限位时，
  // 手臂是快速摆过去而不是一帧跳过去。
  if (state.valid) {
    const auto step = [](double from, double to) { return from + std::clamp(to - from, -kMaxPoseStep, kMaxPoseStep); };
    pitch = step(state.pitch, pitch);
    roll = step(state.roll, roll);
    theta = step(state.elbow, theta);
  }

  const Quat pitch_rotation = quatFromAxisAngle(chain.pitch_axis, pitch);
  const Quat roll_rotation = quatFromAxisAngle(chain.roll_axis, roll);
  // 肘连杆系（绕肘轴转了 θ）；腕 roll 为零时的 roll 连杆系与它重合（三个腕关节的偏置都是零）。
  const Quat elbow_link = normalized(pitch_rotation * roll_rotation * chain.elbow_frame *
                                     quatFromAxisAngle(chain.elbow_axis_local, theta));
  const Quat forearm_link = elbow_link;

  // 腕部：动捕肘关节系 → 机器人前臂连杆系的常值旋转 C（见头文件注释）。
  //   动捕一侧：骨骼对齐系在动捕肘关节系下的三个轴 a_h、b_h、a_h × b_h（a_h = 前臂方向，b_h = 肘轴）；
  //   机器人一侧：骨骼对齐系在前臂连杆系下的三个轴（chain.forearm_link_from_bone，由 URDF 得到）。
  const Quat elbow_inverse = conjugate(elbow_orientation);
  const Vec3 along = rotate(elbow_inverse, fore_dir);
  const Vec3 bend = cross(fore_dir, upper_dir);
  if (norm(bend) > 0.17) {
    const Vec3 candidate = rotate(elbow_inverse, normalized(bend));
    // 与已保存的肘轴方向相反（肘关节反伸或跟踪噪声）时不更新。
    if (!state.hinge_valid || dot(candidate, state.hinge_in_elbow) > 0.0) {
      state.hinge_in_elbow = candidate;
      state.hinge_valid = true;
    }
  }
  double wrist[3] = {state.wrist[0], state.wrist[1], state.wrist[2]};  // 肘轴未知时腕关节保持上一帧（初始为零）
  if (state.hinge_valid) {
    Vec3 side = state.hinge_in_elbow - along * dot(state.hinge_in_elbow, along);
    side = normalized(side);
    const Quat mocap_from_bone = quatFromBasis(along, side, cross(along, side));
    const Quat link_from_mocap = normalized(chain.forearm_link_from_bone * conjugate(mocap_from_bone));
    // 腕关节相对肘关节的转动，换到前臂连杆系：T = C·(R_elbow⁻¹·R_wrist)·C⁻¹ = R_x(roll)·R_y(pitch)·R_z(yaw)。
    const Quat relative = normalized(link_from_mocap * elbow_inverse * wrist_orientation * conjugate(link_from_mocap));
    const Mat3 delta = matFromQuat(relative);
    wrist[0] = std::atan2(-delta.m[1][2], delta.m[2][2]);
    wrist[1] = std::asin(std::clamp(delta.m[0][2], -1.0, 1.0));
    wrist[2] = std::atan2(-delta.m[0][1], delta.m[0][0]);
    for (int i = 0; i < 3; ++i) {
      wrist[i] = std::clamp(wrist[i], chain.wrist_lower[i], chain.wrist_upper[i]);
    }
    if (state.valid) {
      for (int i = 0; i < 3; ++i) {
        wrist[i] = state.wrist[i] + std::clamp(wrist[i] - state.wrist[i], -kMaxPoseStep, kMaxPoseStep);
      }
    }
  }
  const Quat roll_link = normalized(forearm_link * quatFromAxisAngle(chain.wrist_axis[0], wrist[0]));
  const Quat pitch_link = normalized(roll_link * quatFromAxisAngle(chain.wrist_axis[1], wrist[1]));
  const Quat yaw_link = normalized(pitch_link * quatFromAxisAngle(chain.wrist_axis[2], wrist[2]));

  pose.elbow = chain.shoulder + rotate(pitch_rotation, chain.roll_origin + rotate(roll_rotation, chain.upper_from_roll));
  pose.wrist = pose.elbow + rotate(elbow_link, chain.wrist_origin[0]) + rotate(roll_link, chain.wrist_origin[1]) +
               rotate(pitch_link, chain.wrist_origin[2]);
  pose.wrist_orientation = yaw_link;
  pose.pitch = pitch;
  pose.roll = roll;
  pose.elbow_angle = theta;
  pose.wrist_roll = wrist[0];
  pose.wrist_pitch = wrist[1];
  pose.wrist_yaw = wrist[2];
  return pose;
}

bool H2GmrRetargeter::retargetUpperBody(const vr::BodyState& body, const vr::HeadState& hmd,
                                        std::array<double, 14>& arm_joints,
                                        std::array<double, 2>& head) const {
  std::array<AlignedJoint, vr::kBodyJointCount> joints;
  if (!alignAndScale(body, scale_ratio_, joints)) {
    return false;
  }
  if (left_arm_.upper_length <= 0.0 || right_arm_.upper_length <= 0.0) {
    WBC_LOG_ERROR(kLogTag, "H2 手臂链长无效，无法重定向");
    return false;
  }
  const H2Model& model = H2Model::instance();

  // 人体朝向（偏航）由肩、髋的连线确定，只用到位置：朝向 = 连线 × 竖直向上。
  const Vec3 lateral = (joints[vr::kLeftShoulder].aligned_position - joints[vr::kRightShoulder].aligned_position) +
                       (joints[vr::kLeftHip].aligned_position - joints[vr::kRightHip].aligned_position);
  const Vec3 facing = normalized(cross(lateral, Vec3{0.0, 0.0, 1.0}));
  if (norm(facing) < 0.5) {
    if (shouldLogWarning()) {
      WBC_LOG_WARN(kLogTag, "H2 上肢重定向：无法由肩、髋确定人体朝向，跳过重定向");
    }
    return false;
  }
  const double yaw = std::atan2(facing.y, facing.x);
  const Quat unyaw = yawQuatZ(-yaw);
  const Quat& align = gmr_config::kAlignRotation;

  // 头部：头显朝向直接映射到机器人头部，不以某一帧的头部姿态为基准。
  //   偏航 = 头显前向相对躯干朝向（facing，由肩、髋连线确定）的夹角，向左为正；
  //   俯仰 = 头显前向相对水平面的仰角，取反（低头为正）。
  // 头显位姿与动捕骨架同为 PICO 原生右手系（x 右、y 上、-z 前）：转到机器人系（x 前、y 左、z 上）后，
  // 头显前向就是 align * orientation 作用在 (0,0,-1) 上。这样"头朝正前方"时机器人头部就在零位，
  // 不受进入遥操那一帧头部姿态的影响（原先以第一帧为基准，那一帧头偏向哪边，之后就偏到另一边）。
  // 头显位姿无效时保持上一帧的头部目标。
  const double hmd_norm2 = dot(hmd.orientation, hmd.orientation);
  const bool hmd_valid = hmd.present && std::isfinite(hmd_norm2) && hmd_norm2 > 1e-12;
  if (hmd_valid) {
    const Vec3 head_forward = rotate(normalized(align * hmd.orientation), Vec3{0.0, 0.0, -1.0});
    const double head_yaw = std::atan2(cross(facing, head_forward).z, dot(facing, head_forward));
    const double head_pitch = -std::asin(std::max(-1.0, std::min(1.0, head_forward.z)));
    // 目标姿态要按头部运动链的顺序来写才能被两个关节精确达到：H2 的头部是"先俯仰、后偏航"
    // （head_pitch_link 在上、head_yaw_link 在下，躯干固定在站立零位，所以世界系就是躯干系）。
    // 期望的头部前向是 (cos p·cos y, cos p·sin y, -sin p)，对应的关节角是
    //   yaw 关节 = asin(dir.y)，pitch 关节 = atan2(-dir.z, dir.x)，
    // 目标姿态 = Ry(pitch 关节)·Rz(yaw 关节)。若写成 Rz(yaw)·Ry(pitch)，只有偏航或俯仰之一为零时
    // 才可达，斜向看时求解器只能取最小二乘解，头会明显偏低。
    const Vec3 dir{std::cos(head_pitch) * std::cos(head_yaw),
                   std::cos(head_pitch) * std::sin(head_yaw), -std::sin(head_pitch)};
    const double joint_yaw = std::asin(std::max(-1.0, std::min(1.0, dir.y)));
    const double joint_pitch = std::atan2(-dir.z, dir.x);
    last_head_target_ =
        normalized(quatFromAxisAngle(Vec3{0.0, 1.0, 0.0}, joint_pitch) * yawQuatZ(joint_yaw));
    if (!last_head_target_valid_) {
      last_head_target_valid_ = true;
      WBC_LOG_INFO(kLogTag, "H2 头部：开始跟随（头显朝向相对躯干 偏航 {:.1f}°，俯仰 {:.1f}°）",
                   head_yaw * 180.0 / M_PI, head_pitch * 180.0 / M_PI);
    }
  }
  const Quat& head_target = last_head_target_;

  // 手臂：目标与自然姿态（见 armTargets）。
  std::array<ArmPose, 2> arm_pose;
  for (std::size_t side = 0; side < 2; ++side) {
    const Vec3 shoulder = joints[vr::kLeftShoulder + side].aligned_position;
    const Vec3 elbow = joints[vr::kLeftElbow + side].aligned_position;
    const Vec3 wrist = joints[vr::kLeftWrist + side].aligned_position;
    const Vec3 upper_dir = rotate(unyaw, normalized(elbow - shoulder));
    const Vec3 fore_dir = rotate(unyaw, normalized(wrist - elbow));
    if (norm(upper_dir) < 0.5 || norm(fore_dir) < 0.5) {
      if (shouldLogWarning()) {
        WBC_LOG_WARN(kLogTag, "H2 上肢重定向：人体手臂关节重合，跳过重定向");
      }
      return false;
    }
    const Quat elbow_orientation = normalized(unyaw * joints[vr::kLeftElbow + side].aligned_orientation);
    const Quat wrist_orientation = normalized(unyaw * joints[vr::kLeftWrist + side].aligned_orientation);
    arm_pose[side] = armTargets(side == 0 ? left_arm_ : right_arm_, upper_dir, fore_dir, elbow_orientation,
                                wrist_orientation, arm_state_[side]);
    arm_state_[side].valid = true;
    arm_state_[side].pitch = arm_pose[side].pitch;
    arm_state_[side].roll = arm_pose[side].roll;
    arm_state_[side].elbow = arm_pose[side].elbow_angle;
    arm_state_[side].wrist[0] = arm_pose[side].wrist_roll;
    arm_state_[side].wrist[1] = arm_pose[side].wrist_pitch;
    arm_state_[side].wrist[2] = arm_pose[side].wrist_yaw;
  }

  std::vector<IkTask> tasks;
  tasks.reserve(h2_gmr_config::kUpperBodyMatchTable.size());
  for (const MatchEntry& entry : h2_gmr_config::kUpperBodyMatchTable) {
    const int body_index = model.bodyIndex(entry.robot_frame);
    if (body_index < 0) {
      WBC_LOG_ERROR(kLogTag, "H2 上肢任务表中的刚体 {} 不存在", entry.robot_frame);
      return false;
    }
    const AlignedJoint& joint = joints[static_cast<std::size_t>(entry.human_joint)];
    if (!joint.valid) {
      WBC_LOG_ERROR(kLogTag, "H2 上肢任务表中的人体关节 {} 没有经过坐标变换", entry.human_joint);
      return false;
    }
    IkTask task;
    task.body = body_index;
    task.orientation_weight = entry.orientation_weight;
    if (entry.human_joint == vr::kHead) {
      task.position_weight = 0.0;
      task.target_orientation = head_target;
    } else {
      const std::size_t side = (entry.human_joint == vr::kLeftElbow || entry.human_joint == vr::kLeftWrist) ? 0 : 1;
      const bool is_elbow = entry.human_joint == vr::kLeftElbow + static_cast<int>(side);
      task.target_position = is_elbow ? arm_pose[side].elbow : arm_pose[side].wrist;
      task.position_weight = entry.position_weight;
      task.target_orientation = arm_pose[side].wrist_orientation;  // 肘的姿态权重为 0（见任务表）
    }
    tasks.push_back(task);
  }

  // 只优化头部两个关节与手臂 14 个关节（模型关节 15~30），根、腿、腰固定在站立零位。
  std::array<bool, kDof> active_dofs{};
  for (int joint = kHeadPitchJoint; joint < H2Model::kRightArmFirst + 7; ++joint) {
    active_dofs[static_cast<std::size_t>(kRootDof + joint)] = true;
  }

  // 手臂关节以解析得到的自然姿态为初值：它与目标一一对应（肩 yaw 为零），求解器只需确认或修正。这样冷启动不会掉进"所有关节卡在限位"的局部解，手臂伸直时也不会漂到另一组解上。
  std::array<double, kQpos> work = upper_qpos_;
  for (std::size_t side = 0; side < 2; ++side) {
    const std::size_t first =
        static_cast<std::size_t>(kJointOffset + (side == 0 ? H2Model::kLeftArmFirst : H2Model::kRightArmFirst));
    const double natural[7] = {arm_pose[side].pitch, arm_pose[side].roll, 0.0, arm_pose[side].elbow_angle,
                               arm_pose[side].wrist_roll, arm_pose[side].wrist_pitch, arm_pose[side].wrist_yaw};
    for (std::size_t i = 0; i < 7; ++i) {
      work[first + i] = natural[i];
    }
  }

  // 冷启动的第一帧把任务表重复求解多轮直到收敛（预热），之后的帧只求解一轮。
  const IkOptions options;
  const int cycles = upper_warmup_pending_ ? kWarmupMaxCycles : 1;
  for (int cycle = 0; cycle < cycles; ++cycle) {
    const std::array<double, kQpos> before = work;
    if (!solver_->solve(tasks, work, active_dofs, options)) {
      if (shouldLogWarning()) {
        WBC_LOG_WARN(kLogTag, "H2 上肢重定向求解失败，保持上一帧结果");
      }
      return false;
    }
    if (cycles == 1 || maxAbsChange(before, work) < kWarmupTolerance) {
      break;
    }
  }
  if (!allFinite(work.data(), work.size())) {
    if (shouldLogWarning()) {
      WBC_LOG_WARN(kLogTag, "H2 上肢重定向结果含非有限值，保持上一帧结果");
    }
    return false;
  }

  upper_qpos_ = work;
  upper_warmup_pending_ = false;
  for (std::size_t i = 0; i < arm_joints.size(); ++i) {
    arm_joints[i] = work[static_cast<std::size_t>(kJointOffset + H2Model::kLeftArmFirst) + i];
  }
  std::array<double, kJointCount> q{};
  for (int joint = 0; joint < kJointCount; ++joint) {
    q[static_cast<std::size_t>(joint)] = work[static_cast<std::size_t>(kJointOffset + joint)];
  }
  head = headJoints(q);
  WBC_LOG_DEBUG(kLogTag, "H2 上肢重定向：head_pitch {:.4f}，head_yaw {:.4f}，残差 {:.4f}", head[0], head[1],
                solver_->lastError());
  return true;
}

std::array<double, 2> H2GmrRetargeter::headJoints(const std::array<double, kJointCount>& q) const {
  const H2Model& model = H2Model::instance();
  return {clampValue(q[static_cast<std::size_t>(kHeadPitchJoint)],
                     model.jointLower(kHeadPitchJoint), model.jointUpper(kHeadPitchJoint)),
          clampValue(q[static_cast<std::size_t>(kHeadYawJoint)], model.jointLower(kHeadYawJoint),
                     model.jointUpper(kHeadYawJoint))};
}

}  // namespace wbc::retarget
