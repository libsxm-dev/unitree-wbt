// 五指动捕 → 灵巧手关节指令的重映射。
//
// 移植自 xr_teleoperate 的 dex-retargeting（vector / DexPilot 两种目标函数），
// 求解器改为自写的带盒约束 Levenberg-Marquardt（IRLS 处理 Huber 权重，解析雅可比）。
//
// 流程：
//   1. 只用 PICO 手部关节的位置构造腕部坐标系，把指尖向量变换到机器人手 URDF 基坐标系；
//   2. 以"人手指尖向量"为参考，优化机器人手的主动关节角；
//   3. 展开联动关节 → 一阶低通 → 按关节名映射到硬件顺序并归一化。
#include "hand/hand_retarget.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "common/logging.h"

namespace wbc::hand {
namespace {

constexpr const char* kTag = "hand";

// 规模上限：三种手的主动关节数都不超过 7，向量数不超过 15（inspire：10 指-指 + 5 腕-指）。
constexpr int kMaxActiveJoints = 7;
constexpr int kMaxFingers = 5;
constexpr int kMaxVectors = 15;

// 算法参数（与 dex-retargeting 及三个 yml 一致）。
constexpr int kMaxIterations = 20;
constexpr double kLowPassAlpha = 0.2;
constexpr double kNormalDelta = 4e-3;
constexpr double kHuberBetaVector = 0.02;
constexpr double kHuberBetaDexPilot = 0.03;
constexpr double kProjectDist = 0.03;
constexpr double kEscapeDist = 0.05;
constexpr double kEta1 = 1e-4;
constexpr double kEta2 = 3e-2;
constexpr double kS1Weight = 200.0;
constexpr double kS2Weight = 400.0;

// 构造腕部坐标系所需的最小向量长度（米）：小于该值视为关键点退化。
constexpr double kMinAxisLength = 1e-3;

// LM 求解器参数。
constexpr double kInitialLambda = 1e-3;
constexpr double kLambdaGrow = 8.0;
constexpr double kLambdaShrink = 0.3;
constexpr double kMinLambda = 1e-9;
constexpr double kMaxLambda = 1e8;
constexpr double kStepTolerance = 1e-9;
constexpr double kCostTolerance = 1e-12;

using VecArray = std::array<double, kMaxActiveJoints>;
using MatArray = std::array<double, kMaxActiveJoints * kMaxActiveJoints>;

// ---------------------------------------------------------------------------
// 配置与模型索引
// ---------------------------------------------------------------------------

enum class ObjectiveType { Vector, DexPilot };

// 一条参考向量：机器人侧的起点 / 终点 link，以及对应的人手 PICO 关节索引。
struct VectorTerm {
  int origin_link = -1;
  int task_link = -1;
  int origin_human = 0;
  int task_human = 0;
};

// 雅可比中的一项：关节 joint 的转轴对某个 link 位置的影响，按系数折算到主动关节。
struct JacobianTerm {
  int joint = -1;
  int active = -1;  // 主动关节在优化变量中的下标
  double multiplier = 1.0;
};

// 一路硬件输出：对应的关节，以及归一化方式。
struct OutputChannel {
  int joint = -1;
  double lower = 0.0;  // 归一化用的关节角范围
  double upper = 0.0;
  bool normalize = false;
  bool invert = false;  // true：1 - 归一化值（BrainCo：0 = 张开）
};

// 一种（手型, 左右手）组合的全部只读配置与模型索引。
struct SolverSetup {
  bool valid = true;  // link 与硬件关节是否全部找到
  ObjectiveType type = ObjectiveType::Vector;
  double scaling = 1.0;
  double huber_beta = kHuberBetaVector;
  int joint_count = 0;
  int num_fingers = 0;
  int len_proj = 0;  // 指-指向量数 n(n-1)/2
  int len_s1 = 0;    // 拇指与其余指：n-1
  int len_s2 = 0;    // 其余指两两之间：(n-1)(n-2)/2
  std::vector<VectorTerm> terms;
  std::vector<std::vector<JacobianTerm>> origin_chains;  // 每条向量起点 link 的祖先链
  std::vector<std::vector<JacobianTerm>> task_chains;    // 每条向量终点 link 的祖先链
  std::vector<int> s2_origin;  // 每条 S2 向量依赖的 S1 向量下标（起点侧）
  std::vector<int> s2_task;    // 同上（终点侧）
  std::vector<int> active_joints;
  std::vector<int> revolute_joints;
  std::vector<double> lower;
  std::vector<double> upper;
  std::vector<OutputChannel> channels;
};

// 手型相关的字面配置（来自三个 yml 与硬件驱动）。
struct HandSpec {
  ObjectiveType type = ObjectiveType::Vector;
  double scaling = 1.0;
  const char* wrist_link = "";
  std::array<const char*, kMaxFingers> tips{};
  int num_fingers = 0;
  std::vector<int> origin_human;  // WebXR 索引，PICO 索引 = WebXR + 1
  std::vector<int> task_human;
  std::vector<const char*> channel_joints;  // 去掉左右手前缀后的关节名
  std::vector<double> channel_lower;
  std::vector<double> channel_upper;
  bool normalize = false;
  bool invert = false;
};

bool isRevolute(const HandJointDef& joint) { return dot(joint.axis, joint.axis) > 0.0; }

// 去掉关节名的左右手前缀（left_/right_/L_/R_），便于按名字映射到硬件顺序。
std::string stripSidePrefix(const char* name) {
  const std::string full(name);
  for (const char* prefix : {"left_", "right_", "L_", "R_"}) {
    if (full.rfind(prefix, 0) == 0) {
      return full.substr(std::strlen(prefix));
    }
  }
  return full;
}

// 填写 Dex3 的配置：7 维弧度，不归一化；左右手硬件顺序不同。
void fillDex3Spec(bool left, HandSpec& spec) {
  spec.type = ObjectiveType::DexPilot;
  spec.scaling = 1.0;
  spec.wrist_link = "base_link";
  spec.tips = {"thumb_tip", "index_tip", "middle_tip", "", ""};
  spec.num_fingers = 3;
  spec.origin_human = {9, 14, 14, 0, 0, 0};
  spec.task_human = {4, 4, 9, 4, 9, 14};
  // 右手 index 在 middle 前（与 URDF 声明顺序不同，必须按名字映射）。
  spec.channel_joints = {"hand_thumb_0_joint", "hand_thumb_1_joint", "hand_thumb_2_joint",
                         left ? "hand_middle_0_joint" : "hand_index_0_joint",
                         left ? "hand_middle_1_joint" : "hand_index_1_joint",
                         left ? "hand_index_0_joint" : "hand_middle_0_joint",
                         left ? "hand_index_1_joint" : "hand_middle_1_joint"};
  spec.channel_lower.assign(7, 0.0);
  spec.channel_upper.assign(7, 0.0);
  spec.normalize = false;
  spec.invert = false;
}

// 填写 BrainCo 的配置：vector 型目标，6 维，0 = 张开、1 = 闭合。
void fillBraincoSpec(bool left, HandSpec& spec) {
  spec.type = ObjectiveType::Vector;
  spec.scaling = 1.0;
  spec.wrist_link = "base_link";
  spec.tips = {left ? "left_thumb_tip" : "right_thumb_tip",
               left ? "left_index_tip" : "right_index_tip",
               left ? "left_middle_tip" : "right_middle_tip",
               left ? "left_ring_tip" : "right_ring_tip",
               left ? "left_pinky_tip" : "right_pinky_tip"};
  spec.num_fingers = 5;
  spec.origin_human = {0, 0, 0, 0, 0};
  spec.task_human = {4, 9, 14, 19, 24};
  spec.channel_joints = {"thumb_metacarpal_joint", "thumb_proximal_joint", "index_proximal_joint",
                         "middle_proximal_joint", "ring_proximal_joint", "pinky_proximal_joint"};
  spec.channel_lower = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  spec.channel_upper = {1.52, 1.05, 1.47, 1.47, 1.47, 1.47};
  spec.normalize = true;
  spec.invert = true;
}

// 填写 Inspire 的配置：DexPilot 型目标，6 维，1 = 张开、0 = 闭合。
void fillInspireSpec(bool left, HandSpec& spec) {
  spec.type = ObjectiveType::DexPilot;
  spec.scaling = 1.2;
  spec.wrist_link = left ? "L_hand_base_link" : "R_hand_base_link";
  spec.tips = {left ? "L_thumb_tip" : "R_thumb_tip",
               left ? "L_index_tip" : "R_index_tip",
               left ? "L_middle_tip" : "R_middle_tip",
               left ? "L_ring_tip" : "R_ring_tip",
               left ? "L_pinky_tip" : "R_pinky_tip"};
  spec.num_fingers = 5;
  spec.origin_human = {9, 14, 19, 24, 14, 19, 24, 19, 24, 24, 0, 0, 0, 0, 0};
  spec.task_human = {4, 4, 4, 4, 9, 9, 9, 14, 14, 19, 4, 9, 14, 19, 24};
  spec.channel_joints = {"pinky_proximal_joint", "ring_proximal_joint", "middle_proximal_joint",
                         "index_proximal_joint", "thumb_proximal_pitch_joint",
                         "thumb_proximal_yaw_joint"};
  spec.channel_lower = {0.0, 0.0, 0.0, 0.0, 0.0, -0.1};
  spec.channel_upper = {1.7, 1.7, 1.7, 1.7, 0.5, 1.3};
  spec.normalize = true;
  spec.invert = false;
}

HandSpec makeSpec(HandKind kind, HandSide side) {
  HandSpec spec;
  const bool left = side == HandSide::Left;
  if (kind == HandKind::Dex3) {
    fillDex3Spec(left, spec);
  } else if (kind == HandKind::Brainco) {
    fillBraincoSpec(left, spec);
  } else {
    fillInspireSpec(left, spec);
  }
  return spec;
}

// 驱动 link 的关节索引，找不到返回 -1。
int drivingJoint(const HandModelDef& model, int link) {
  for (int j = 0; j < model.joint_count; ++j) {
    if (std::strcmp(model.links[link], model.joints[j].child_link) == 0) {
      return j;
    }
  }
  return -1;
}

// link 位置对主动关节的雅可比：祖先链上每个 revolute 关节的贡献，联动关节折算到源关节。
std::vector<JacobianTerm> buildChain(const HandModelDef& model, int link,
                                     const std::vector<int>& active_column) {
  std::vector<JacobianTerm> chain;
  if (link < 0 || link >= model.link_count) {
    return chain;
  }
  int joint = drivingJoint(model, link);
  while (joint >= 0) {
    const HandJointDef& def = model.joints[joint];
    if (isRevolute(def)) {
      int active = joint;
      double multiplier = 1.0;
      for (int guard = 0; model.joints[active].mimic_of >= 0 && guard <= model.joint_count;
           ++guard) {
        multiplier *= model.joints[active].mimic_multiplier;
        active = model.joints[active].mimic_of;
      }
      const bool valid = active >= 0 && active < model.joint_count;
      if (valid && active_column[static_cast<size_t>(active)] >= 0) {
        chain.push_back({joint, active_column[static_cast<size_t>(active)], multiplier});
      }
    }
    joint = def.parent;
  }
  return chain;
}

// 生成机器人侧的 link 对：DexPilot 先指-指（起点为较大下标），后腕-指；vector 为腕-指。
std::vector<VectorTerm> buildTerms(const HandSpec& spec, const HandKinematics& kinematics) {
  const int n = spec.num_fingers;
  const int wrist = kinematics.linkIndex(spec.wrist_link);
  std::array<int, kMaxFingers> tips{};
  for (int i = 0; i < n; ++i) {
    tips[static_cast<size_t>(i)] = kinematics.linkIndex(spec.tips[static_cast<size_t>(i)]);
  }
  if (wrist < 0) {
    WBC_LOG_ERROR(kTag, "腕 link {} 在模型中不存在", spec.wrist_link);
  }
  for (int i = 0; i < n; ++i) {
    if (tips[static_cast<size_t>(i)] < 0) {
      WBC_LOG_ERROR(kTag, "指尖 link {} 在模型中不存在", spec.tips[static_cast<size_t>(i)]);
    }
  }

  std::vector<VectorTerm> terms;
  if (spec.type == ObjectiveType::DexPilot) {
    for (int i = 1; i < n; ++i) {
      for (int j = i + 1; j <= n; ++j) {
        terms.push_back({tips[static_cast<size_t>(j - 1)], tips[static_cast<size_t>(i - 1)], 0, 0});
      }
    }
  }
  for (int i = 1; i <= n; ++i) {
    terms.push_back({wrist, tips[static_cast<size_t>(i - 1)], 0, 0});
  }
  return terms;
}

// 填写硬件输出通道：按去掉左右手前缀后的关节名查找。
void fillChannels(const HandSpec& spec, const HandModelDef& model, SolverSetup& setup) {
  std::vector<std::string> stripped;
  stripped.reserve(static_cast<size_t>(model.joint_count));
  for (int j = 0; j < model.joint_count; ++j) {
    stripped.push_back(stripSidePrefix(model.joints[j].name));
  }
  for (size_t c = 0; c < spec.channel_joints.size(); ++c) {
    OutputChannel channel;
    channel.lower = spec.channel_lower[c];
    channel.upper = spec.channel_upper[c];
    channel.normalize = spec.normalize;
    channel.invert = spec.invert;
    for (int j = 0; j < model.joint_count; ++j) {
      if (stripped[static_cast<size_t>(j)] == spec.channel_joints[c]) {
        channel.joint = j;
        break;
      }
    }
    if (channel.joint < 0) {
      WBC_LOG_ERROR(kTag, "模型 {} 中找不到硬件关节 {}", model.name, spec.channel_joints[c]);
    }
    setup.channels.push_back(channel);
  }
}

SolverSetup buildSetup(HandKind kind, HandSide side) {
  SolverSetup setup;
  const HandModelDef& model = handModel(kind, side);
  const HandKinematics kinematics(model);
  const HandSpec spec = makeSpec(kind, side);
  const int n = spec.num_fingers;

  setup.type = spec.type;
  setup.scaling = spec.scaling;
  setup.huber_beta =
      spec.type == ObjectiveType::DexPilot ? kHuberBetaDexPilot : kHuberBetaVector;
  setup.joint_count = model.joint_count;
  setup.num_fingers = n;
  if (spec.type == ObjectiveType::DexPilot) {
    setup.len_proj = n * (n - 1) / 2;
    setup.len_s1 = n - 1;
    setup.len_s2 = (n - 1) * (n - 2) / 2;
  }

  setup.active_joints = kinematics.activeJoints();
  std::vector<int> active_column(static_cast<size_t>(model.joint_count), -1);
  for (size_t k = 0; k < setup.active_joints.size(); ++k) {
    const HandJointDef& def = model.joints[setup.active_joints[k]];
    active_column[static_cast<size_t>(setup.active_joints[k])] = static_cast<int>(k);
    setup.lower.push_back(def.lower);
    setup.upper.push_back(def.upper);
  }
  for (int j = 0; j < model.joint_count; ++j) {
    if (isRevolute(model.joints[j])) {
      setup.revolute_joints.push_back(j);
    }
  }

  setup.terms = buildTerms(spec, kinematics);
  if (setup.terms.size() != spec.origin_human.size() ||
      setup.terms.size() != spec.task_human.size()) {
    WBC_LOG_ERROR(kTag, "模型 {} 的参考向量数 {} 与人手索引表长度不一致", model.name,
                  setup.terms.size());
  }
  for (size_t i = 0; i < setup.terms.size(); ++i) {
    // yml 里是 WebXR 索引，PICO 索引 = WebXR + 1。
    setup.terms[i].origin_human = spec.origin_human[i] + 1;
    setup.terms[i].task_human = spec.task_human[i] + 1;
    setup.origin_chains.push_back(
        buildChain(model, setup.terms[i].origin_link, active_column));
    setup.task_chains.push_back(buildChain(model, setup.terms[i].task_link, active_column));
  }
  for (int i = 0; i < n - 2; ++i) {
    for (int j = i + 1; j < n - 1; ++j) {
      setup.s2_task.push_back(i);
      setup.s2_origin.push_back(j);
    }
  }

  fillChannels(spec, model, setup);

  setup.valid = setup.terms.size() == spec.origin_human.size() &&
                setup.terms.size() == spec.task_human.size();
  for (const VectorTerm& term : setup.terms) {
    setup.valid = setup.valid && term.origin_link >= 0 && term.task_link >= 0;
  }
  for (const OutputChannel& channel : setup.channels) {
    setup.valid = setup.valid && channel.joint >= 0;
  }
  if (!setup.valid) {
    WBC_LOG_ERROR(kTag, "手部模型配置不完整：link、硬件关节或人手索引表与模型不匹配");
  }
  return setup;
}

// 配置只与（手型, 左右手）有关，全局构建一次后只读共享。
const SolverSetup& solverSetup(HandKind kind, HandSide side) {
  static const std::array<SolverSetup, 6> setups = {
      buildSetup(HandKind::Dex3, HandSide::Left),
      buildSetup(HandKind::Dex3, HandSide::Right),
      buildSetup(HandKind::Brainco, HandSide::Left),
      buildSetup(HandKind::Brainco, HandSide::Right),
      buildSetup(HandKind::Inspire, HandSide::Left),
      buildSetup(HandKind::Inspire, HandSide::Right)};
  const int slot = static_cast<int>(kind) * 2 + (side == HandSide::Right ? 1 : 0);
  return setups[static_cast<size_t>(slot)];
}

// ---------------------------------------------------------------------------
// 腕部坐标系与参考向量
// ---------------------------------------------------------------------------

// 由腕、食指 / 中指 / 小指掌骨的位置构造的腕部坐标系。
struct WristFrame {
  Vec3 origin;
  Vec3 x;  // 腕 → 中指掌骨
  Vec3 y;  // 左手：食指 → 小指；右手：小指 → 食指（已对 x 正交化）
  Vec3 z;  // x × y，掌心 → 手背

  // 变换到机器人手 URDF 基坐标系：v = T · [x y z]ᵀ · (p − o)，T = [[0,0,1],[-1,0,0],[0,-1,0]]。
  Vec3 toRobot(const Vec3& p) const {
    const Vec3 d = p - origin;
    return {dot(z, d), -dot(x, d), -dot(y, d)};
  }
};

bool buildWristFrame(const std::array<Vec3, vr::kHandJointCount>& joints, HandSide side,
                     WristFrame& frame) {
  const Vec3 o = joints[vr::kWrist];
  const Vec3 to_middle = joints[vr::kMiddleMetacarpal] - o;
  if (norm(to_middle) < kMinAxisLength) {
    return false;
  }
  const Vec3 x = normalized(to_middle);
  const Vec3 v_index = joints[vr::kIndexMetacarpal] - o;
  const Vec3 v_little = joints[vr::kLittleMetacarpal] - o;
  Vec3 y_raw = side == HandSide::Left ? v_little - v_index : v_index - v_little;
  y_raw = y_raw - x * dot(y_raw, x);
  if (norm(y_raw) < kMinAxisLength) {
    return false;
  }
  frame.origin = o;
  frame.x = x;
  frame.y = normalized(y_raw);
  frame.z = cross(frame.x, frame.y);
  return true;
}

// ---------------------------------------------------------------------------
// 目标函数、雅可比与求解器
// ---------------------------------------------------------------------------

// 一帧的优化问题：参考向量、权重与正则项参考点。
struct Problem {
  const SolverSetup& setup;
  const HandKinematics& kinematics;
  const std::vector<Vec3>& target;
  const std::vector<double>& weight;  // 已含 1/N
  const std::vector<double>& x_last;
};

// 求解过程中的临时量（按关节索引存放）。
struct Workspace {
  std::vector<double> q_full;
  std::vector<Vec3> positions;
  std::vector<Vec3> axes;
  std::vector<Vec3> origins;
};

double huberLoss(double d, double beta) {
  return d < beta ? 0.5 * d * d / beta : d - 0.5 * beta;
}

// IRLS 权重 huber'(d) / d。
double huberWeight(double d, double beta) { return d < beta ? 1.0 / beta : 1.0 / d; }

// 由主动关节角得到全关节角（展开联动）并做正运动学。
void updateKinematics(const Problem& problem, const std::vector<double>& x, Workspace& ws) {
  const SolverSetup& setup = problem.setup;
  ws.q_full.assign(static_cast<size_t>(setup.joint_count), 0.0);
  for (size_t k = 0; k < setup.active_joints.size(); ++k) {
    ws.q_full[static_cast<size_t>(setup.active_joints[k])] = x[k];
  }
  problem.kinematics.expandMimic(ws.q_full);
  problem.kinematics.forwardKinematics(ws.q_full, ws.positions);
}

// 计算目标函数值（不含梯度）。
double evaluateCost(const Problem& problem, const std::vector<double>& x, Workspace& ws) {
  const SolverSetup& setup = problem.setup;
  updateKinematics(problem, x, ws);
  double cost = 0.0;
  for (size_t i = 0; i < setup.terms.size(); ++i) {
    const VectorTerm& term = setup.terms[i];
    const Vec3 robot = ws.positions[static_cast<size_t>(term.task_link)] -
                       ws.positions[static_cast<size_t>(term.origin_link)];
    const Vec3 error = robot - problem.target[i];
    cost += problem.weight[i] * huberLoss(norm(error), setup.huber_beta);
  }
  for (size_t k = 0; k < x.size(); ++k) {
    const double dx = x[k] - problem.x_last[k];
    cost += kNormalDelta * dx * dx;
  }
  return cost;
}

// 把 link 位置对主动关节的雅可比贡献累加到 jac（一列一个主动关节）：
// ∂p_L/∂q_j = axis_j × (p_L − p_j)。
void accumulateLinkJacobian(const std::vector<JacobianTerm>& chain, const Vec3& link_position,
                            double sign, const Workspace& ws,
                            std::array<Vec3, kMaxActiveJoints>& jac) {
  for (const JacobianTerm& term : chain) {
    const size_t joint = static_cast<size_t>(term.joint);
    const Vec3 contribution = cross(ws.axes[joint], link_position - ws.origins[joint]);
    jac[static_cast<size_t>(term.active)] += contribution * (sign * term.multiplier);
  }
}

// 计算目标函数值、梯度与 Gauss-Newton 近似的 Hessian（IRLS 权重）。
void evaluateDerivatives(const Problem& problem, const std::vector<double>& x, Workspace& ws,
                         double& cost, VecArray& grad, MatArray& hess) {
  const SolverSetup& setup = problem.setup;
  const size_t n = x.size();
  updateKinematics(problem, x, ws);
  ws.axes.assign(static_cast<size_t>(setup.joint_count), Vec3{});
  ws.origins.assign(static_cast<size_t>(setup.joint_count), Vec3{});
  for (int joint : setup.revolute_joints) {
    problem.kinematics.jointFrame(joint, ws.q_full, ws.axes[static_cast<size_t>(joint)],
                                  ws.origins[static_cast<size_t>(joint)]);
  }

  grad.fill(0.0);
  hess.fill(0.0);
  cost = 0.0;
  for (size_t i = 0; i < setup.terms.size(); ++i) {
    const VectorTerm& term = setup.terms[i];
    const Vec3 task_position = ws.positions[static_cast<size_t>(term.task_link)];
    const Vec3 origin_position = ws.positions[static_cast<size_t>(term.origin_link)];
    const Vec3 error = task_position - origin_position - problem.target[i];
    const double d = norm(error);
    cost += problem.weight[i] * huberLoss(d, setup.huber_beta);

    const double w = problem.weight[i] * huberWeight(d, setup.huber_beta);
    std::array<Vec3, kMaxActiveJoints> jac{};
    accumulateLinkJacobian(setup.task_chains[i], task_position, 1.0, ws, jac);
    accumulateLinkJacobian(setup.origin_chains[i], origin_position, -1.0, ws, jac);
    for (size_t a = 0; a < n; ++a) {
      grad[a] += w * dot(error, jac[a]);
      for (size_t b = 0; b < n; ++b) {
        hess[a * n + b] += w * dot(jac[a], jac[b]);
      }
    }
  }
  for (size_t k = 0; k < n; ++k) {
    const double dx = x[k] - problem.x_last[k];
    cost += kNormalDelta * dx * dx;
    grad[k] += 2.0 * kNormalDelta * dx;
    hess[k * n + k] += 2.0 * kNormalDelta;
  }
}

// 列主元高斯消元求解 a·x = b（n ≤ kMaxActiveJoints），奇异时返回 false。
bool solveLinearSystem(MatArray a, VecArray& b, size_t n) {
  for (size_t col = 0; col < n; ++col) {
    size_t pivot = col;
    for (size_t row = col + 1; row < n; ++row) {
      if (std::fabs(a[row * n + col]) > std::fabs(a[pivot * n + col])) {
        pivot = row;
      }
    }
    if (!std::isfinite(a[pivot * n + col]) || std::fabs(a[pivot * n + col]) < 1e-18) {
      return false;
    }
    if (pivot != col) {
      for (size_t k = 0; k < n; ++k) {
        std::swap(a[pivot * n + k], a[col * n + k]);
      }
      std::swap(b[pivot], b[col]);
    }
    for (size_t row = col + 1; row < n; ++row) {
      const double factor = a[row * n + col] / a[col * n + col];
      for (size_t k = col; k < n; ++k) {
        a[row * n + k] -= factor * a[col * n + k];
      }
      b[row] -= factor * b[col];
    }
  }
  for (size_t i = n; i-- > 0;) {
    double sum = b[i];
    for (size_t k = i + 1; k < n; ++k) {
      sum -= a[i * n + k] * b[k];
    }
    b[i] = sum / a[i * n + i];
  }
  return true;
}

bool allFiniteValues(const VecArray& values, size_t n) {
  for (size_t i = 0; i < n; ++i) {
    if (!std::isfinite(values[i])) {
      return false;
    }
  }
  return true;
}

bool allFiniteValues(const MatArray& values, size_t count) {
  for (size_t i = 0; i < count; ++i) {
    if (!std::isfinite(values[i])) {
      return false;
    }
  }
  return true;
}

struct SolveResult {
  bool improved = false;  // 目标值有下降，x 可采用
  int iterations = 0;
  double cost = 0.0;
};

// 带盒约束的 Levenberg-Marquardt：初值为上一帧解，每步投影回 [lower, upper]。
// 目标值不下降或出现非有限值时返回 improved = false，调用方保持上一帧解。
SolveResult solve(const Problem& problem, std::vector<double>& x, Workspace& ws) {
  const SolverSetup& setup = problem.setup;
  const size_t n = x.size();
  VecArray grad{};
  MatArray hess{};
  double cost = 0.0;
  evaluateDerivatives(problem, x, ws, cost, grad, hess);
  if (!std::isfinite(cost) || !allFiniteValues(grad, n) || !allFiniteValues(hess, n * n)) {
    return {};
  }

  SolveResult result;
  result.cost = cost;
  double lambda = kInitialLambda;
  std::vector<double> trial(n);
  for (int iter = 0; iter < kMaxIterations; ++iter) {
    result.iterations = iter + 1;
    MatArray a = hess;
    VecArray step{};
    for (size_t k = 0; k < n; ++k) {
      a[k * n + k] += lambda * (hess[k * n + k] + 1e-6);
      step[k] = -grad[k];
    }
    if (!solveLinearSystem(a, step, n)) {
      lambda *= kLambdaGrow;
      if (lambda > kMaxLambda) {
        break;
      }
      continue;
    }

    double step_norm = 0.0;
    for (size_t k = 0; k < n; ++k) {
      trial[k] = clampValue(x[k] + step[k], setup.lower[k], setup.upper[k]);
      step_norm = std::max(step_norm, std::fabs(trial[k] - x[k]));
    }
    const double trial_cost = evaluateCost(problem, trial, ws);
    if (!std::isfinite(trial_cost) || !(trial_cost < cost)) {
      lambda *= kLambdaGrow;
      if (lambda > kMaxLambda) {
        break;
      }
      continue;
    }

    const double decrease = cost - trial_cost;
    x = trial;
    result.improved = true;
    lambda = std::max(lambda * kLambdaShrink, kMinLambda);
    evaluateDerivatives(problem, x, ws, cost, grad, hess);
    if (!std::isfinite(cost) || !allFiniteValues(grad, n) || !allFiniteValues(hess, n * n)) {
      return {};
    }
    result.cost = cost;
    if (step_norm < kStepTolerance || decrease < kCostTolerance) {
      break;
    }
  }
  return result;
}

// ---------------------------------------------------------------------------
// DexPilot 投影滞回与权重
// ---------------------------------------------------------------------------

// 每帧更新投影状态（跨帧保留），并给出加权后的参考向量与权重。
void updateDexPilot(const SolverSetup& setup, const std::vector<Vec3>& ref,
                    std::vector<bool>& projected, std::vector<Vec3>& target,
                    std::vector<double>& weight) {
  const int n = setup.num_fingers;
  const double inv_count = 1.0 / static_cast<double>(setup.terms.size());
  std::array<double, kMaxVectors> dist{};
  for (int i = 0; i < setup.len_proj; ++i) {
    dist[static_cast<size_t>(i)] = norm(ref[static_cast<size_t>(i)]);
  }
  // S1（拇指与其余指）：距离小于 project_dist 置位，大于 escape_dist 复位，中间保持原状态。
  for (int i = 0; i < setup.len_s1; ++i) {
    const size_t idx = static_cast<size_t>(i);
    if (dist[idx] < kProjectDist) {
      projected[idx] = true;
    } else if (dist[idx] > kEscapeDist) {
      projected[idx] = false;
    }
  }
  // S2（其余指两两之间）：两侧的 S1 向量都已投影且自身距离足够近。
  for (int k = 0; k < setup.len_s2; ++k) {
    const size_t idx = static_cast<size_t>(setup.len_s1 + k);
    const size_t origin = static_cast<size_t>(setup.s2_origin[static_cast<size_t>(k)]);
    const size_t task = static_cast<size_t>(setup.s2_task[static_cast<size_t>(k)]);
    projected[idx] = projected[origin] && projected[task] && dist[idx] <= kProjectDist;
  }

  for (int i = 0; i < setup.len_proj; ++i) {
    const size_t idx = static_cast<size_t>(i);
    const double high = i < setup.len_s1 ? kS1Weight : kS2Weight;
    weight[idx] = (projected[idx] ? high : 1.0) * inv_count;
    if (projected[idx]) {
      const double projected_dist = i < setup.len_s1 ? kEta1 : kEta2;
      target[idx] = ref[idx] * (projected_dist / (dist[idx] + 1e-6));
    } else {
      target[idx] = ref[idx] * setup.scaling;
    }
  }
  for (int f = 0; f < n; ++f) {
    const size_t idx = static_cast<size_t>(setup.len_proj + f);
    weight[idx] = static_cast<double>(setup.len_proj + n) * inv_count;
    target[idx] = ref[idx] * setup.scaling;
  }
}

// vector 型：参考向量乘 scaling_factor，权重全为 1。
void updateVector(const SolverSetup& setup, const std::vector<Vec3>& ref,
                  std::vector<Vec3>& target, std::vector<double>& weight) {
  const double inv_count = 1.0 / static_cast<double>(setup.terms.size());
  for (size_t i = 0; i < ref.size(); ++i) {
    target[i] = ref[i] * setup.scaling;
    weight[i] = inv_count;
  }
}

// ---------------------------------------------------------------------------
// 后处理
// ---------------------------------------------------------------------------

// 一路硬件输出：dex3 直接用弧度，其余按关节角范围归一化。
double channelValue(const OutputChannel& channel, double q) {
  if (!channel.normalize) {
    return q;
  }
  const double ratio =
      clampValue((channel.upper - q) / (channel.upper - channel.lower), 0.0, 1.0);
  return channel.invert ? 1.0 - ratio : ratio;
}

// 把滤波后的全关节角映射到硬件顺序并归一化。
void writeCommand(const SolverSetup& setup, const std::vector<double>& filtered,
                  HandCommand& command) {
  command.size = static_cast<int>(setup.channels.size());
  for (size_t c = 0; c < setup.channels.size(); ++c) {
    const int joint = setup.channels[c].joint;
    const double q = joint >= 0 ? filtered[static_cast<size_t>(joint)] : 0.0;
    command.q[c] = channelValue(setup.channels[c], q);
  }
  for (size_t c = setup.channels.size(); c < command.q.size(); ++c) {
    command.q[c] = 0.0;
  }
}

// 告警限频：每 2 秒最多放行一条，避免高频循环刷日志。
bool warnBudgetAvailable() {
  static std::atomic<int64_t> last_ns{0};
  const int64_t now = std::chrono::duration_cast<std::chrono::nanoseconds>(
                          std::chrono::steady_clock::now().time_since_epoch())
                          .count();
  int64_t previous = last_ns.load(std::memory_order_relaxed);
  if (now - previous < 2000000000LL) {
    return false;
  }
  return last_ns.compare_exchange_strong(previous, now);
}

bool jointsAreFinite(const std::array<Vec3, vr::kHandJointCount>& joints) {
  for (const Vec3& p : joints) {
    if (!isFinite(p)) {
      return false;
    }
  }
  return true;
}

}  // namespace

HandRetargeter::HandRetargeter(HandKind kind, HandSide side)
    : kind_(kind), side_(side), kinematics_(handModel(kind, side)) {
  reset();
}

void HandRetargeter::reset() {
  const SolverSetup& setup = solverSetup(kind_, side_);
  last_q_.resize(setup.active_joints.size());
  for (size_t k = 0; k < last_q_.size(); ++k) {
    last_q_[k] = 0.5 * (setup.lower[k] + setup.upper[k]);
  }
  filtered_q_.clear();
  has_filter_state_ = false;
  projected_.assign(static_cast<size_t>(setup.len_proj), false);
}

int HandRetargeter::commandSize(HandKind kind) {
  return kind == HandKind::Dex3 ? 7 : 6;
}

bool HandRetargeter::retarget(const std::array<Vec3, vr::kHandJointCount>& joints,
                              HandCommand& command) {
  const SolverSetup& setup = solverSetup(kind_, side_);
  if (!setup.valid) {
    WBC_LOG_ERROR(kTag, "手部模型配置不完整，无法重映射");
    return false;
  }
  if (setup.active_joints.size() > static_cast<size_t>(kMaxActiveJoints) ||
      setup.terms.size() > static_cast<size_t>(kMaxVectors)) {
    WBC_LOG_ERROR(kTag, "模型规模超出实现上限（主动关节 {}，向量 {}）", setup.active_joints.size(),
                  setup.terms.size());
    return false;
  }
  if (!jointsAreFinite(joints)) {
    if (warnBudgetAvailable()) {
      WBC_LOG_WARN(kTag, "手部关节位置含非有限值，保持上一帧指令");
    }
    return false;
  }
  WristFrame frame;
  if (!buildWristFrame(joints, side_, frame)) {
    if (warnBudgetAvailable()) {
      WBC_LOG_WARN(kTag, "腕-掌骨向量退化，无法构造腕部坐标系，保持上一帧指令");
    }
    return false;
  }

  // 人手参考向量：v(task) − v(origin)，已变换到机器人手基坐标系。
  std::vector<Vec3> ref(setup.terms.size());
  for (size_t i = 0; i < setup.terms.size(); ++i) {
    ref[i] = frame.toRobot(joints[static_cast<size_t>(setup.terms[i].task_human)]) -
             frame.toRobot(joints[static_cast<size_t>(setup.terms[i].origin_human)]);
  }
  std::vector<Vec3> target(setup.terms.size());
  std::vector<double> weight(setup.terms.size(), 0.0);
  if (setup.type == ObjectiveType::DexPilot) {
    updateDexPilot(setup, ref, projected_, target, weight);
  } else {
    updateVector(setup, ref, target, weight);
  }

  // 求解：初值为上一帧解；目标值不下降或出现非有限值时保持上一帧解。
  std::vector<double> x = last_q_;
  Workspace ws;
  const Problem problem{setup, kinematics_, target, weight, last_q_};
  const SolveResult result = solve(problem, x, ws);
  if (result.improved) {
    last_q_ = x;
  }
  WBC_LOG_DEBUG(kTag, "retarget: 目标值 {:.6f}，迭代 {} 次，采用 {}", result.cost, result.iterations,
                result.improved);

  // 后处理：展开联动 → 一阶低通（首帧直通）→ 硬件顺序与归一化。
  std::vector<double> full(static_cast<size_t>(setup.joint_count), 0.0);
  for (size_t k = 0; k < setup.active_joints.size(); ++k) {
    full[static_cast<size_t>(setup.active_joints[k])] = last_q_[k];
  }
  kinematics_.expandMimic(full);
  if (!has_filter_state_) {
    filtered_q_ = full;
    has_filter_state_ = true;
  } else {
    for (size_t j = 0; j < full.size(); ++j) {
      filtered_q_[j] += kLowPassAlpha * (full[j] - filtered_q_[j]);
    }
  }
  writeCommand(setup, filtered_q_, command);
  return true;
}

}  // namespace wbc::hand
