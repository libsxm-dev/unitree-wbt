// GMR 风格的人体 → G1 运动重定向：目标准备、两张任务表依次求解、手臂模式。
//
// 与 Python 版 GMR（motion_retarget.py）的对应关系：
//   prepareTargets   ↔ update_targets（坐标变换 + 缩放 + 偏置 + 落地）
//   retargetFullBody ↔ retarget（先表 1 后表 2，warm start）
//   retargetArms     ↔ 自定义手臂任务表，基座固定在站立零位
#include "retarget/gmr_retarget.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>

#include "common/logging.h"
#include "retarget/gmr_config.h"

namespace wbc::retarget {

namespace {

using gmr_config::MatchEntry;

constexpr const char* kTag = "retarget";
constexpr int kQpos = G1Model::kQposSize;
constexpr int kDof = G1Model::kDofCount;
constexpr int kJointOffset = kQpos - G1Model::kJointCount;
constexpr int kRootDof = 6;

// 冷启动预热：构造或 reset() 之后的第一帧，把常规求解序列（全身：表 1 → 表 2；
// 手臂：手臂任务表）重复最多 kWarmupMaxCycles 轮，直到相邻两轮的结果变化小于
// kWarmupTolerance。
// 每帧的常规求解本身就是这个序列，稳态是它的不动点；只把单张表的迭代轮数加大到达不了
// 这个不动点（实测每张表 60 轮首帧后仍有约 0.075 rad 的根偏航漂移），所以预热重复的是
// 整个序列。绝大多数输入几轮内就收敛，kWarmupMaxCycles 只是上限（本机约 20 ms）。
constexpr int kWarmupMaxCycles = 200;
constexpr double kWarmupTolerance = 1e-6;

// 相邻两轮求解结果的最大变化量（36 维 qpos 逐维比较）。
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
  for (const gmr_config::ScaleEntry& entry : gmr_config::kHumanScaleTable) {
    if (entry.joint == joint) {
      return entry.scale;
    }
  }
  return 0.0;
}

// 关节在任务表 1 中的偏置；找不到返回 nullptr。
const MatchEntry* findTableEntry(int joint) {
  for (const MatchEntry& entry : gmr_config::kIkMatchTable1) {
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
      WBC_LOG_WARN(kTag, "全身动捕数据缺失，跳过重定向");
    }
    return false;
  }
  for (const gmr_config::ScaleEntry& entry : gmr_config::kHumanScaleTable) {
    if (!isValidJoint(body, entry.joint)) {
      if (shouldLogWarning()) {
        WBC_LOG_WARN(kTag, "人体关节 {} 的位姿无效，跳过重定向", entry.joint);
      }
      return false;
    }
  }

  const Quat& align = gmr_config::kAlignRotation;
  const Vec3& translation = gmr_config::kAlignTranslation;
  for (int joint = 0; joint < vr::kBodyJointCount; ++joint) {
    AlignedJoint& out = joints[static_cast<std::size_t>(joint)];
    out.valid = false;
  }
  for (const gmr_config::ScaleEntry& entry : gmr_config::kHumanScaleTable) {
    AlignedJoint& out = joints[static_cast<std::size_t>(entry.joint)];
    out.aligned_position = rotate(align, body.positions[entry.joint]) + translation;
    out.aligned_orientation = normalized(align * body.orientations[entry.joint]);
    out.valid = true;
  }

  // p_s = s_root · p_root' + s_k · (p_k' − p_root')：基准项始终用骨盆的缩放系数，
  // 相对项用各关节自己的缩放系数（手臂 0.8 与骨盆 0.9 不同，不能混用）。
  const AlignedJoint& root = joints[vr::kPelvis];
  const Vec3 scaled_root = root.aligned_position * (scaleFor(vr::kPelvis) * scale_ratio);
  for (const gmr_config::ScaleEntry& entry : gmr_config::kHumanScaleTable) {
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
  qpos[2] = gmr_config::kStandingRootHeight;
  qpos[3] = 1.0;
  return qpos;
}

// 把任务表转换成求解器的任务列表。
bool buildTasks(const std::array<MatchEntry, gmr_config::kIkMatchTable1.size()>& table,
                const std::array<Vec3, vr::kBodyJointCount>& positions,
                const std::array<Quat, vr::kBodyJointCount>& orientations,
                std::vector<IkTask>& tasks) {
  const G1Model& model = G1Model::instance();
  tasks.clear();
  tasks.reserve(table.size());
  for (const MatchEntry& entry : table) {
    const int body = model.bodyIndex(entry.robot_frame);
    if (body < 0) {
      WBC_LOG_ERROR(kTag, "任务表中的刚体 {} 不存在", entry.robot_frame);
      return false;
    }
    const std::size_t joint = static_cast<std::size_t>(entry.human_joint);
    IkTask task;
    task.body = body;
    task.target_position = positions[joint];
    task.target_orientation = orientations[joint];
    task.position_weight = entry.position_weight;
    task.orientation_weight = entry.orientation_weight;
    tasks.push_back(task);
  }
  return true;
}

}  // namespace

GmrRetargeter::GmrRetargeter(double actual_human_height)
    : scale_ratio_(actual_human_height / gmr_config::kHumanHeightAssumption),
      solver_(G1Model::instance()) {
  if (!std::isfinite(actual_human_height) || actual_human_height <= 0.0) {
    WBC_LOG_WARN(kTag, "身高 {} 无效，缩放比例按 1 处理", actual_human_height);
    scale_ratio_ = 1.0;
  }
  reset();
}

void GmrRetargeter::reset() {
  qpos_ = standingQpos();
  arm_qpos_ = standingQpos();
  full_body_warmup_pending_ = true;
  arms_warmup_pending_ = true;
}

bool GmrRetargeter::prepareTargets(const vr::BodyState& body, HumanTargets& targets) const {
  std::array<AlignedJoint, vr::kBodyJointCount> joints;
  if (!alignAndScale(body, scale_ratio_, joints)) {
    return false;
  }
  std::array<Vec3, vr::kBodyJointCount> positions{};
  std::array<Quat, vr::kBodyJointCount> orientations{};
  applyOffsets(joints, positions, orientations);
  applyGroundOffset(positions);
  for (int joint = 0; joint < vr::kBodyJointCount; ++joint) {
    const std::size_t index = static_cast<std::size_t>(joint);
    targets[index].valid = joints[index].valid;
    targets[index].position = positions[index];
    targets[index].orientation = orientations[index];
  }
  return true;
}

bool GmrRetargeter::runTable(const std::vector<IkTask>& tasks,
                             std::array<double, G1Model::kQposSize>& qpos,
                             const std::array<bool, G1Model::kDofCount>& active_dofs) {
  const IkOptions options;
  return solver_.solve(tasks, qpos, active_dofs, options);
}

bool GmrRetargeter::retargetFullBody(const vr::BodyState& body,
                                     std::array<double, G1Model::kQposSize>& qpos) {
  HumanTargets targets;
  if (!prepareTargets(body, targets)) {
    return false;
  }
  std::array<Vec3, vr::kBodyJointCount> positions{};
  std::array<Quat, vr::kBodyJointCount> orientations{};
  for (std::size_t joint = 0; joint < targets.size(); ++joint) {
    positions[joint] = targets[joint].position;
    orientations[joint] = targets[joint].orientation;
  }

  std::vector<IkTask> tasks1;
  std::vector<IkTask> tasks2;
  if (!buildTasks(gmr_config::kIkMatchTable1, positions, orientations, tasks1) ||
      !buildTasks(gmr_config::kIkMatchTable2, positions, orientations, tasks2)) {
    return false;
  }

  std::array<bool, kDof> active_dofs;
  active_dofs.fill(true);

  // 表 1 与表 2 依次求解（顺序求解，不是同时求解），在副本上进行，失败时保持上一帧。
  // 冷启动的第一帧把这一序列重复多轮直到收敛（预热），使首帧即到达稳态；
  // 之后的帧只求解一轮。
  const int cycles = full_body_warmup_pending_ ? kWarmupMaxCycles : 1;
  std::array<double, kQpos> work = qpos_;
  for (int cycle = 0; cycle < cycles; ++cycle) {
    const std::array<double, kQpos> before = work;
    if (!runTable(tasks1, work, active_dofs) || !runTable(tasks2, work, active_dofs)) {
      if (shouldLogWarning()) {
        WBC_LOG_WARN(kTag, "全身重定向求解失败，保持上一帧结果");
      }
      return false;
    }
    if (cycles == 1 || maxAbsChange(before, work) < kWarmupTolerance) {
      break;
    }
  }
  if (!allFinite(work.data(), work.size())) {
    if (shouldLogWarning()) {
      WBC_LOG_WARN(kTag, "全身重定向结果含非有限值，保持上一帧结果");
    }
    return false;
  }

  qpos_ = work;
  qpos = work;
  full_body_warmup_pending_ = false;
  WBC_LOG_DEBUG(kTag, "全身重定向：根高度 {:.4f}，残差 {:.4f}", qpos[2], solver_.lastError());
  return true;
}

bool GmrRetargeter::retargetArms(const vr::BodyState& body, std::array<double, 14>& arm_joints) {
  std::array<AlignedJoint, vr::kBodyJointCount> joints;
  if (!alignAndScale(body, scale_ratio_, joints)) {
    return false;
  }

  // 手臂目标取"相对骨盆"的位姿：先去掉骨盆偏航，再平移到机器人基座。
  const MatchEntry* pelvis_entry = findTableEntry(vr::kPelvis);
  if (pelvis_entry == nullptr) {
    WBC_LOG_ERROR(kTag, "任务表缺少骨盆项");
    return false;
  }
  const Quat pelvis = normalized(joints[vr::kPelvis].aligned_orientation *
                                 pelvis_entry->rotation_offset);
  const double yaw = yawFromQuatZ(pelvis);
  const Quat unyaw = quatFromAxisAngle({0.0, 0.0, 1.0}, -yaw);
  const Vec3 base{0.0, 0.0, gmr_config::kStandingRootHeight};

  const G1Model& model = G1Model::instance();
  std::vector<IkTask> tasks;
  tasks.reserve(gmr_config::kArmMatchTable.size());
  for (const MatchEntry& entry : gmr_config::kArmMatchTable) {
    const int body_index = model.bodyIndex(entry.robot_frame);
    if (body_index < 0) {
      WBC_LOG_ERROR(kTag, "手臂任务表中的刚体 {} 不存在", entry.robot_frame);
      return false;
    }
    const AlignedJoint& joint = joints[static_cast<std::size_t>(entry.human_joint)];
    const Vec3 offset = joint.scaled_position - joints[vr::kPelvis].scaled_position;
    const Vec3 relative = rotate(unyaw, offset);
    IkTask task;
    task.body = body_index;
    task.target_position = base + relative;
    task.target_orientation = normalized(conjugate(pelvis) *
                                         (joint.aligned_orientation * entry.rotation_offset));
    task.position_weight = entry.position_weight;
    task.orientation_weight = entry.orientation_weight;
    tasks.push_back(task);
  }

  // 只优化 14 个手臂关节（15~28），躯干与下肢固定在站立零位。
  std::array<bool, kDof> active_dofs{};
  for (int joint = G1Model::kLeftArmFirst; joint < G1Model::kRightArmFirst + 7; ++joint) {
    active_dofs[kRootDof + joint] = true;
  }

  // 冷启动的第一帧把手臂任务表重复求解多轮直到收敛（预热），之后的帧只求解一轮。
  const int cycles = arms_warmup_pending_ ? kWarmupMaxCycles : 1;
  std::array<double, kQpos> work = arm_qpos_;
  for (int cycle = 0; cycle < cycles; ++cycle) {
    const std::array<double, kQpos> before = work;
    if (!runTable(tasks, work, active_dofs)) {
      if (shouldLogWarning()) {
        WBC_LOG_WARN(kTag, "手臂重定向求解失败，保持上一帧结果");
      }
      return false;
    }
    if (cycles == 1 || maxAbsChange(before, work) < kWarmupTolerance) {
      break;
    }
  }
  for (double value : work) {
    if (!std::isfinite(value)) {
      if (shouldLogWarning()) {
        WBC_LOG_WARN(kTag, "手臂重定向结果含非有限值，保持上一帧结果");
      }
      return false;
    }
  }

  arm_qpos_ = work;
  arms_warmup_pending_ = false;
  for (std::size_t i = 0; i < arm_joints.size(); ++i) {
    arm_joints[i] = work[static_cast<std::size_t>(kJointOffset + G1Model::kLeftArmFirst) + i];
  }
  WBC_LOG_DEBUG(kTag, "手臂重定向：残差 {:.4f}", solver_.lastError());
  return true;
}

}  // namespace wbc::retarget
