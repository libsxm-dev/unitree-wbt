// 灵巧手运动学模型：数据表选择、联动关节展开与正运动学。
//
// 关节变换与 URDF 一致：T_child = T_parent · T(origin_xyz, origin_rpy) · Rot(axis, q)。
// 数据表（hand_model_data.h）由 scripts/gen_hand_models.py 生成，关节按"父关节在前"排列，
// 因此正运动学按索引顺序单趟递推即可。
#include "hand/hand_model.h"

#include <cstring>
#include <string>
#include <vector>

#include "common/logging.h"
#include "hand/hand_model_data.h"

namespace wbc::hand {
namespace {

constexpr const char* kTag = "hand";

// 是否为 revolute 关节：fixed 关节的转轴是零向量。
bool isRevolute(const HandJointDef& joint) { return dot(joint.axis, joint.axis) > 0.0; }

// 取出关节角；q 长度不足时按 0 处理（避免越界，调用方应保证长度等于 joint_count）。
double jointAngle(const std::vector<double>& q, int joint) {
  return joint < static_cast<int>(q.size()) ? q[static_cast<size_t>(joint)] : 0.0;
}

// 把关节的局部变换叠加到父关节位姿上，得到该关节（及其 link）的位姿。
void applyJoint(const HandJointDef& def, double angle, Quat& rot, Vec3& pos) {
  pos += rotate(rot, def.origin_xyz);
  rot = rot * quatFromRpy(def.origin_rpy.x, def.origin_rpy.y, def.origin_rpy.z);
  if (isRevolute(def)) {
    rot = rot * quatFromAxisAngle(def.axis, angle);
  }
}

// 沿父链递归合成关节 joint 的位姿（只计算祖先链，供 jointFrame 使用）。
void composeChain(const HandModelDef& model, const std::vector<double>& q, int joint, Quat& rot,
                  Vec3& pos) {
  const HandJointDef& def = model.joints[joint];
  if (def.parent >= 0) {
    composeChain(model, q, def.parent, rot, pos);
  }
  applyJoint(def, jointAngle(q, joint), rot, pos);
}

}  // namespace

const HandModelDef& handModel(HandKind kind, HandSide side) {
  const bool left = side == HandSide::Left;
  switch (kind) {
    case HandKind::Dex3:
      return left ? kDex3LeftModel : kDex3RightModel;
    case HandKind::Brainco:
      return left ? kBraincoLeftModel : kBraincoRightModel;
    case HandKind::Inspire:
      return left ? kInspireLeftModel : kInspireRightModel;
  }
  return kDex3LeftModel;
}

HandKinematics::HandKinematics(const HandModelDef& model) : model_(model) {
  for (int i = 0; i < model_.joint_count; ++i) {
    const HandJointDef& def = model_.joints[i];
    if (isRevolute(def) && def.mimic_of < 0) {
      active_joints_.push_back(i);
    }
  }

  link_joint_.assign(static_cast<size_t>(model_.link_count > 0 ? model_.link_count : 0), -1);
  for (int i = 0; i < model_.link_count; ++i) {
    for (int j = 0; j < model_.joint_count; ++j) {
      if (std::strcmp(model_.links[i], model_.joints[j].child_link) == 0) {
        link_joint_[static_cast<size_t>(i)] = j;
        break;
      }
    }
    if (link_joint_[static_cast<size_t>(i)] < 0) {
      WBC_LOG_WARN(kTag, "模型 {} 的 link {} 没有对应的关节，正运动学时位置保持为零",
                   model_.name, model_.links[i]);
    }
  }
}

int HandKinematics::linkIndex(const std::string& name) const {
  for (int i = 0; i < model_.link_count; ++i) {
    if (name == model_.links[i]) {
      return i;
    }
  }
  return -1;
}

void HandKinematics::expandMimic(std::vector<double>& q) const {
  if (q.size() != static_cast<size_t>(model_.joint_count)) {
    WBC_LOG_ERROR(kTag, "expandMimic: 关节角长度 {} 与模型 {} 的关节数 {} 不一致", q.size(),
                  model_.name, model_.joint_count);
    return;
  }
  // 源关节一定排在联动关节之前（生成脚本已校验），因此单趟即可处理多级联动。
  for (int i = 0; i < model_.joint_count; ++i) {
    const HandJointDef& def = model_.joints[i];
    if (def.mimic_of < 0) {
      continue;
    }
    if (def.mimic_of >= i) {
      WBC_LOG_ERROR(kTag, "模型 {} 的关节 {} 联动源索引非法", model_.name, def.name);
      continue;
    }
    q[static_cast<size_t>(i)] =
        def.mimic_multiplier * q[static_cast<size_t>(def.mimic_of)] + def.mimic_offset;
  }
}

void HandKinematics::jointFrames(const std::vector<double>& q, std::vector<Vec3>& axes,
                                 std::vector<Vec3>& origins) const {
  const size_t count = static_cast<size_t>(model_.joint_count);
  std::vector<Quat> rots(count);
  axes.assign(count, Vec3{});
  origins.assign(count, Vec3{});
  for (int i = 0; i < model_.joint_count; ++i) {
    const HandJointDef& def = model_.joints[i];
    Quat rot;
    Vec3 pos;
    if (def.parent >= 0) {
      rot = rots[static_cast<size_t>(def.parent)];
      pos = origins[static_cast<size_t>(def.parent)];
    }
    applyJoint(def, jointAngle(q, i), rot, pos);
    rots[static_cast<size_t>(i)] = rot;
    origins[static_cast<size_t>(i)] = pos;
    if (isRevolute(def)) {
      axes[static_cast<size_t>(i)] = rotate(rot, def.axis);
    }
  }
}

void HandKinematics::forwardKinematics(const std::vector<double>& q,
                                       std::vector<Vec3>& link_positions) const {
  if (q.size() != static_cast<size_t>(model_.joint_count)) {
    WBC_LOG_ERROR(kTag, "forwardKinematics: 关节角长度 {} 与模型 {} 的关节数 {} 不一致", q.size(),
                  model_.name, model_.joint_count);
    return;
  }
  std::vector<Vec3> axes;
  std::vector<Vec3> origins;
  jointFrames(q, axes, origins);

  link_positions.assign(static_cast<size_t>(model_.link_count), Vec3{});
  for (int i = 0; i < model_.link_count; ++i) {
    const int joint = link_joint_[static_cast<size_t>(i)];
    if (joint >= 0) {
      link_positions[static_cast<size_t>(i)] = origins[static_cast<size_t>(joint)];
    }
  }
}

void HandKinematics::jointFrame(int joint, const std::vector<double>& q, Vec3& axis,
                                Vec3& origin) const {
  axis = Vec3{};
  origin = Vec3{};
  if (joint < 0 || joint >= model_.joint_count) {
    WBC_LOG_ERROR(kTag, "jointFrame: 模型 {} 的关节索引 {} 越界", model_.name, joint);
    return;
  }
  Quat rot;
  Vec3 pos;
  composeChain(model_, q, joint, rot, pos);
  origin = pos;
  const HandJointDef& def = model_.joints[joint];
  if (isRevolute(def)) {
    axis = rotate(rot, def.axis);
  }
}

}  // namespace wbc::hand
