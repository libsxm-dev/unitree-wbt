// G1（29 自由度）运动学模型：加载生成的刚体表，提供名称查找、关节限位与正运动学。
//
// 正运动学按 MuJoCo 约定：
//   p_i = p_parent + R_parent · pos_i
//   R_i = R_parent · R(quat_i) · Rot(axis_i, q_i)
// 根刚体的位置直接取 qpos[0:3]，四元数取 qpos[3:7]（w, x, y, z）。
#include "retarget/g1_model.h"

#include <cstddef>

#include "common/logging.h"
#include "retarget/g1_model_data.h"

namespace wbc::retarget {

namespace {

constexpr const char* kTag = "retarget";

}  // namespace

const G1Model& G1Model::instance() {
  static const G1Model model;
  return model;
}

G1Model::G1Model() : bodies_(kG1Bodies.begin(), kG1Bodies.end()) {
  joint_body_.fill(-1);
  for (std::size_t i = 0; i < bodies_.size(); ++i) {
    const int joint = bodies_[i].joint;
    if (joint >= 0 && joint < kJointCount) {
      joint_body_[static_cast<std::size_t>(joint)] = static_cast<int>(i);
    }
  }
  for (int joint = 0; joint < kJointCount; ++joint) {
    if (joint_body_[static_cast<std::size_t>(joint)] < 0) {
      WBC_LOG_ERROR(kTag, "关节 {} 在刚体表中没有对应的刚体", joint);
    }
  }
}

int G1Model::bodyIndex(const std::string& name) const {
  for (std::size_t i = 0; i < bodies_.size(); ++i) {
    if (name == bodies_[i].name) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

const std::array<const char*, G1Model::kJointCount>& G1Model::jointNames() {
  return kG1JointNames;
}

void G1Model::forwardKinematics(const std::array<double, kQposSize>& qpos,
                                std::vector<Vec3>& positions,
                                std::vector<Quat>& orientations) const {
  const std::size_t count = bodies_.size();
  positions.resize(count);
  orientations.resize(count);

  // 根刚体：位置与姿态直接来自 qpos。
  positions[0] = {qpos[0], qpos[1], qpos[2]};
  orientations[0] = normalized({qpos[3], qpos[4], qpos[5], qpos[6]});

  // 刚体表按深度优先顺序生成，父刚体一定先于子刚体。
  for (std::size_t i = 1; i < count; ++i) {
    const G1Body& body = bodies_[i];
    const std::size_t parent = static_cast<std::size_t>(body.parent);
    positions[i] = positions[parent] + rotate(orientations[parent], body.pos);
    Quat orientation = orientations[parent] * body.quat;
    if (body.joint >= 0) {
      const double angle = qpos[static_cast<std::size_t>(kQposSize - kJointCount + body.joint)];
      orientation = orientation * quatFromAxisAngle(body.axis, angle);
    }
    orientations[i] = normalized(orientation);
  }
}

}  // namespace wbc::retarget
