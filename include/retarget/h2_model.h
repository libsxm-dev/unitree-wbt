#pragma once
// H2（31 自由度）运动学模型。
//
// 数据表由 scripts/gen_h2_model.py 从 H2.urdf 生成，位于 h2_model_data.h。
//
// qpos 约定（38 维）：根位置 3 + 根四元数 (w, x, y, z) 4 + 31 个关节角。
// 31 个关节的顺序与 H2.urdf 中的关节出现顺序一致：
//   左腿 6（髋 pitch/roll/yaw、膝、踝 roll、踝 pitch）、右腿 6、
//   腰 3（yaw、roll、pitch）、头 2（pitch、yaw）、左臂 7、右臂 7。
// URDF 中的浮动基座关节是注释掉的，骨盆即根刚体（根位置与根姿态由 qpos 给出）。

#include <array>
#include <string>
#include <vector>

#include "common/math.h"

namespace wbc::retarget {

// 机器人身上的一个刚体（link）。
struct H2Body {
  const char* name = "";
  int parent = -1;     // 父刚体索引，根为 -1
  Vec3 pos;            // 相对父刚体的位置
  Quat quat;           // 相对父刚体的姿态（关节转角之前）
  int joint = -1;      // 驱动该刚体的关节序号（0~30），无关节为 -1
  Vec3 axis;           // 关节转轴（刚体自身坐标系）
  double lower = 0.0;  // 关节下限
  double upper = 0.0;  // 关节上限
};

class H2Model {
 public:
  static constexpr int kJointCount = 31;
  static constexpr int kQposSize = 38;
  static constexpr int kDofCount = 37;  // 根 6 自由度 + 31 个关节

  // 关节序号常量（与 H2.urdf 的关节顺序一致）。
  static constexpr int kHeadPitchJoint = 15;  // head_pitch_joint
  static constexpr int kHeadYawJoint = 16;    // head_yaw_joint
  static constexpr int kLeftArmFirst = 17;    // 左臂 7 个关节：17~23
  static constexpr int kRightArmFirst = 24;   // 右臂 7 个关节：24~30

  static const H2Model& instance();

  const std::vector<H2Body>& bodies() const { return bodies_; }

  // 按名称查找刚体，找不到返回 -1。
  int bodyIndex(const std::string& name) const;

  // 关节名称（31 个）。
  static const std::array<const char*, kJointCount>& jointNames();

  // 正运动学：计算每个刚体在世界系下的位置与姿态。
  void forwardKinematics(const std::array<double, kQposSize>& qpos, std::vector<Vec3>& positions,
                         std::vector<Quat>& orientations) const;

  // 关节所属刚体索引。
  int jointBody(int joint) const { return joint_body_[static_cast<std::size_t>(joint)]; }

  // 关节限位。
  double jointLower(int joint) const {
    return bodies_[static_cast<std::size_t>(joint_body_[static_cast<std::size_t>(joint)])].lower;
  }
  double jointUpper(int joint) const {
    return bodies_[static_cast<std::size_t>(joint_body_[static_cast<std::size_t>(joint)])].upper;
  }

 private:
  H2Model();

  std::vector<H2Body> bodies_;
  std::array<int, kJointCount> joint_body_{};
};

}  // namespace wbc::retarget
