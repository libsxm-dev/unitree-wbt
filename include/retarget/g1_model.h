#pragma once
// Unitree G1（29 自由度）运动学模型。
//
// 数据表由 scripts/gen_g1_model.py 从 GMR 的机器人模型
// （g1_mocap_29dof.xml）生成，位于 g1_model_data.h。
//
// qpos 约定（36 维）：根位置 3 + 根四元数 (w, x, y, z) 4 + 29 个关节角。
// 29 个关节的顺序与 505 协议 _robot 模式的 frame[7:36] 完全一致：
//   左腿 6（髋 pitch/roll/yaw、膝、踝 pitch/roll）、右腿 6、
//   腰 3（yaw、roll、pitch）、左臂 7、右臂 7。

#include <array>
#include <string>
#include <vector>

#include "common/math.h"

namespace wbc::retarget {

// 机器人身上的一个刚体（link）。
struct G1Body {
  const char* name = "";
  int parent = -1;     // 父刚体索引，根为 -1
  Vec3 pos;            // 相对父刚体的位置
  Quat quat;           // 相对父刚体的姿态（关节转角之前）
  int joint = -1;      // 驱动该刚体的关节序号（0~28），无关节为 -1
  Vec3 axis;           // 关节转轴（刚体自身坐标系）
  double lower = 0.0;  // 关节下限
  double upper = 0.0;  // 关节上限
};

class G1Model {
 public:
  static constexpr int kJointCount = 29;
  static constexpr int kQposSize = 36;
  static constexpr int kDofCount = 35;  // 根 6 自由度 + 29 个关节

  // 关节序号常量（与协议顺序一致）。
  static constexpr int kLeftArmFirst = 15;  // 左臂 7 个关节：15~21
  static constexpr int kRightArmFirst = 22; // 右臂 7 个关节：22~28

  static const G1Model& instance();

  const std::vector<G1Body>& bodies() const { return bodies_; }

  // 按名称查找刚体，找不到返回 -1。
  int bodyIndex(const std::string& name) const;

  // 关节名称（29 个）。
  static const std::array<const char*, kJointCount>& jointNames();

  // 正运动学：计算每个刚体在世界系下的位置与姿态。
  void forwardKinematics(const std::array<double, kQposSize>& qpos, std::vector<Vec3>& positions,
                         std::vector<Quat>& orientations) const;

  // 关节所属刚体索引。
  int jointBody(int joint) const { return joint_body_[joint]; }

  // 关节限位。
  double jointLower(int joint) const { return bodies_[joint_body_[joint]].lower; }
  double jointUpper(int joint) const { return bodies_[joint_body_[joint]].upper; }

 private:
  G1Model();

  std::vector<G1Body> bodies_;
  std::array<int, kJointCount> joint_body_{};
};

}  // namespace wbc::retarget
