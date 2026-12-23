#pragma once
// 手臂模型：重力补偿力矩与腕部正运动学，自己实现，不依赖 Pinocchio / CasADi / Eigen。
//
// 模型：连杆表由 scripts/gen_arm_model.py 从 URDF 生成（arm_model_data.h），只含关节原点、
// 关节轴、连杆质量与质心。惯量张量不参与：重力矩与惯量无关。
//
// 重力矩（所有关节速度、加速度为零，根部加速度取 −g）：
//   正向（父 → 子）：a_i = Rᵀ·a_parent，连杆自身的惯性力 F = m·a_i、对连杆原点的力矩 M = com × F；
//   反向（子 → 父）：关节力矩 τ = axis · M（连杆自身 + 所有子连杆），再把 (F, M) 变换回父连杆系累加：
//   F_p += R·F，M_p += R·M + r × (R·F)。
// 除手臂 14 个关节外，其余关节都取零位。
// 结果与 Pinocchio 的 rnea(model, q, 0, 0) 一致（已用删除 Pinocchio 之前的输出逐点对拍）。
//
// 正运动学：腕 yaw 连杆加上沿其 +x 方向 0.05 m 的末端偏置（与参考实现的末端坐标系相同），
// 输出根连杆系下的 [x, y, z, roll, pitch, yaw]（R = Rz(yaw)·Ry(pitch)·Rx(roll)）。
//
// 线程：对象建成后不再变化，两个成员函数都是 const 且无共享状态，可跨线程调用。

#include <array>
#include <cstddef>
#include <cstdint>
#include <iterator>

namespace wbc::manip {

// 手臂关节数：左臂 7 + 右臂 7，顺序与 lowstate 电机 15..28 一致。
constexpr int kArmDof = 14;

enum class ArmJointType : std::uint8_t { Fixed, Revolute, Prismatic };

struct ArmLink {
  std::int16_t parent;   // 父连杆下标；根连杆为 -1
  ArmJointType type;
  double origin_xyz[3];  // 关节原点在父连杆系下的位置（m）
  double origin_rpy[3];  // 关节原点在父连杆系下的姿态（URDF rpy：绕固定轴 x、y、z，弧度）
  double axis[3];        // 关节轴（关节系）；不需要是单位长度，构造时归一化
  double mass;           // 连杆质量（kg）
  double com[3];         // 质心在连杆系下的位置（m）
};

struct ArmModelData {
  const ArmLink* links;     // 按父在前的顺序排列
  std::size_t link_count;
  int arm_joints[kArmDof];  // 手臂 14 个关节对应的连杆下标（每条手臂最后一个是腕 yaw 连杆）
};

class ArmModel {
 public:
  // gravity：重力加速度在根连杆系下的方向与大小（m/s²）。
  // 连杆表非法（为空、超过 kMaxLinks、未按父在前排列、手臂关节下标越界 / 重复 / 指向固定关节、
  // 关节轴为零向量）时抛出 std::runtime_error。
  explicit ArmModel(const ArmModelData& data, const std::array<double, 3>& gravity = {0.0, 0.0, -9.81});

  // 14 个手臂关节的重力矩（N·m）：抵消重力所需的关节力矩。输入含非有限值时返回全零。
  // waist_pitch：腰部俯仰角（rad，正值 = 躯干前俯，即躯干系相对根连杆系绕 +y 转过该角度）。
  // 手臂连杆的根是躯干，躯干前俯时重力在躯干系里的方向跟着转；默认 0（躯干直立）。
  void gravityTorque(const std::array<double, kArmDof>& q, std::array<double, kArmDof>& tau,
                     double waist_pitch = 0.0) const;

  // 左右末端在根连杆系下的 [x, y, z, roll, pitch, yaw]（弧度）。输入含非有限值时返回全零。
  void wristPose(const std::array<double, kArmDof>& q, std::array<double, 6>& left,
                 std::array<double, 6>& right) const;

 private:
  static constexpr std::size_t kMaxLinks = 64;

  struct Link {
    int parent = -1;
    ArmJointType type = ArmJointType::Fixed;
    bool active = false;  // 手臂关节：每次调用按 q 计算变换
    double xyz[3]{};
    double axis[3]{};
    double mass = 0.0;
    double com[3]{};
    double rotation[9]{};  // 关节原点的旋转（行优先）
  };

  // 每个连杆相对父连杆的旋转与原点位置（q：每个连杆的关节角，长度 link_count_）。
  void localTransforms(const double* q, std::array<std::array<double, 9>, kMaxLinks>& rotations,
                       std::array<std::array<double, 3>, kMaxLinks>& offsets) const;

  std::array<Link, kMaxLinks> links_{};
  std::size_t link_count_ = 0;
  std::array<int, kArmDof> arm_joints_{};
  std::array<double, 3> base_acceleration_{};  // −g
};

}  // namespace wbc::manip
