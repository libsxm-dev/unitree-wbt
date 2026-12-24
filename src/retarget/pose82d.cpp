// 职责：旧版全身遥操作协议（Pose82D）的 82 维指令数据计算。
//
// 与旧版程序的对应关系（reference/wbc_nx/src/main.cpp）：
//   computeFromBodyPoses      → 本文件 computePose82d() 的前半段（关节位置与根四元数）
//   PicoStreamer::runOnce     → 本文件 computePose82d() 的后半段（腕部 6 维）
//   include/wrist_joystick.hpp → applyWristJoystick()
// 旧版在 60 Hz 目标网格上对"算好的关节位置 / 局部轴角 / 根四元数"做插值；本工程先由
// BodyResampler 对原始动捕数据插值到 50 Hz 再计算，关节位置同样是相邻两帧之间的线性插值。

#include "retarget/pose82d.h"

#include <cmath>
#include <cstddef>

namespace wbc::retarget {
namespace {

// SMPL-X 的 55 个关节：父节点索引与静止位置（旧版程序里的 kSmplParents / kSmplJ）。
constexpr std::array<int, 55> kSmplXParents = {
    -1, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7,
    8, 9, 9, 9, 12, 13, 14, 16, 17, 18, 19,
    15, 15, 15, 20, 25, 26, 20, 28, 29, 20, 31,
    32, 20, 34, 35, 20, 37, 38, 21, 40, 41, 21,
    43, 44, 21, 46, 47, 21, 49, 50, 21, 52, 53,
};

constexpr std::array<Vec3, 55> kSmplXJ = {{
    {0.00312326057, -0.351407468, 0.0120365508},  // 0
    {0.0613126531, -0.444170952, -0.0139646353},
    {-0.0601442158, -0.455315471, -0.0092138201},
    {0.000360562059, -0.241516858, -0.0155810807},
    {0.11600811, -0.822924376, -0.0233606994},
    {-0.104354173, -0.817695558, -0.0260377023},
    {0.00980826095, -0.109663606, -0.0215210654},
    {0.0725546628, -1.22598386, -0.055236645},
    {-0.0889373645, -1.22842336, -0.0462299734},
    {-0.00152215292, -0.0574284494, 0.00692583201},
    {0.119811967, -1.2839812, 0.0629796833},
    {-0.127749771, -1.28675175, 0.0728190243},
    {-0.0136866113, 0.107738607, -0.0246895105},
    {0.0448420048, 0.0275152735, -0.000294650905},
    {-0.0492170788, 0.0269102231, -0.00647406979},
    {0.0110968733, 0.268190414, -0.00395224523},
    {0.164081037, 0.0852432996, -0.0157555901},
    {-0.151794821, 0.0804346725, -0.0191425979},
    {0.41820389, 0.0130927814, -0.0582144447},
    {-0.422944367, 0.0439421907, -0.0456096828},
    {0.670190632, 0.0363140106, -0.060686525},  // 20
    {-0.672211826, 0.0394096449, -0.0609348677},  // 21
    {-0.00466776267, 0.267670691, -0.00959140249},  // 22
    {0.0315992832, 0.310832113, 0.0621951744},
    {-0.0315998755, 0.310831934, 0.0621943437},
    {0.772092462, 0.02762587, -0.041335389},
    {0.804040849, 0.0298441313, -0.0383249447},
    {0.82658577, 0.0274940506, -0.0382703729},
    {0.779588163, 0.0299863424, -0.0646673366},
    {0.81019938, 0.0307937432, -0.0686899945},
    {0.833714783, 0.028784994, -0.07280422},
    {0.754237473, 0.0217746813, -0.104436137},
    {0.769708216, 0.0206431001, -0.116435573},
    {0.785241723, 0.0189785324, -0.127652526},
    {0.767634928, 0.0270463768, -0.0880311728},
    {0.795681715, 0.0285318363, -0.0932971463},
    {0.818503499, 0.027073551, -0.100391433},
    {0.710826397, 0.0183372851, -0.0350756459},
    {0.727842093, 0.0193130989, -0.0100975055},
    {0.748365223, 0.0141535439, 0.005425571},  // 39
    {-0.772092402, 0.0276267808, -0.0413349308},
    {-0.804040551, 0.0298446734, -0.0383240953},
    {-0.826585472, 0.0274952874, -0.0382686853},
    {-0.779588223, 0.0299876984, -0.0646686926},
    {-0.81019938, 0.0307951719, -0.0686915368},
    {-0.833714902, 0.0287858527, -0.0728055611},
    {-0.754238546, 0.0217752066, -0.104437806},
    {-0.769708991, 0.0206431337, -0.116436549},
    {-0.785242379, 0.0189783983, -0.127652839},
    {-0.767635286, 0.027047703, -0.0880335942},
    {-0.795681715, 0.0285329074, -0.0932995006},
    {-0.818503737, 0.0270741172, -0.100392245},
    {-0.710824966, 0.0183352213, -0.0350735225},
    {-0.727840304, 0.0193113182, -0.0100959428},
    {-0.748365939, 0.0141541166, 0.00542560499},  // 54
}};

// 全身动捕 24 个关节的父节点索引（旧版 computeFromBodyPoses 的 parent_indices）。
constexpr std::array<int, 24> kBodyParents = {
    -1, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 9, 9, 12, 13, 14, 16, 17, 18, 19, 20, 22,
};

// 绕 Y 轴 180°：(w, x, y, z) = (0, 0, 1, 0)。
constexpr Quat kYaw180{0.0, 0.0, 1.0, 0.0};

// 归一化；长度过小（<= 1e-8）或非有限值时返回单位四元数（旧版 sanitizeQuat）。
Quat sanitizeQuat(const Quat& q) {
  const double n = std::sqrt(dot(q, q));
  if (!std::isfinite(n) || n <= 1e-8) {
    return {};
  }
  return {q.w / n, q.x / n, q.y / n, q.z / n};
}

// 固定轴 X-Y-Z 的欧拉角（roll, pitch, yaw）：R = Rx(a) · Ry(b) · Rz(g)（旧版 eulerXYZFromQuat）。
Vec3 eulerXyzFromQuat(const Quat& q) {
  const Mat3 r = matFromQuat(q);
  const double beta = std::asin(clampValue(r.m[0][2], -1.0, 1.0));
  if (std::abs(std::cos(beta)) < 1e-8) {
    return {std::atan2(r.m[1][0], r.m[1][1]), beta, 0.0};
  }
  return {std::atan2(-r.m[1][2], r.m[2][2]), beta, std::atan2(-r.m[0][1], r.m[0][0])};
}

// 轴角按给定轴做 twist-swing 分解，返回去掉绕该轴的 twist 之后的 swing（旧版
// decomposeSwingFromAxisAngle）。axis 必须是单位向量。
Quat swingFromAxisAngle(const Vec3& rotation_aa, const Vec3& axis) {
  const double angle = norm(rotation_aa);
  const double safe_angle = angle > 1e-8 ? angle : 1.0;
  const double w = std::cos(angle * 0.5);
  const double s = std::sin(angle * 0.5) / safe_angle;
  const Vec3 v = rotation_aa * s;
  const Quat q = normalized({w, v.x, v.y, v.z});
  const Vec3 v_twist = axis * dot(v, axis);
  const Quat twist = normalized({w, v_twist.x, v_twist.y, v_twist.z});
  return normalized(conjugate(twist) * q);
}

// 死区：绝对值小于 dz 时按 0 处理。
double deadzone(double value, double dz) { return std::abs(value) < dz ? 0.0 : value; }

// SMPL-X 前向运动学：full_pose 为 55 个关节的局部旋转向量（只有前 22 个会被用到，
// 其余按单位旋转），返回 24 个关节点：前 22 个主体关节 + 左右拇指末端（索引 39、54）。
std::array<Vec3, 24> computeHumanJoints(const std::array<Vec3, 55>& full_pose) {
  std::array<Mat3, 55> rotation{};
  std::array<Vec3, 55> position{};
  for (std::size_t i = 0; i < kSmplXParents.size(); ++i) {
    const int parent = kSmplXParents[i];
    Vec3 offset = kSmplXJ[i];
    if (i > 0) {
      offset = kSmplXJ[i] - kSmplXJ[static_cast<std::size_t>(parent)];
    }
    const Mat3 local = matFromQuat(quatFromRotVec(full_pose[i]));
    if (parent < 0) {
      rotation[i] = local;
      position[i] = offset;
    } else {
      const auto p = static_cast<std::size_t>(parent);
      rotation[i] = matMul(rotation[p], local);
      position[i] = matApply(rotation[p], offset) + position[p];
    }
  }
  std::array<Vec3, 24> joints{};
  for (std::size_t i = 0; i < 22; ++i) {
    joints[i] = position[i];
  }
  joints[22] = position[39];
  joints[23] = position[54];
  return joints;
}

}  // namespace

Pose82d computePose82d(const vr::BodyState& body) {
  // 1) 各关节的全局旋转与相对父关节的局部轴角。
  std::array<Quat, 24> global{};
  for (std::size_t i = 0; i < global.size(); ++i) {
    global[i] = normalized(body.orientations[i] * kYaw180);
  }
  std::array<Vec3, 24> pose_aa{};
  for (std::size_t i = 0; i < global.size(); ++i) {
    const int parent = kBodyParents[i];
    const Quat local = parent < 0 ? global[i] : inverse(global[static_cast<std::size_t>(parent)]) * global[i];
    pose_aa[i] = rotVecFromQuat(local);
  }
  std::array<Vec3, 21> smpl_pose{};
  for (std::size_t i = 0; i < smpl_pose.size(); ++i) {
    smpl_pose[i] = pose_aa[i + 1];
  }

  // 2) 根姿态转到 Z-up（绕 X 轴转 90°），再做 SMPL-X 前向运动学。
  Quat global_orient = quatFromRotVec(pose_aa[0]);
  global_orient = normalized(quatFromRotVec({kPi / 2.0, 0.0, 0.0}) * global_orient);
  std::array<Vec3, 55> full_pose{};
  full_pose[0] = rotVecFromQuat(global_orient);
  for (std::size_t i = 0; i < smpl_pose.size(); ++i) {
    full_pose[i + 1] = smpl_pose[i];
  }
  const std::array<Vec3, 24> joints = computeHumanJoints(full_pose);

  // 3) 去掉 SMPL 基准朝向，变换到根坐标系。
  const Quat root = normalized(global_orient * conjugate({0.5, 0.5, 0.5, 0.5}));
  const Quat root_inv = inverse(root);

  Pose82d out{};
  for (std::size_t i = 0; i < joints.size(); ++i) {
    const Vec3 local = rotate(root_inv, joints[i]);
    out[i * 3] = local.x;
    out[i * 3 + 1] = local.y;
    out[i * 3 + 2] = local.z;
  }
  out[72] = root.w;
  out[73] = root.x;
  out[74] = root.y;
  out[75] = root.z;

  // 4) 腕部 6 维：肘部绕 Y 轴的 swing 与腕部局部旋转的欧拉角，按旧版公式组合、限幅。
  const Vec3 l_elbow_swing = eulerXyzFromQuat(sanitizeQuat(swingFromAxisAngle(smpl_pose[17], {0.0, 1.0, 0.0})));
  const Vec3 r_elbow_swing = eulerXyzFromQuat(sanitizeQuat(swingFromAxisAngle(smpl_pose[18], {0.0, 1.0, 0.0})));
  const Vec3 l_wrist = eulerXyzFromQuat(quatFromRotVec(smpl_pose[19]));
  const Vec3 r_wrist = eulerXyzFromQuat(quatFromRotVec(smpl_pose[20]));

  const double l0 = -(l_elbow_swing.x + l_wrist.x);
  const double l1 = -l_wrist.y;
  const double l2 = -(l_elbow_swing.z + l_wrist.z);
  const double r0 = -(r_elbow_swing.x + r_wrist.x);
  const double r1 = -r_wrist.y;
  const double r2 = r_elbow_swing.z + r_wrist.z;

  out[76] = clampValue(deadzone(-l0, 0.03), -0.9, 0.9);
  out[77] = clampValue(deadzone(-l1, 0.03), -0.8, 0.8);
  out[78] = clampValue(deadzone(-l2, 0.03), -0.8, 0.8);
  out[79] = clampValue(deadzone(r0, 0.03), -0.9, 0.9);
  out[80] = clampValue(deadzone(r1, 0.03), -0.8, 0.8);
  out[81] = clampValue(deadzone(r2, 0.03), -0.8, 0.8);
  return out;
}

Pose82d applyWristJoystick(const Pose82d& base, double left_axis_x, double left_axis_y,
                           double right_axis_x, double right_axis_y) {
  constexpr double kStickDeadzone = 0.05;
  constexpr double kGain = 1.1;
  constexpr double kLimit = 1.5;
  constexpr std::size_t kLeftPitch = 77;
  constexpr std::size_t kLeftYaw = 78;
  constexpr std::size_t kRightPitch = 80;
  constexpr std::size_t kRightYaw = 81;

  // 摇杆值：死区内为 0，死区外线性映射到 [-1, 1]。
  const auto stickValue = [](double value) {
    if (!std::isfinite(value) || std::abs(value) <= kStickDeadzone) {
      return 0.0;
    }
    const double bounded = clampValue(value, -1.0, 1.0);
    return std::copysign((std::abs(bounded) - kStickDeadzone) / (1.0 - kStickDeadzone), bounded);
  };

  Pose82d out = base;
  const auto addOffset = [&out, &base](std::size_t index, double offset) {
    if (offset != 0.0) {
      out[index] = clampValue(base[index] + offset, -kLimit, kLimit);
    }
  };
  addOffset(kLeftYaw, -kGain * stickValue(left_axis_x));
  addOffset(kLeftPitch, kGain * stickValue(left_axis_y));
  addOffset(kRightYaw, -kGain * stickValue(right_axis_x));
  addOffset(kRightPitch, kGain * stickValue(right_axis_y));
  return out;
}

}  // namespace wbc::retarget
