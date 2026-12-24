#pragma once
// 旧版全身遥操作协议（Pose82D，见 reference/82d.md）的 82 维指令数据计算。
//
// 数据布局：
//   frame[0:72]   24 个 SMPL 关节点在根坐标系中的位置（每个关节点 [x, y, z]，单位 m）
//   frame[72:76]  根姿态单位四元数 [w, x, y, z]
//   frame[76:82]  左腕 [roll, pitch, yaw]、右腕 [roll, pitch, yaw]（rad）
//
// 计算方法与旧版程序一致（参考 reference/wbc_nx/src/main.cpp 的 computeFromBodyPoses、
// PicoStreamer::runOnce 与 include/wrist_joystick.hpp）：全身动捕的 24 个关节姿态 →
// 局部轴角 → SMPL-X 前向运动学得到 24 个关节点 → 变换到根坐标系；腕部 6 维由肘、腕的
// 局部旋转按旧版公式得到。偏航锚定由调用方用 retarget::YawAnchor 完成。

#include <array>

#include "common/math.h"
#include "vr/vr_state.h"

namespace wbc::retarget {

constexpr int kPose82dDims = 82;
using Pose82d = std::array<double, kPose82dDims>;

// 全身动捕 → Pose82D。body 必须包含完整的 24 个关节；输入含非有限值时输出里也会有非有限值，
// 由发布器按"丢弃这一帧"处理。根四元数尚未做偏航锚定。
Pose82d computePose82d(const vr::BodyState& body);

// 摇杆 → 腕部偏置（遥操模式下左右摇杆分别控制左右腕：前/后为 pitch，左/右为 yaw）。
// 在 base 的最后 6 维上叠加偏置并按旧版限幅；摇杆在死区内时不改动。
Pose82d applyWristJoystick(const Pose82d& base, double left_axis_x, double left_axis_y,
                           double right_axis_x, double right_axis_y);

}  // namespace wbc::retarget
