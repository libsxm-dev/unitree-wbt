#pragma once
// 本文件由 scripts/gen_g1_model.py 自动生成，请勿手工修改。
// 数据来源：g1_mocap_29dof.xml
//
// G1Body 字段：name, parent, pos, quat(wxyz), joint, axis, lower, upper。
// 根 pelvis 的 parent = -1；无关节 body 的 joint = -1。
// 根刚体的 pos 仅表示站立零位的高度，正运动学时根位置直接取 qpos[0:3]。

#include <array>

#include "retarget/g1_model.h"

namespace wbc::retarget {

// 关节名称（29 个），顺序与 505 协议 _robot 模式 frame[7:36] 一致。
inline constexpr std::array<const char*, 29> kG1JointNames = {
    "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "left_knee",
    "left_ankle_pitch", "left_ankle_roll", "right_hip_pitch", "right_hip_roll",
    "right_hip_yaw", "right_knee", "right_ankle_pitch", "right_ankle_roll",
    "waist_yaw", "waist_roll", "waist_pitch", "left_shoulder_pitch",
    "left_shoulder_roll", "left_shoulder_yaw", "left_elbow", "left_wrist_roll",
    "left_wrist_pitch", "left_wrist_yaw", "right_shoulder_pitch", "right_shoulder_roll",
    "right_shoulder_yaw", "right_elbow", "right_wrist_roll", "right_wrist_pitch",
    "right_wrist_yaw",
};

// 站立零位下根刚体的位置。
inline constexpr std::array<double, 3> kG1StandingRootPos = {0.0, 0.0, 0.793};

// 刚体表（深度优先顺序）。
inline constexpr std::array<G1Body, 38> kG1Bodies = {{
    {"pelvis", -1, {0.0, 0.0, 0.793},
     {1.0, 0.0, 0.0, 0.0}, -1, {0.0, 0.0, 1.0}, 0.0, 0.0},  // -
    {"left_hip_pitch_link", 0, {0.0, 0.064452, -0.1027},
     {1.0, 0.0, 0.0, 0.0}, 0, {0.0, 1.0, 0.0}, -1.57, 1.57},  // left_hip_pitch_joint
    {"left_hip_roll_link", 1, {0.0, 0.052, -0.030465},
     {0.996179, 0.0, -0.0873386, 0.0}, 1, {1.0, 0.0, 0.0}, -0.5236, 1.57},  // left_hip_roll_joint
    {"left_hip_yaw_link", 2, {0.025001, 0.0, -0.12412},
     {1.0, 0.0, 0.0, 0.0}, 2, {0.0, 0.0, 1.0}, -1.57, 1.57},  // left_hip_yaw_joint
    {"left_knee_link", 3, {-0.078273, 0.0021489, -0.17734},
     {0.996179, 0.0, 0.0873386, 0.0}, 3, {0.0, 1.0, 0.0}, -0.087267, 2.8798},  // left_knee_joint
    {"left_ankle_pitch_link", 4, {0.0, -9.4445e-05, -0.30001},
     {1.0, 0.0, 0.0, 0.0}, 4, {0.0, 1.0, 0.0}, -0.87267, 0.5236},  // left_ankle_pitch_joint
    {"left_ankle_roll_link", 5, {0.0, 0.0, -0.017558},
     {1.0, 0.0, 0.0, 0.0}, 5, {1.0, 0.0, 0.0}, -0.2618, 0.2618},  // left_ankle_roll_joint
    {"left_toe_link", 6, {0.1, 0.0, -0.02},
     {1.0, 0.0, 0.0, 0.0}, -1, {0.0, 0.0, 1.0}, 0.0, 0.0},  // -
    {"pelvis_contour_link", 0, {0.0, 0.0, 0.0},
     {1.0, 0.0, 0.0, 0.0}, -1, {0.0, 0.0, 1.0}, 0.0, 0.0},  // -
    {"right_hip_pitch_link", 0, {0.0, -0.064452, -0.1027},
     {1.0, 0.0, 0.0, 0.0}, 6, {0.0, 1.0, 0.0}, -1.57, 1.57},  // right_hip_pitch_joint
    {"right_hip_roll_link", 9, {0.0, -0.052, -0.030465},
     {0.996179, 0.0, -0.0873386, 0.0}, 7, {1.0, 0.0, 0.0}, -1.57, 0.5236},  // right_hip_roll_joint
    {"right_hip_yaw_link", 10, {0.025001, 0.0, -0.12412},
     {1.0, 0.0, 0.0, 0.0}, 8, {0.0, 0.0, 1.0}, -1.57, 1.57},  // right_hip_yaw_joint
    {"right_knee_link", 11, {-0.078273, -0.0021489, -0.17734},
     {0.996179, 0.0, 0.0873386, 0.0}, 9, {0.0, 1.0, 0.0}, -0.087267, 2.8798},  // right_knee_joint
    {"right_ankle_pitch_link", 12, {0.0, 9.4445e-05, -0.30001},
     {1.0, 0.0, 0.0, 0.0}, 10, {0.0, 1.0, 0.0}, -0.87267, 0.5236},  // right_ankle_pitch_joint
    {"right_ankle_roll_link", 13, {0.0, 0.0, -0.017558},
     {1.0, 0.0, 0.0, 0.0}, 11, {1.0, 0.0, 0.0}, -0.2618, 0.2618},  // right_ankle_roll_joint
    {"right_toe_link", 14, {0.1, 0.0, -0.02},
     {1.0, 0.0, 0.0, 0.0}, -1, {0.0, 0.0, 1.0}, 0.0, 0.0},  // -
    {"waist_yaw_link", 0, {0.0, 0.0, 0.0},
     {1.0, 0.0, 0.0, 0.0}, 12, {0.0, 0.0, 1.0}, -1.57, 1.57},  // waist_yaw_joint
    {"waist_roll_link", 16, {-0.0039635, 0.0, 0.044},
     {1.0, 0.0, 0.0, 0.0}, 13, {1.0, 0.0, 0.0}, -0.52, 0.52},  // waist_roll_joint
    {"torso_link", 17, {0.0, 0.0, 0.0},
     {1.0, 0.0, 0.0, 0.0}, 14, {0.0, 1.0, 0.0}, -0.52, 0.52},  // waist_pitch_joint
    {"head_link", 18, {0.0039635, 0.0, -0.044},
     {1.0, 0.0, 0.0, 0.0}, -1, {0.0, 0.0, 1.0}, 0.0, 0.0},  // -
    {"head_mocap", 18, {0.0, 0.0, 0.4},
     {1.0, 0.0, 0.0, 0.0}, -1, {0.0, 0.0, 1.0}, 0.0, 0.0},  // -
    {"imu_in_torso", 18, {-0.03959, -0.00224, 0.14792},
     {1.0, 0.0, 0.0, 0.0}, -1, {0.0, 0.0, 1.0}, 0.0, 0.0},  // -
    {"left_shoulder_pitch_link", 18, {0.0039563, 0.10022, 0.24778},
     {0.990264, 0.139201, 1.38722e-05, -9.86868e-05}, 15, {0.0, 1.0, 0.0},
     -3.0892, 1.149},  // left_shoulder_pitch_joint
    {"left_shoulder_roll_link", 22, {0.0, 0.038, -0.013831},
     {0.990268, -0.139172, 0.0, 0.0}, 16, {1.0, 0.0, 0.0},
     -0.6, 2.2515},  // left_shoulder_roll_joint
    {"left_shoulder_yaw_link", 23, {0.0, 0.00624, -0.1032},
     {1.0, 0.0, 0.0, 0.0}, 17, {0.0, 0.0, 1.0}, -1.4, 2.0},  // left_shoulder_yaw_joint
    {"left_elbow_link", 24, {0.015783, 0.0, -0.080518},
     {1.0, 0.0, 0.0, 0.0}, 18, {0.0, 1.0, 0.0}, -1.0472, 1.7},  // left_elbow_joint
    {"left_wrist_roll_link", 25, {0.1, 0.00188791, -0.01},
     {1.0, 0.0, 0.0, 0.0}, 19, {1.0, 0.0, 0.0}, -1.97222, 1.97222},  // left_wrist_roll_joint
    {"left_wrist_pitch_link", 26, {0.038, 0.0, 0.0},
     {1.0, 0.0, 0.0, 0.0}, 20, {0.0, 1.0, 0.0}, -1.61443, 1.61443},  // left_wrist_pitch_joint
    {"left_wrist_yaw_link", 27, {0.046, 0.0, 0.0},
     {1.0, 0.0, 0.0, 0.0}, 21, {0.0, 0.0, 1.0}, -1.61443, 1.61443},  // left_wrist_yaw_joint
    {"left_rubber_hand", 28, {0.0415, 0.003, 0.0},
     {1.0, 0.0, 0.0, 0.0}, -1, {0.0, 0.0, 1.0}, 0.0, 0.0},  // -
    {"right_shoulder_pitch_link", 18, {0.0039563, -0.10021, 0.24778},
     {0.990264, -0.139201, 1.38722e-05, 9.86868e-05}, 22, {0.0, 1.0, 0.0},
     -3.0892, 1.149},  // right_shoulder_pitch_joint
    {"right_shoulder_roll_link", 30, {0.0, -0.038, -0.013831},
     {0.990268, 0.139172, 0.0, 0.0}, 23, {1.0, 0.0, 0.0},
     -2.2515, 0.6},  // right_shoulder_roll_joint
    {"right_shoulder_yaw_link", 31, {0.0, -0.00624, -0.1032},
     {1.0, 0.0, 0.0, 0.0}, 24, {0.0, 0.0, 1.0}, -2.0, 1.4},  // right_shoulder_yaw_joint
    {"right_elbow_link", 32, {0.015783, 0.0, -0.080518},
     {1.0, 0.0, 0.0, 0.0}, 25, {0.0, 1.0, 0.0}, -1.0472, 1.7},  // right_elbow_joint
    {"right_wrist_roll_link", 33, {0.1, -0.00188791, -0.01},
     {1.0, 0.0, 0.0, 0.0}, 26, {1.0, 0.0, 0.0}, -1.97222, 1.97222},  // right_wrist_roll_joint
    {"right_wrist_pitch_link", 34, {0.038, 0.0, 0.0},
     {1.0, 0.0, 0.0, 0.0}, 27, {0.0, 1.0, 0.0}, -1.61443, 1.61443},  // right_wrist_pitch_joint
    {"right_wrist_yaw_link", 35, {0.046, 0.0, 0.0},
     {1.0, 0.0, 0.0, 0.0}, 28, {0.0, 0.0, 1.0}, -1.61443, 1.61443},  // right_wrist_yaw_joint
    {"right_rubber_hand", 36, {0.0415, -0.003, 0.0},
     {1.0, 0.0, 0.0, 0.0}, -1, {0.0, 0.0, 1.0}, 0.0, 0.0},  // -
}};

}  // namespace wbc::retarget
