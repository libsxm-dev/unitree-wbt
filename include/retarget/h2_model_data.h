#pragma once
// 本文件由 scripts/gen_h2_model.py 自动生成，请勿手工修改。
// 数据来源：H2.urdf
//
// H2Body 字段：name, parent, pos, quat(wxyz), joint, axis, lower, upper。
// 根 pelvis 的 parent = -1；无关节 body 的 joint = -1。
// 根刚体的 pos 仅表示站立零位的高度，正运动学时根位置直接取 qpos[0:3]。
// 站立高度 = 零位姿态下全部连杆网格的最低点落在 z = 0 时的骨盆高度。

#include <array>

#include "retarget/h2_model.h"

namespace wbc::retarget {

// 关节名称（31 个），顺序与 URDF 中的关节出现顺序一致。
inline constexpr std::array<const char*, 31> kH2JointNames = {
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint", "left_knee_joint",
    "left_ankle_roll_joint", "left_ankle_pitch_joint", "right_hip_pitch_joint", "right_hip_roll_joint",
    "right_hip_yaw_joint", "right_knee_joint", "right_ankle_roll_joint", "right_ankle_pitch_joint",
    "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint", "head_pitch_joint",
    "head_yaw_joint", "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
    "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint", "right_elbow_joint",
    "right_wrist_roll_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint",
};

// 站立零位下根刚体的位置。
inline constexpr std::array<double, 3> kH2StandingRootPos = {0.0, 0.0, 1.0388215374015455};

// 刚体表（深度优先顺序）。
inline constexpr std::array<H2Body, 32> kH2Bodies = {{
    {"pelvis", -1, {0.0, 0.0, 1.0388215374015455},
     {1.0, 0.0, 0.0, 0.0}, -1, {0.0, 0.0, 1.0}, 0.0, 0.0},  // -
    {"left_hip_pitch_link", 0, {0.0, 0.08038, -0.046407},
     {0.9659256678396477, -0.2588196364430847, 0.0, 0.0}, 0, {0.0, 1.0, 0.0}, -2.4525975, 2.7754225},  // left_hip_pitch_joint
    {"left_hip_roll_link", 1, {0.041774, 0.0635, -0.019},
     {0.9659256678396477, 0.2588196364430847, 0.0, 0.0}, 1, {1.0, 0.0, 0.0}, -0.467441, 2.1688605},  // left_hip_roll_joint
    {"left_hip_yaw_link", 2, {-0.028187, -0.0095, -0.0737},
     {1.0, 0.0, 0.0, 0.0}, 2, {0.0, 0.0, 1.0}, -2.827, 2.827},  // left_hip_yaw_joint
    {"left_knee_link", 3, {-0.010308, 0.022549, -0.31959},
     {1.0, 0.0, 0.0, 0.0}, 3, {0.0, 1.0, 0.0}, -0.08725, 2.53025},  // left_knee_joint
    {"left_ankle_roll_link", 4, {0.032719, -0.023002, -0.49662},
     {1.0, 0.0, 0.0, 0.0}, 4, {1.0, 0.0, 0.0}, -0.3490658503, 0.296705972783},  // left_ankle_roll_joint
    {"left_ankle_pitch_link", 5, {-0.014516, -0.0373, 0.0},
     {1.0, 0.0, 0.0, 0.0}, 5, {0.0, 1.0, 0.0}, -1.13446401358, 0.61086523808},  // left_ankle_pitch_joint
    {"right_hip_pitch_link", 0, {0.0, -0.08038, -0.046407},
     {0.9659256678396477, 0.2588196364430847, 0.0, 0.0}, 6, {0.0, 1.0, 0.0}, -2.4525975, 2.7754225},  // right_hip_pitch_joint
    {"right_hip_roll_link", 7, {0.041774, -0.0635, -0.019},
     {0.9659256678396477, -0.2588196364430847, 0.0, 0.0}, 7, {1.0, 0.0, 0.0}, -2.1688605, 0.467441},  // right_hip_roll_joint
    {"right_hip_yaw_link", 8, {-0.028187, 0.0095, -0.0737},
     {1.0, 0.0, 0.0, 0.0}, 8, {0.0, 0.0, 1.0}, -2.827, 2.827},  // right_hip_yaw_joint
    {"right_knee_link", 9, {-0.010308, -0.022549, -0.31959},
     {1.0, 0.0, 0.0, 0.0}, 9, {0.0, 1.0, 0.0}, -0.08725, 2.53025},  // right_knee_joint
    {"right_ankle_roll_link", 10, {0.032719, 0.023002, -0.49662},
     {1.0, 0.0, 0.0, 0.0}, 10, {1.0, 0.0, 0.0}, -0.296705972783, 0.3490658503},  // right_ankle_roll_joint
    {"right_ankle_pitch_link", 11, {-0.014516, 0.0373, 0.0},
     {1.0, 0.0, 0.0, 0.0}, 11, {0.0, 1.0, 0.0}, -1.13446401358, 0.61086523808},  // right_ankle_pitch_joint
    {"waist_yaw_link", 0, {0.0, 0.0, 0.090537},
     {1.0, 0.0, 0.0, 0.0}, 12, {0.0, 0.0, 1.0}, -1.7453, 1.7453},  // waist_yaw_joint
    {"waist_roll_link", 13, {0.0, 0.0, 0.0325},
     {1.0, 0.0, 0.0, 0.0}, 13, {1.0, 0.0, 0.0}, -0.5236, 0.5236},  // waist_roll_joint
    {"torso_link", 14, {0.0, 0.0, 0.0},
     {1.0, 0.0, 0.0, 0.0}, 14, {0.0, 1.0, 0.0}, -0.43633, 0.5236},  // waist_pitch_joint
    {"head_pitch_link", 15, {-0.0001147, -0.0189, 0.4218},
     {1.0, 0.0, 0.0, 0.0}, 15, {0.0, 1.0, 0.0}, -0.5236, 0.83775},  // head_pitch_joint
    {"head_yaw_link", 16, {0.0, 0.0189, 0.1335},
     {1.0, 0.0, 0.0, 0.0}, 16, {0.0, 0.0, 1.0}, -1.7453, 1.7453},  // head_yaw_joint
    {"left_shoulder_pitch_link", 15, {0.0030848, 0.11, 0.36008},
     {0.990959113427671, 0.13416421100518688, 0.0, 0.0}, 17, {0.0, 1.0, 0.0}, -2.618, 1.2},  // left_shoulder_pitch_joint
    {"left_shoulder_roll_link", 18, {-0.0032074, 0.059938, -0.039865},
     {0.990959113427671, -0.13416421100518688, 0.0, 0.0}, 18, {1.0, 0.0, 0.0}, -0.517, 1.8},  // left_shoulder_roll_joint
    {"left_shoulder_yaw_link", 19, {-0.0025601, 0.0036752, -0.10421},
     {1.0, 0.0, 0.0, 0.0}, 19, {0.0, 0.0, 1.0}, -1.57, 1.57},  // left_shoulder_yaw_joint
    {"left_elbow_link", 20, {0.016655, 0.02211, -0.12792},
     {1.0, 0.0, 0.0, 0.0}, 20, {0.0, 1.0, 0.0}, -0.986, 1.6},  // left_elbow_joint
    {"left_wrist_roll_link", 21, {0.13119, -0.021497, -0.013769},
     {1.0, 0.0, 0.0, 0.0}, 21, {1.0, 0.0, 0.0}, -1.65, 1.65},  // left_wrist_roll_joint
    {"left_wrist_pitch_link", 22, {0.037994, 0.031144, 0.00045104},
     {1.0, 0.0, 0.0, 0.0}, 22, {0.0, 1.0, 0.0}, -0.576, 0.576},  // left_wrist_pitch_joint
    {"left_wrist_yaw_link", 23, {0.069283, -0.031045, -0.0006247},
     {1.0, 0.0, 0.0, 0.0}, 23, {0.0, 0.0, 1.0}, -1.22, 1.22},  // left_wrist_yaw_joint
    {"right_shoulder_pitch_link", 15, {0.0030848, -0.11, 0.36008},
     {0.990959113427671, -0.13416421100518688, 0.0, 0.0}, 24, {0.0, 1.0, 0.0}, -2.618, 1.2},  // right_shoulder_pitch_joint
    {"right_shoulder_roll_link", 25, {-0.0032074, -0.059938, -0.039865},
     {0.990959113427671, 0.13416421100518688, 0.0, 0.0}, 25, {1.0, 0.0, 0.0}, -1.8, 0.517},  // right_shoulder_roll_joint
    {"right_shoulder_yaw_link", 26, {-0.0025601, -0.0036752, -0.10421},
     {1.0, 0.0, 0.0, 0.0}, 26, {0.0, 0.0, 1.0}, -1.57, 1.57},  // right_shoulder_yaw_joint
    {"right_elbow_link", 27, {0.016655, -0.02211, -0.12792},
     {1.0, 0.0, 0.0, 0.0}, 27, {0.0, 1.0, 0.0}, -0.986, 1.6},  // right_elbow_joint
    {"right_wrist_roll_link", 28, {0.13119, 0.021497, -0.013769},
     {1.0, 0.0, 0.0, 0.0}, 28, {1.0, 0.0, 0.0}, -1.65, 1.65},  // right_wrist_roll_joint
    {"right_wrist_pitch_link", 29, {0.037994, -0.031144, 0.00045104},
     {1.0, 0.0, 0.0, 0.0}, 29, {0.0, 1.0, 0.0}, -0.576, 0.576},  // right_wrist_pitch_joint
    {"right_wrist_yaw_link", 30, {0.069283, 0.031045, -0.0006247},
     {1.0, 0.0, 0.0, 0.0}, 30, {0.0, 0.0, 1.0}, -1.22, 1.22},  // right_wrist_yaw_joint
}};

}  // namespace wbc::retarget
