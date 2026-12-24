#pragma once
// GMR 重定向的配置常量表。
//
// 来源：
//   - 缩放表与两张任务表：GMR 仓库 general_motion_retargeting/ik_configs/xrobot_to_g1.json
//     （params.py 中 "pico" → "unitree_g1" 实际指向该文件）；
//   - Pico → 机器人坐标变换：wbc_pico_new/core/teleop/pico_data_thread.py
//     （PicoReader._GMR_ROTATION / _GMR_TRANSLATION），旧版 reference/wbc_nx/src/gmr.cpp 同值。
//
// 任务表项的格式与 JSON 一致：
//   [人体关节, 位置权重, 姿态权重, 位置偏置(机体系), 旋转偏置四元数(wxyz)]
// 两张表的偏置完全相同（GMR 运行时对两张表都只用表 1 的偏置）。

#include <array>

#include "common/math.h"
#include "vr/vr_state.h"

namespace wbc::retarget::gmr_config {

using wbc::Quat;
using wbc::Vec3;

// 标定时的假设身高（米）：实际身高 / 该值 = 缩放比例修正。
constexpr double kHumanHeightAssumption = 1.8;

// 地面高度（GMR 的 ground_height 字段）。
constexpr double kGroundHeight = 0.0;

// 人体缩放表的一项。
struct ScaleEntry {
  int joint;    // vr::BodyJoint 索引
  double scale;
};

// 人体关节缩放表（human_scale_table）。不在表中的关节不参与重定向。
inline constexpr std::array<ScaleEntry, 14> kHumanScaleTable = {{
    {vr::kPelvis, 0.9},
    {vr::kSpine3, 0.9},
    {vr::kLeftHip, 0.9},
    {vr::kRightHip, 0.9},
    {vr::kLeftKnee, 0.9},
    {vr::kRightKnee, 0.9},
    {vr::kLeftFoot, 0.9},
    {vr::kRightFoot, 0.9},
    {vr::kLeftShoulder, 0.8},
    {vr::kRightShoulder, 0.8},
    {vr::kLeftElbow, 0.8},
    {vr::kRightElbow, 0.8},
    {vr::kLeftWrist, 0.8},
    {vr::kRightWrist, 0.8},
}};

// 任务表的一项：机器人刚体名 → 人体关节、权重与偏置。
struct MatchEntry {
  const char* robot_frame;
  int human_joint;
  double position_weight;
  double orientation_weight;
  Vec3 position_offset;
  Quat rotation_offset;  // (w, x, y, z)
};

// 躯干与下肢共用的旋转偏置。
constexpr Quat kBodyRotOffset{-0.5, 0.5, -0.5, -0.5};
constexpr Quat kLeftShoulderRotOffset{0.7071067811865475, 0.0, 0.7071067811865475, 0.0};
constexpr Quat kRightShoulderRotOffset{0.0, 0.7071067811865475, 0.0, -0.7071067811865475};
constexpr Quat kLeftArmRotOffset{0.0, 0.0, 1.0, 0.0};
constexpr Quat kRightArmRotOffset{0.0, 1.0, 0.0, 0.0};

// ik_match_table1：先跟踪姿态与脚的位置。
inline constexpr std::array<MatchEntry, 14> kIkMatchTable1 = {{
    {"pelvis", vr::kPelvis, 0.0, 10.0, {0.0, 0.0, 0.0}, kBodyRotOffset},
    {"left_hip_yaw_link", vr::kLeftHip, 0.0, 10.0, {0.0, 0.0, 0.0}, kBodyRotOffset},
    {"left_knee_link", vr::kLeftKnee, 0.0, 10.0, {0.0, 0.0, 0.0}, kBodyRotOffset},
    {"left_toe_link", vr::kLeftFoot, 100.0, 10.0, {0.05, 0.0, 0.0}, kBodyRotOffset},
    {"right_hip_yaw_link", vr::kRightHip, 0.0, 10.0, {0.0, 0.0, 0.0}, kBodyRotOffset},
    {"right_knee_link", vr::kRightKnee, 0.0, 10.0, {0.0, 0.0, 0.0}, kBodyRotOffset},
    {"right_toe_link", vr::kRightFoot, 100.0, 10.0, {0.05, 0.0, 0.0}, kBodyRotOffset},
    {"torso_link", vr::kSpine3, 0.0, 10.0, {0.0, 0.0, 0.0}, kBodyRotOffset},
    {"left_shoulder_yaw_link", vr::kLeftShoulder, 0.0, 10.0, {0.0, 0.0, 0.0},
     kLeftShoulderRotOffset},
    {"left_elbow_link", vr::kLeftElbow, 0.0, 10.0, {0.0, 0.0, 0.0}, kLeftArmRotOffset},
    {"left_wrist_yaw_link", vr::kLeftWrist, 0.0, 10.0, {0.0, 0.0, 0.0}, kLeftArmRotOffset},
    {"right_shoulder_yaw_link", vr::kRightShoulder, 0.0, 10.0, {0.0, 0.0, 0.0},
     kRightShoulderRotOffset},
    {"right_elbow_link", vr::kRightElbow, 0.0, 10.0, {0.0, 0.0, 0.0}, kRightArmRotOffset},
    {"right_wrist_yaw_link", vr::kRightWrist, 0.0, 10.0, {0.0, 0.0, 0.0}, kRightArmRotOffset},
}};

// ik_match_table2：在表 1 的结果上补跟踪骨盆、髋、膝的位置。
// 两张表按顺序一一对应（同一刚体、同一关节、同一偏置），只有权重不同。
inline constexpr std::array<MatchEntry, 14> kIkMatchTable2 = {{
    {"pelvis", vr::kPelvis, 10.0, 5.0, {0.0, 0.0, 0.0}, kBodyRotOffset},
    {"left_hip_yaw_link", vr::kLeftHip, 10.0, 5.0, {0.0, 0.0, 0.0}, kBodyRotOffset},
    {"left_knee_link", vr::kLeftKnee, 10.0, 5.0, {0.0, 0.0, 0.0}, kBodyRotOffset},
    {"left_toe_link", vr::kLeftFoot, 100.0, 10.0, {0.05, 0.0, 0.0}, kBodyRotOffset},
    {"right_hip_yaw_link", vr::kRightHip, 10.0, 5.0, {0.0, 0.0, 0.0}, kBodyRotOffset},
    {"right_knee_link", vr::kRightKnee, 10.0, 5.0, {0.0, 0.0, 0.0}, kBodyRotOffset},
    {"right_toe_link", vr::kRightFoot, 100.0, 10.0, {0.05, 0.0, 0.0}, kBodyRotOffset},
    {"torso_link", vr::kSpine3, 0.0, 10.0, {0.0, 0.0, 0.0}, kBodyRotOffset},
    {"left_shoulder_yaw_link", vr::kLeftShoulder, 0.0, 10.0, {0.0, 0.0, 0.0},
     kLeftShoulderRotOffset},
    {"left_elbow_link", vr::kLeftElbow, 0.0, 10.0, {0.0, 0.0, 0.0}, kLeftArmRotOffset},
    {"left_wrist_yaw_link", vr::kLeftWrist, 0.0, 10.0, {0.0, 0.0, 0.0}, kLeftArmRotOffset},
    {"right_shoulder_yaw_link", vr::kRightShoulder, 0.0, 10.0, {0.0, 0.0, 0.0},
     kRightShoulderRotOffset},
    {"right_elbow_link", vr::kRightElbow, 0.0, 10.0, {0.0, 0.0, 0.0}, kRightArmRotOffset},
    {"right_wrist_yaw_link", vr::kRightWrist, 0.0, 10.0, {0.0, 0.0, 0.0}, kRightArmRotOffset},
}};

// _arm_loco 模式的手臂任务表：只跟踪腕与肘，不建肩部任务。
// xrobot 配置下手腕位置权重为 0，这里按调研建议给腕位置权重 50、肘位置权重 5。
inline constexpr std::array<MatchEntry, 4> kArmMatchTable = {{
    {"left_wrist_yaw_link", vr::kLeftWrist, 50.0, 10.0, {0.0, 0.0, 0.0}, kLeftArmRotOffset},
    {"left_elbow_link", vr::kLeftElbow, 5.0, 10.0, {0.0, 0.0, 0.0}, kLeftArmRotOffset},
    {"right_wrist_yaw_link", vr::kRightWrist, 50.0, 10.0, {0.0, 0.0, 0.0}, kRightArmRotOffset},
    {"right_elbow_link", vr::kRightElbow, 5.0, 10.0, {0.0, 0.0, 0.0}, kRightArmRotOffset},
}};

// Pico（Y-up）→ 机器人（Z-up）坐标变换：p' = R_align·p + T_align，q' = R_align ⊗ q。
// R_align 为绕 x 轴 +90°：(x, y, z) → (x, −z, y)。
constexpr Quat kAlignRotation{0.7071067811865476, 0.7071067811865476, 0.0, 0.0};
constexpr Vec3 kAlignTranslation{-0.1576, 0.2947, 1.65};

// 机器人站立零位时根刚体的高度（米），手臂模式以此为固定基座。
constexpr double kStandingRootHeight = 0.793;

}  // namespace wbc::retarget::gmr_config
