// 本文件由 scripts/gen_hand_models.py 自动生成，请勿手工修改。
// 数据来源：reference/xr_teleoperate/assets/{unitree_hand,brainco_hand,inspire_hand}/*.urdf
// 关节按「父关节在前」的拓扑顺序排列；根 link 对应 parent = -1 的根关节。
#pragma once

#include "hand/hand_model.h"

namespace wbc::hand {

// ---- dex3_left ----
inline constexpr HandJointDef kDex3LeftJoints[] = {
  // 字段顺序：name, parent, origin_xyz, origin_rpy, axis, lower, upper,
  //           mimic_of, mimic_multiplier, mimic_offset, child_link
  {"base_link_root", -1, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1, 1.0, 0.0,
   "base_link"},
  {"base_thumb", 0, {-0.015, 0.015, 0.02}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1, 1.0, 0.0,
   "base_link_thumb"},
  {"base_index", 0, {-0.015, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1, 1.0, 0.0,
   "base_link_index"},
  {"base_middle", 0, {-0.015, 0.0, -0.03}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1, 1.0, 0.0,
   "base_link_middle"},
  {"base", 0, {0.0, 0.0, 0.0}, {0.0, 0.0, -1.57}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1, 1.0, 0.0,
   "left_hand_palm_link"},
  {"left_hand_thumb_0_joint", 4, {0.0255, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, -1.04719755,
   1.04719755, -1, 1.0, 0.0, "left_hand_thumb_0_link"},
  {"left_hand_thumb_1_joint", 5, {-0.0025, -0.0193, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0},
   -0.72431163, 0.92, -1, 1.0, 0.0, "left_hand_thumb_1_link"},
  {"left_hand_thumb_2_joint", 6, {0.0, -0.0458, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 0.0,
   1.74532925, -1, 1.0, 0.0, "left_hand_thumb_2_link"},
  {"left_hand_middle_0_joint", 4, {0.0777, 0.0016, -0.0285}, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0},
   -1.57079632, 0.0, -1, 1.0, 0.0, "left_hand_middle_0_link"},
  {"left_hand_middle_1_joint", 8, {0.0458, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, -1.74532925,
   0.0, -1, 1.0, 0.0, "left_hand_middle_1_link"},
  {"left_hand_index_0_joint", 4, {0.0777, 0.0016, 0.0285}, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0},
   -1.57079632, 0.0, -1, 1.0, 0.0, "left_hand_index_0_link"},
  {"left_hand_index_1_joint", 10, {0.0458, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, -1.74532925,
   0.0, -1, 1.0, 0.0, "left_hand_index_1_link"},
  {"thumb_tip_joint", 7, {0.0, -0.05, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1, 1.0,
   0.0, "thumb_tip"},
  {"middle_joint", 9, {0.05, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1, 1.0, 0.0,
   "middle_tip"},
  {"index_joint", 11, {0.05, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1, 1.0, 0.0,
   "index_tip"},
};
inline constexpr const char* kDex3LeftLinks[] = {
  "base_link", "base_link_thumb", "base_link_index", "base_link_middle", "left_hand_palm_link",
   "left_hand_thumb_0_link", "left_hand_thumb_1_link", "left_hand_thumb_2_link",
   "left_hand_middle_0_link", "left_hand_middle_1_link", "left_hand_index_0_link",
   "left_hand_index_1_link", "thumb_tip", "middle_tip", "index_tip",
};
inline constexpr HandModelDef kDex3LeftModel = {
  "dex3_left", kDex3LeftJoints, 15, kDex3LeftLinks, 15};

// ---- dex3_right ----
inline constexpr HandJointDef kDex3RightJoints[] = {
  // 字段顺序：name, parent, origin_xyz, origin_rpy, axis, lower, upper,
  //           mimic_of, mimic_multiplier, mimic_offset, child_link
  {"base_link_root", -1, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1, 1.0, 0.0,
   "base_link"},
  {"base_thumb", 0, {-0.015, 0.015, -0.02}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1, 1.0,
   0.0, "base_link_thumb"},
  {"base_index", 0, {-0.015, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1, 1.0, 0.0,
   "base_link_index"},
  {"base_middle", 0, {-0.015, 0.0, 0.03}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1, 1.0, 0.0,
   "base_link_middle"},
  {"base", 0, {0.0, 0.0, 0.0}, {3.14, 0.0, -1.57}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1, 1.0, 0.0,
   "right_hand_palm_link"},
  {"right_hand_thumb_0_joint", 4, {0.0255, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, -1.04719755,
   1.04719755, -1, 1.0, 0.0, "right_hand_thumb_0_link"},
  {"right_hand_thumb_1_joint", 5, {-0.0025, 0.0193, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, -0.92,
   0.72431163, -1, 1.0, 0.0, "right_hand_thumb_1_link"},
  {"right_hand_thumb_2_joint", 6, {0.0, 0.0458, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, -1.74532925,
   0.0, -1, 1.0, 0.0, "right_hand_thumb_2_link"},
  {"right_hand_middle_0_joint", 4, {0.0777, -0.0016, -0.0285}, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0},
   0.0, 1.57079632, -1, 1.0, 0.0, "right_hand_middle_0_link"},
  {"right_hand_middle_1_joint", 8, {0.0458, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 0.0,
   1.74532925, -1, 1.0, 0.0, "right_hand_middle_1_link"},
  {"right_hand_index_0_joint", 4, {0.0777, -0.0016, 0.0285}, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 0.0,
   1.57079632, -1, 1.0, 0.0, "right_hand_index_0_link"},
  {"right_hand_index_1_joint", 10, {0.0458, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 0.0,
   1.74532925, -1, 1.0, 0.0, "right_hand_index_1_link"},
  {"thumb_tip_joint", 7, {0.0, 0.05, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1, 1.0, 0.0,
   "thumb_tip"},
  {"middle_joint", 9, {0.05, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1, 1.0, 0.0,
   "middle_tip"},
  {"index_joint", 11, {0.05, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1, 1.0, 0.0,
   "index_tip"},
};
inline constexpr const char* kDex3RightLinks[] = {
  "base_link", "base_link_thumb", "base_link_index", "base_link_middle", "right_hand_palm_link",
   "right_hand_thumb_0_link", "right_hand_thumb_1_link", "right_hand_thumb_2_link",
   "right_hand_middle_0_link", "right_hand_middle_1_link", "right_hand_index_0_link",
   "right_hand_index_1_link", "thumb_tip", "middle_tip", "index_tip",
};
inline constexpr HandModelDef kDex3RightModel = {
  "dex3_right", kDex3RightJoints, 15, kDex3RightLinks, 15};

// ---- brainco_left ----
inline constexpr HandJointDef kBraincoLeftJoints[] = {
  // 字段顺序：name, parent, origin_xyz, origin_rpy, axis, lower, upper,
  //           mimic_of, mimic_multiplier, mimic_offset, child_link
  {"base_link_root", -1, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1, 1.0, 0.0,
   "base_link"},
  {"base", 0, {0.0, 0.0, 0.0}, {1.57, 3.14, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1, 1.0, 0.0,
   "left_base_link"},
  {"left_thumb_metacarpal_joint", 1, {0.0045, -0.019, 0.027825}, {0.0, 0.0, 0.16787},
   {0.0, 0.0, 1.0}, 0.0, 1.5184, -1, 1.0, 0.0, "left_thumb_metacarpal_Link"},
  {"left_thumb_proximal_joint", 2, {0.0, -0.014227, 0.0}, {0.17488, -0.23736, 2.9737},
   {1.0, 0.0, 0.0}, 0.0, 1.0472, -1, 1.0, 0.0, "left_thumb_proximal_Link"},
  {"left_thumb_distal_joint", 3, {0.0, 0.052, 0.0}, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 0.0, 1.0472,
   3, 1.0, 0.0, "left_thumb_distal_Link"},
  {"left_thumb_tip_joint", 4, {0.0, 0.0265, 0.0}, {0.0667504507189052, 0.0, 3.14159265358979},
   {0.0, 0.0, 0.0}, 0.0, 0.0, -1, 1.0, 0.0, "left_thumb_tip"},
  {"left_index_proximal_joint", 1, {-0.0021349, -0.029578, 0.080876}, {0.11819, 0.14743, 0.17422},
   {0.0, 1.0, 0.0}, 0.0, 1.4661, -1, 1.0, 0.0, "left_index_proximal_Link"},
  {"left_index_distal_joint", 6, {0.0, 0.0, 0.032}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, 0.0, 1.693, 6,
   1.155, 0.0, "left_index_distal_Link"},
  {"left_index_tip_joint", 7, {0.0125, 0.0, 0.031}, {0.0, 0.48723, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0,
   -1, 1.0, 0.0, "left_index_tip"},
  {"left_middle_proximal_joint", 1, {-0.0045935, -0.010061, 0.084993}, {0.039468, 0.1483, 0.057975},
   {0.0, 1.0, 0.0}, 0.0, 1.4661, -1, 1.0, 0.0, "left_middle_proximal_Link"},
  {"left_middle_distal_joint", 9, {0.0, 0.0, 0.037}, {0.0, 0.12654, 0.0}, {0.0, 1.0, 0.0}, 0.0,
   1.693, 9, 1.155, 0.0, "left_middle_distal_Link"},
  {"left_middle_tip_joint", 10, {0.01, 0.0, 0.038}, {0.0, 0.34907, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0,
   -1, 1.0, 0.0, "left_middle_tip"},
  {"left_ring_proximal_joint", 1, {-0.00468767815858587, 0.0100262714211602, 0.0839819548795939},
   {-0.0394618478609065, 0.147209177132223, -0.0579317909005277}, {0.0, 1.0, 0.0}, 0.0, 1.4661, -1,
   1.0, 0.0, "left_ring_proximal_Link"},
  {"left_ring_distal_joint", 12, {0.0, 0.0, 0.035}, {0.0, 0.12654, 0.0}, {0.0, 1.0, 0.0}, 0.0,
   1.693, 12, 1.155, 0.0, "left_ring_distal_Link"},
  {"left_ring_tip_joint", 13, {0.01, 0.0, 0.037}, {0.0, 0.34907, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0,
   -1, 1.0, 0.0, "left_ring_tip"},
  {"left_pinky_proximal_joint", 1, {-0.0023733, 0.029356, 0.078694}, {-0.11815, 0.14491, -0.17392},
   {0.0, 1.0, 0.0}, 0.0, 1.4661, -1, 1.0, 0.0, "left_pinky_proximal_Link"},
  {"left_pinky_distal_joint", 15, {0.0, 0.0, 0.029}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, 0.0, 1.693,
   15, 1.155, 0.0, "left_pinky_distal_Link"},
  {"left_pinky_tip_joint", 16, {0.0125, 0.0, 0.03}, {0.0, 0.4756, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0,
   -1, 1.0, 0.0, "left_pinky_tip"},
};
inline constexpr const char* kBraincoLeftLinks[] = {
  "base_link", "left_base_link", "left_thumb_metacarpal_Link", "left_thumb_proximal_Link",
   "left_thumb_distal_Link", "left_thumb_tip", "left_index_proximal_Link", "left_index_distal_Link",
   "left_index_tip", "left_middle_proximal_Link", "left_middle_distal_Link", "left_middle_tip",
   "left_ring_proximal_Link", "left_ring_distal_Link", "left_ring_tip", "left_pinky_proximal_Link",
   "left_pinky_distal_Link", "left_pinky_tip",
};
inline constexpr HandModelDef kBraincoLeftModel = {
  "brainco_left", kBraincoLeftJoints, 18, kBraincoLeftLinks, 18};

// ---- brainco_right ----
inline constexpr HandJointDef kBraincoRightJoints[] = {
  // 字段顺序：name, parent, origin_xyz, origin_rpy, axis, lower, upper,
  //           mimic_of, mimic_multiplier, mimic_offset, child_link
  {"base_link_root", -1, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1, 1.0, 0.0,
   "base_link"},
  {"base", 0, {0.0, 0.0, 0.0}, {1.57, 3.14, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1, 1.0, 0.0,
   "right_base_link"},
  {"right_thumb_metacarpal_joint", 1, {0.005619, 0.019867, 0.027825}, {3.1416, 0.0, 2.9637},
   {0.0, 0.0, 1.0}, 0.0, 1.5184, -1, 1.0, 0.0, "right_thumb_metacarpal_link"},
  {"right_thumb_proximal_joint", 2, {0.0, 0.014227, 0.0}, {-2.9667, -0.23736, 2.9737},
   {1.0, 0.0, 0.0}, 0.0, 1.0472, -1, 1.0, 0.0, "right_thumb_proximal_link"},
  {"right_thumb_distal_joint", 3, {0.0, 0.052, 0.0}, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 0.0, 1.0472,
   3, 1.0, 0.0, "right_thumb_distal_link"},
  {"right_thumb_tip", 4, {0.0, 0.0265, 0.0}, {-0.06675, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1,
   1.0, 0.0, "right_thumb_tip"},
  {"right_index_proximal_joint", 1, {-0.0021181, 0.029568, 0.080876}, {-0.11819, 0.14743, -0.17422},
   {0.0, 1.0, 0.0}, 0.0, 1.4661, -1, 1.0, 0.0, "right_index_proximal_link"},
  {"right_index_distal_joint", 6, {0.0, 0.0, 0.032}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, 0.0, 1.693,
   6, 1.155, 0.0, "right_index_distal_link"},
  {"right_index_tip_joint", 7, {0.0125, 0.0, 0.031}, {0.0, 0.4756, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0,
   -1, 1.0, 0.0, "right_index_tip"},
  {"right_middle_proximal_joint", 1, {-0.0045767, 0.010051, 0.084993},
   {-0.039468, 0.1483, -0.057975}, {0.0, 1.0, 0.0}, 0.0, 1.4661, -1, 1.0, 0.0,
   "right_middle_proximal_link"},
  {"right_middle_distal_joint", 9, {0.0, 0.0, 0.037}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, 0.0, 1.693,
   9, 1.155, 0.0, "right_middle_distal_link"},
  {"right_middle_tip_joint", 10, {0.0145, 0.0, 0.0365}, {0.0, 0.4756, 0.0}, {0.0, 0.0, 0.0}, 0.0,
   0.0, -1, 1.0, 0.0, "right_middle_tip"},
  {"right_ring_proximal_joint", 1, {-0.0046709, -0.010037, 0.083982}, {0.039462, 0.14721, 0.057932},
   {0.0, 1.0, 0.0}, 0.0, 1.4661, -1, 1.0, 0.0, "right_ring_proximal_link"},
  {"right_ring_distal_joint", 12, {0.0, 0.0, 0.035}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, 0.0, 1.693,
   12, 1.155, 0.0, "right_ring_distal_link"},
  {"right_ring_tip_joint", 13, {0.0145, 0.0, 0.036}, {0.0, 0.4756, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0,
   -1, 1.0, 0.0, "right_ring_tip"},
  {"right_pinky_proximal_joint", 1, {-0.0023566, -0.029366, 0.078694}, {0.11815, 0.14491, 0.17392},
   {0.0, 1.0, 0.0}, 0.0, 1.4661, -1, 1.0, 0.0, "right_pinky_proximal_link"},
  {"right_pinky_distal_joint", 15, {0.0, 0.0, 0.029}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, 0.0, 1.693,
   15, 1.155, 0.0, "right_pinky_distal_link"},
  {"right_pinky_tip_joint", 16, {0.0125, 0.0, 0.03}, {0.0, 0.4756, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0,
   -1, 1.0, 0.0, "right_pinky_tip"},
};
inline constexpr const char* kBraincoRightLinks[] = {
  "base_link", "right_base_link", "right_thumb_metacarpal_link", "right_thumb_proximal_link",
   "right_thumb_distal_link", "right_thumb_tip", "right_index_proximal_link",
   "right_index_distal_link", "right_index_tip", "right_middle_proximal_link",
   "right_middle_distal_link", "right_middle_tip", "right_ring_proximal_link",
   "right_ring_distal_link", "right_ring_tip", "right_pinky_proximal_link",
   "right_pinky_distal_link", "right_pinky_tip",
};
inline constexpr HandModelDef kBraincoRightModel = {
  "brainco_right", kBraincoRightJoints, 18, kBraincoRightLinks, 18};

// ---- inspire_left ----
inline constexpr HandJointDef kInspireLeftJoints[] = {
  // 字段顺序：name, parent, origin_xyz, origin_rpy, axis, lower, upper,
  //           mimic_of, mimic_multiplier, mimic_offset, child_link
  {"L_hand_base_link_root", -1, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1,
   1.0, 0.0, "L_hand_base_link"},
  {"L_thumb_proximal_yaw_joint", 0, {-0.01696, -0.0691, 0.02045}, {1.5708, -1.5708, 0.0},
   {0.0, 0.0, 1.0}, -0.1, 1.3, -1, 1.0, 0.0, "L_thumb_proximal_base"},
  {"L_thumb_proximal_pitch_joint", 1, {0.0099867, 0.0098242, -0.0089}, {-1.5708, 0.0, 0.16939},
   {0.0, 0.0, -1.0}, 0.0, 0.5, -1, 1.0, 0.0, "L_thumb_proximal"},
  {"L_thumb_intermediate_joint", 2, {0.04407, -0.034553, -0.0008}, {0.0, 0.0, 0.0},
   {0.0, 0.0, -1.0}, 0.0, 0.8, 2, 1.6, 0.0, "L_thumb_intermediate"},
  {"L_thumb_distal_joint", 3, {0.020248, -0.010156, -0.0012}, {0.0, 0.0, 0.0}, {0.0, 0.0, -1.0},
   0.0, 1.2, 2, 2.4, 0.0, "L_thumb_distal"},
  {"L_thumb_tip_joint", 4, {0.015, -0.013, -0.004}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1,
   1.0, 0.0, "L_thumb_tip"},
  {"L_index_proximal_joint", 0, {0.00028533, -0.13653, 0.032268}, {-0.034907, 0.0, 0.0},
   {0.0, 0.0, -1.0}, 0.0, 1.7, -1, 1.0, 0.0, "L_index_proximal"},
  {"L_index_intermediate_joint", 6, {-0.0024229, -0.032041, -0.001}, {0.0, 0.0, 0.0},
   {0.0, 0.0, -1.0}, 0.0, 1.7, 6, 1.0, 0.0, "L_index_intermediate"},
  {"L_index_tip_joint", 7, {-0.005, -0.04, -0.004}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1,
   1.0, 0.0, "L_index_tip"},
  {"L_middle_proximal_joint", 0, {0.00028533, -0.1371, 0.01295}, {0.0, 0.0, 0.0}, {0.0, 0.0, -1.0},
   0.0, 1.7, -1, 1.0, 0.0, "L_middle_proximal"},
  {"L_middle_intermediate_joint", 9, {-0.0024229, -0.032041, -0.001}, {0.0, 0.0, 0.0},
   {0.0, 0.0, -1.0}, 0.0, 1.7, 9, 1.0, 0.0, "L_middle_intermediate"},
  {"L_middle_tip_joint", 10, {-0.005, -0.045, -0.004}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0,
   -1, 1.0, 0.0, "L_middle_tip"},
  {"L_ring_proximal_joint", 0, {0.00028533, -0.13691, -0.0062872}, {0.05236, 0.0, 0.0},
   {0.0, 0.0, -1.0}, 0.0, 1.7, -1, 1.0, 0.0, "L_ring_proximal"},
  {"L_ring_intermediate_joint", 12, {-0.0024229, -0.032041, -0.001}, {0.0, 0.0, 0.0},
   {0.0, 0.0, -1.0}, 0.0, 1.7, 12, 1.0, 0.0, "L_ring_intermediate"},
  {"L_ring_tip_joint", 13, {-0.002, -0.04, -0.004}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1,
   1.0, 0.0, "L_ring_tip"},
  {"L_pinky_proximal_joint", 0, {0.00028533, -0.13571, -0.025488}, {0.10472, 0.0, 0.0},
   {0.0, 0.0, -1.0}, 0.0, 1.7, -1, 1.0, 0.0, "L_pinky_proximal"},
  {"L_pinky_intermediate_joint", 15, {-0.0024229, -0.032041, -0.001}, {0.0, 0.0, 0.0},
   {0.0, 0.0, -1.0}, 0.0, 1.7, 15, 1.0, 0.0, "L_pinky_intermediate"},
  {"L_pinky_tip_joint", 16, {-0.002, -0.032, -0.004}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0,
   -1, 1.0, 0.0, "L_pinky_tip"},
};
inline constexpr const char* kInspireLeftLinks[] = {
  "L_hand_base_link", "L_thumb_proximal_base", "L_thumb_proximal", "L_thumb_intermediate",
   "L_thumb_distal", "L_thumb_tip", "L_index_proximal", "L_index_intermediate", "L_index_tip",
   "L_middle_proximal", "L_middle_intermediate", "L_middle_tip", "L_ring_proximal",
   "L_ring_intermediate", "L_ring_tip", "L_pinky_proximal", "L_pinky_intermediate", "L_pinky_tip",
};
inline constexpr HandModelDef kInspireLeftModel = {
  "inspire_left", kInspireLeftJoints, 18, kInspireLeftLinks, 18};

// ---- inspire_right ----
inline constexpr HandJointDef kInspireRightJoints[] = {
  // 字段顺序：name, parent, origin_xyz, origin_rpy, axis, lower, upper,
  //           mimic_of, mimic_multiplier, mimic_offset, child_link
  {"R_hand_base_link_root", -1, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1,
   1.0, 0.0, "R_hand_base_link"},
  {"R_thumb_proximal_yaw_joint", 0, {-0.01696, -0.0691, -0.02045}, {1.5708, -1.5708, 0.0},
   {0.0, 0.0, -1.0}, -0.1, 1.3, -1, 1.0, 0.0, "R_thumb_proximal_base"},
  {"R_thumb_proximal_pitch_joint", 1, {-0.0088099, 0.010892, -0.00925}, {1.5708, 0.0, 2.8587},
   {0.0, 0.0, 1.0}, 0.0, 0.5, -1, 1.0, 0.0, "R_thumb_proximal"},
  {"R_thumb_intermediate_joint", 2, {0.04407, 0.034553, -0.0008}, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0},
   0.0, 0.8, 2, 1.6, 0.0, "R_thumb_intermediate"},
  {"R_thumb_distal_joint", 3, {0.020248, 0.010156, -0.0012}, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 0.0,
   1.2, 2, 2.4, 0.0, "R_thumb_distal"},
  {"R_thumb_tip_joint", 4, {0.015, 0.013, -0.004}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1,
   1.0, 0.0, "R_thumb_tip"},
  {"R_index_proximal_joint", 0, {0.00028533, -0.13653, -0.032268}, {-3.1067, 0.0, 0.0},
   {0.0, 0.0, 1.0}, 0.0, 1.7, -1, 1.0, 0.0, "R_index_proximal"},
  {"R_index_intermediate_joint", 6, {-0.0026138, 0.032026, -0.001}, {0.0, 0.0, 0.0},
   {0.0, 0.0, 1.0}, 0.0, 1.7, 6, 1.0, 0.0, "R_index_intermediate"},
  {"R_index_tip_joint", 7, {-0.005, 0.04, -0.004}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1,
   1.0, 0.0, "R_index_tip"},
  {"R_middle_proximal_joint", 0, {0.00028533, -0.1371, -0.01295}, {-3.1416, 0.0, 0.0},
   {0.0, 0.0, 1.0}, 0.0, 1.7, -1, 1.0, 0.0, "R_middle_proximal"},
  {"R_middle_intermediate_joint", 9, {-0.0024229, 0.032041, -0.001}, {0.0, 0.0, 0.0},
   {0.0, 0.0, 1.0}, 0.0, 1.7, 9, 1.0, 0.0, "R_middle_intermediate"},
  {"R_middle_tip_joint", 10, {-0.005, 0.045, -0.004}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0,
   -1, 1.0, 0.0, "R_middle_tip"},
  {"R_ring_proximal_joint", 0, {0.00028533, -0.13691, 0.0062872}, {3.0892, 0.0, 0.0},
   {0.0, 0.0, 1.0}, 0.0, 1.7, -1, 1.0, 0.0, "R_ring_proximal"},
  {"R_ring_intermediate_joint", 12, {-0.0024229, 0.032041, -0.001}, {0.0, 0.0, 0.0},
   {0.0, 0.0, 1.0}, 0.0, 1.7, 12, 1.0, 0.0, "R_ring_intermediate"},
  {"R_ring_tip_joint", 13, {-0.002, 0.04, -0.004}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1,
   1.0, 0.0, "R_ring_tip"},
  {"R_pinky_proximal_joint", 0, {0.00028533, -0.13571, 0.025488}, {3.0369, 0.0, 0.0},
   {0.0, 0.0, 1.0}, 0.0, 1.7, -1, 1.0, 0.0, "R_pinky_proximal"},
  {"R_pinky_intermediate_joint", 15, {-0.0024229, 0.032041, -0.001}, {0.0, 0.0, 0.0},
   {0.0, 0.0, 1.0}, 0.0, 1.7, 15, 1.0, 0.0, "R_pinky_intermediate"},
  {"R_pinky_tip_joint", 16, {-0.002, 0.032, -0.004}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.0, -1,
   1.0, 0.0, "R_pinky_tip"},
};
inline constexpr const char* kInspireRightLinks[] = {
  "R_hand_base_link", "R_thumb_proximal_base", "R_thumb_proximal", "R_thumb_intermediate",
   "R_thumb_distal", "R_thumb_tip", "R_index_proximal", "R_index_intermediate", "R_index_tip",
   "R_middle_proximal", "R_middle_intermediate", "R_middle_tip", "R_ring_proximal",
   "R_ring_intermediate", "R_ring_tip", "R_pinky_proximal", "R_pinky_intermediate", "R_pinky_tip",
};
inline constexpr HandModelDef kInspireRightModel = {
  "inspire_right", kInspireRightJoints, 18, kInspireRightLinks, 18};

}  // namespace wbc::hand
