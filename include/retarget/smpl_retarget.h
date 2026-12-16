#pragma once
// Pico 全身动捕 → 标准 SMPL 姿态（24 个关节的轴角，Y-up）。
//
// 输出 72 维 frame 的排列：关节 i 的轴角位于 frame[3*i : 3*i+3]。
//   - 0 号 pelvis：全局旋转。
//   - 其余 23 个关节：相对父关节的局部旋转。
// 关节顺序与 vr::BodyJoint 一致。

#include <array>

#include "common/math.h"
#include "vr/vr_state.h"

namespace wbc::retarget {

// SMPL 24 关节的父节点索引（-1 表示根）。
extern const std::array<int, 24> kSmplParents;

// 由全身动捕数据计算 SMPL 轴角。输入必须包含完整的 24 个关节。
std::array<Vec3, 24> computeSmplAxisAngles(const vr::BodyState& body);

}  // namespace wbc::retarget
