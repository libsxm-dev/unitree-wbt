// Pico 全身动捕 → 标准 SMPL 姿态（24 个关节的轴角，Y-up）。
//
// 对应旧版 computeFromBodyPoses 的前段（reference/wbc_nx/src/main.cpp:838-861）：
//   global[i] = normalize(q_body[i] ⊗ q_y180)，q_y180 为绕 Y 轴 180°
//   local[i]  = inverse(global[parent]) ⊗ global[i]（根为 global 本身）
//   输出各关节的旋转向量（w >= 0 的最短弧）
// 不做 Y-up → Z-up 转换：0 号 pelvis 直接输出全局旋转。
#include "retarget/smpl_retarget.h"

#include <cstddef>

#include "common/logging.h"

namespace wbc::retarget {

namespace {

constexpr const char* kTag = "retarget";

// 绕 Y 轴 180°：(w, x, y, z) = (0, 0, 1, 0)。
constexpr Quat kYaw180{0.0, 0.0, 1.0, 0.0};

}  // namespace

// 父节点表按协议文档：第 23 项 right_hand 的父节点是 21（right_wrist）。
// 旧代码写成 22（left_hand）是笔误。
const std::array<int, 24> kSmplParents = {
    -1, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 9, 9, 12, 13, 14, 16, 17, 18, 19, 20, 21,
};

std::array<Vec3, 24> computeSmplAxisAngles(const vr::BodyState& body) {
  if (!body.present) {
    WBC_LOG_DEBUG(kTag, "全身动捕数据缺失，SMPL 姿态按单位姿态输出");
  }

  std::array<Quat, 24> global{};
  for (std::size_t i = 0; i < global.size(); ++i) {
    global[i] = normalized(body.orientations[i] * kYaw180);
  }

  std::array<Vec3, 24> axis_angles{};
  for (std::size_t i = 0; i < global.size(); ++i) {
    const int parent = kSmplParents[i];
    const Quat local = parent < 0 ? global[i] : inverse(global[parent]) * global[i];
    axis_angles[i] = rotVecFromQuat(local);
  }
  return axis_angles;
}

}  // namespace wbc::retarget
