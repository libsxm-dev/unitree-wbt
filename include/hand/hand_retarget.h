#pragma once
// 五指动捕 → 灵巧手关节指令的重映射。
//
// 算法与 xr_teleoperate（dex-retargeting）一致：
//   1. 用 PICO 手部关节位置构造腕部坐标系，把指尖向量变换到机器人手 URDF 的基坐标系；
//   2. 以"人手指尖向量"为参考，优化机器人手的主动关节角，使机器人指尖向量与之匹配
//      （Dex3、Inspire 用 DexPilot 型目标，BrainCo 用 vector 型目标）；
//   3. 一阶低通滤波后映射到硬件关节顺序并归一化。
//
// 输出的 HandCommand 含义：
//   - Dex3   ：7 个关节角（rad），左右手按各自硬件顺序；
//   - BrainCo：6 维，0 = 张开，1 = 闭合；
//   - Inspire：6 维，1 = 张开，0 = 闭合。

#include <array>

#include "common/math.h"
#include "hand/hand_model.h"
#include "vr/vr_state.h"

namespace wbc::hand {

struct HandCommand {
  std::array<double, 7> q{};
  int size = 0;
};

class HandRetargeter {
 public:
  HandRetargeter(HandKind kind, HandSide side);

  // 重新开始：关节角回到限位中点，滤波器清零。
  void reset();

  // 输入 PICO 26 个手部关节的位置（PICO 原生右手系），输出灵巧手指令。
  // 输入无效（存在非有限值或手指关键点退化）时返回 false，command 保持上一帧结果。
  bool retarget(const std::array<Vec3, vr::kHandJointCount>& joints, HandCommand& command);

  // 该类型手的指令维度。
  static int commandSize(HandKind kind);

 private:
  HandKind kind_;
  HandSide side_;
  HandKinematics kinematics_;
  std::vector<double> last_q_;      // 上一帧优化结果（未滤波），用于热启动与正则
  std::vector<double> filtered_q_;  // 低通滤波后的全关节角
  bool has_filter_state_ = false;
  std::vector<bool> projected_;     // DexPilot 投影滞回状态
};

}  // namespace wbc::hand
