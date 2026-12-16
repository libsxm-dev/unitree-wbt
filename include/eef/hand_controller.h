#pragma once
// 末端执行器控制。
//
// 每种末端实现统一的接口：
//   - applyTriggers()：手柄 trigger 开合（全部末端支持）；
//   - applyRetargeted()：手势重映射后的关节指令（仅 Dex3 / BrainCo / Inspire 支持）；
//   - applyFsmPreset()：运控切换时的预设姿态。
// 指令通过各自的 DDS 话题持续下发（部分末端需要心跳才能保持控制权）。

#include <memory>

#include "common/config.h"
#include "hand/hand_retarget.h"

namespace wbc::eef {

class HandController {
 public:
  virtual ~HandController() = default;

  // 是否支持手势重映射指令。
  virtual bool supportsRetargeting() const = 0;

  // 手柄 trigger 开合：left / right 取值 [0, 1]。
  virtual void applyTriggers(double left, double right) = 0;

  // 下发手势重映射得到的关节指令。
  virtual void applyRetargeted(hand::HandSide side, const hand::HandCommand& command) = 0;

  // 运控切换时的预设姿态：801 / 802 为行走预设，505 为遥操预设。
  // 具体数值由各末端自己定义（dex3 行走收拢；dex1 / dex1_internal 两种预设都是张开；
  // brainco 行走下发全 0；inspire 行走下发 {900,900,900,900,800,1000}），
  // 并不存在"行走一定收拢、遥操一定张开"的统一约定。
  virtual void applyFsmPreset(int fsm_id) = 0;
};

// 创建末端控制器。eef 为 None 时返回空实现（所有接口均为空操作）。
std::unique_ptr<HandController> createHandController(EefType eef);

// 末端类型对应的手势重映射类型；不支持手势的末端返回 false。
bool handKindFor(EefType eef, hand::HandKind& kind);

}  // namespace wbc::eef
