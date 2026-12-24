// 职责：末端控制器工厂、手势类型映射，以及各控制器共有的逻辑
// （trigger 迟滞、运控预设入口、手势重映射入口、限频日志）。

#include "eef/hand_controller.h"

#include <cmath>
#include <exception>
#include <memory>
#include <mutex>

#include "common/config.h"
#include "hand_controller_internal.h"

namespace wbc::eef {
namespace detail {

bool isWalkRunFsm(int fsm_id) { return fsm_id == kFsmWalkRun || fsm_id == kFsmWalkRun1; }

bool RateLimiter::allow(std::chrono::milliseconds interval) {
  const auto now = std::chrono::steady_clock::now();
  if (first_ || now - last_ >= interval) {
    first_ = false;
    last_ = now;
    return true;
  }
  ++suppressed_;
  return false;
}

double ControllerBase::sanitizeTrigger(double trigger) {
  if (std::isfinite(trigger)) {
    return trigger;
  }
  if (trigger_warn_.allow(kLogInterval)) {
    WBC_LOG_WARN(kLogTag, "末端 {}：trigger 值非法（{}），本次按 0 处理（已省略 {} 条同类日志）",
                 toString(eef_), trigger, trigger_warn_.suppressed());
  }
  return 0.0;
}

bool ControllerBase::nextClosed(bool current, double trigger) {
  if (trigger > kTriggerCloseThreshold) {
    return true;
  }
  if (trigger < kTriggerOpenThreshold) {
    return false;
  }
  return current;
}

void ControllerBase::applyTriggers(double left, double right) {
  std::lock_guard<std::mutex> lock(mutex_);
  const double left_value = sanitizeTrigger(left);
  const double right_value = sanitizeTrigger(right);
  closed_[kLeft] = nextClosed(closed_[kLeft], left_value);
  closed_[kRight] = nextClosed(closed_[kRight], right_value);
  onTriggers(left_value, right_value);
}

void ControllerBase::applyRetargeted(hand::HandSide side, const hand::HandCommand& command) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (retarget_size_ <= 0) {
    if (retarget_warn_.allow(kLogInterval)) {
      WBC_LOG_DEBUG(kLogTag, "末端 {} 不支持手势重映射指令，已忽略（已省略 {} 条同类日志）",
                    toString(eef_), retarget_warn_.suppressed());
    }
    return;
  }
  // 维度不符或含非有限值说明上游有问题，宁可不下发也不要让手乱动。
  bool valid = command.size == retarget_size_;
  for (int i = 0; valid && i < retarget_size_; ++i) {
    valid = std::isfinite(command.q[static_cast<size_t>(i)]);
  }
  if (!valid) {
    if (retarget_warn_.allow(kLogInterval)) {
      WBC_LOG_WARN(kLogTag, "末端 {}：手势重映射指令无效（size={}，期望 {}），已忽略（已省略 {} 条）",
                   toString(eef_), command.size, retarget_size_, retarget_warn_.suppressed());
    }
    return;
  }
  onRetargeted(side, command.q.data(), retarget_size_);
}

void ControllerBase::applyReplayTargets(const std::vector<double>& targets) {
  std::lock_guard<std::mutex> lock(mutex_);
  for (const double value : targets) {
    if (!std::isfinite(value)) {
      if (retarget_warn_.allow(kLogInterval)) {
        WBC_LOG_WARN(kLogTag, "末端 {}：回放目标含非有限数值，已忽略（已省略 {} 条）",
                     toString(eef_), retarget_warn_.suppressed());
      }
      return;
    }
  }
  onReplayTargets(targets);
}

void ControllerBase::applyFsmPreset(int fsm_id) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (isWalkRunFsm(fsm_id)) {
    onPreset(true);
  } else if (fsm_id == kFsmTeleop) {
    onPreset(false);
  } else {
    WBC_LOG_DEBUG(kLogTag, "末端 {}：运控编号 {} 没有预设姿态，不动作", toString(eef_), fsm_id);
  }
}

}  // namespace detail

namespace {

// None 末端：所有接口都是空操作。
class EmptyHandController final : public HandController {
 public:
  bool supportsRetargeting() const final { return false; }
  void applyTriggers(double /*left*/, double /*right*/) final {}
  void applyRetargeted(hand::HandSide /*side*/, const hand::HandCommand& /*command*/) final {}
  void applyFsmPreset(int /*fsm_id*/) final {}
};

std::unique_ptr<HandController> makeEmptyController() {
  return std::make_unique<EmptyHandController>();
}

}  // namespace

bool isGripperEef(EefType eef) {
  return eef == EefType::Dex1 || eef == EefType::Dex1Internal;
}

void GripperValueTracker::update(const vr::VrSnapshot& snapshot, ControlMode mode, bool streaming) {
  const auto set = [this, streaming](size_t side, bool valid, double value) {
    if (valid && std::isfinite(value)) {
      value_[side] = value;
      ever_valid_[side] = true;
    }
    ready_[side] = streaming && ever_valid_[side];
  };
  if (mode == ControlMode::Controller) {
    // XRoboToolkit 的 triggerValue：10 = 未按，0 = 按到底。本工程收到的是 trigger（0 = 未按，1 = 按到底）。
    set(0, snapshot.left.present, 10.0 * (1.0 - snapshot.left.trigger));
    set(1, snapshot.right.present, 10.0 * (1.0 - snapshot.right.trigger));
    return;
  }
  // 手势：拇指、食指指尖的距离（m → cm）。
  const auto distance = [](const vr::HandState& hand) {
    const Vec3 d = hand.positions[vr::kThumbTip] - hand.positions[vr::kIndexTip];
    return std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z) * 100.0;
  };
  set(0, snapshot.left_hand.present && snapshot.left_hand.active, distance(snapshot.left_hand));
  set(1, snapshot.right_hand.present && snapshot.right_hand.active, distance(snapshot.right_hand));
}

std::unique_ptr<HandController> createHandController(
    EefType eef, RobotType robot, std::function<void(double, double, bool, bool)> lowcmd_sink) {
  if (eef == EefType::None) {
    return makeEmptyController();
  }
  // SDK 在 ChannelFactory 初始化之前创建通道会直接崩溃，这里提前拦下。
  if (!wbc::robot::isDdsInitialized()) {
    WBC_LOG_ERROR(kLogTag, "DDS 未初始化，{} 末端控制器退化为空实现",
                      toString(eef));
    return makeEmptyController();
  }

  std::unique_ptr<HandController> controller;
  try {
    switch (eef) {
      case EefType::Dex1:
        controller = detail::makeDex1Controller(robot, std::move(lowcmd_sink));
        break;
      case EefType::Dex1Internal:
        controller = detail::makeDex1InternalController(robot, std::move(lowcmd_sink));
        break;
      case EefType::Dex3:
        controller = detail::makeDex3Controller();
        break;
      case EefType::Brainco:
        controller = detail::makeBraincoController();
        break;
      case EefType::InspireFtp:
      case EefType::InspireDfx:
        controller = detail::makeInspireController();
        break;
      case EefType::InspireH1:
        controller = detail::makeInspireH1Controller();
        break;
      case EefType::None:
        break;
    }
  } catch (const std::exception& e) {
    WBC_LOG_ERROR(kLogTag, "创建 {} 末端控制器失败: {}", toString(eef), e.what());
    return makeEmptyController();
  } catch (...) {
    WBC_LOG_ERROR(kLogTag, "创建 {} 末端控制器失败: 未知异常", toString(eef));
    return makeEmptyController();
  }

  if (!controller) {
    WBC_LOG_WARN(kLogTag, "未知的末端类型，退化为空实现");
    return makeEmptyController();
  }
  const char* channel = "";
  if (isGripperEef(eef)) {
    channel = robot == RobotType::Wbc ? "rt/hand_sdk"
                                       : (eef == EefType::Dex1 ? "rt/dex1/{left,right}/cmd" : "lowcmd");
  }
  WBC_LOG_INFO(kLogTag, "已创建末端控制器: {}（{}）", toString(eef), channel);
  return controller;
}

bool handKindFor(EefType eef, hand::HandKind& kind) {
  switch (eef) {
    case EefType::Dex3:
      kind = hand::HandKind::Dex3;
      return true;
    case EefType::Brainco:
      kind = hand::HandKind::Brainco;
      return true;
    case EefType::InspireFtp:
    case EefType::InspireDfx:
      kind = hand::HandKind::Inspire;
      return true;
    case EefType::None:
    case EefType::Dex1:
    case EefType::Dex1Internal:
    case EefType::InspireH1:
      break;
  }
  return false;
}

}  // namespace wbc::eef
