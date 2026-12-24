// 职责：因时（Inspire）灵巧手控制器，inspire_ftp 与 inspire_dfx 共用。
//
// 话题 rt/inspire_hand/ctrl/{l,r}，消息为自定义 IDL inspire::inspire_hand_ctrl：
//   - angle_set[6]：1000 张开、0 闭合；mode = 0b0001（角度模式）；
//     pos_set / force_set / speed_set 留空，表示不覆盖；
//   - 触发开合：张开 {1000,1000,1000,1000,1000,50}、闭合 {0,0,0,0,0,50}；
//   - 运控预设：行走 {900,900,900,900,800,1000}、遥操 {1000,1000,1000,1000,1000,50}；
//   - 手势重映射：6 维（1 张开、0 闭合），angle_set[i] = round(q × 1000)，限制在 [0, 1000]。

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>

#include "inspire_hand_ctrl.hpp"

#include "eef/hand_controller.h"
#include "hand_controller_internal.h"

namespace wbc::eef {
namespace {

using InspireCmd = inspire::inspire_hand_ctrl;
using Angles = std::array<int16_t, 6>;

constexpr size_t kFingerNum = 6;
constexpr int8_t kAngleMode = 0x01;  // 0b0001：角度模式
constexpr Angles kOpenAngles = {1000, 1000, 1000, 1000, 1000, 50};
constexpr Angles kCloseAngles = {0, 0, 0, 0, 0, 50};
constexpr Angles kWalkAngles = {900, 900, 900, 900, 800, 1000};
constexpr Angles kTeleopAngles = {1000, 1000, 1000, 1000, 1000, 50};

// 手势重映射值（1 张开、0 闭合）→ angle_set（1000 张开、0 闭合）。
int16_t toAngleSet(double q) {
  const double scaled = std::clamp(q, 0.0, 1.0) * 1000.0;
  return static_cast<int16_t>(std::lround(scaled));
}

void setAngles(InspireCmd& msg, const Angles& angles) {
  msg.pos_set().clear();
  msg.force_set().clear();
  msg.speed_set().clear();
  msg.angle_set().assign(angles.begin(), angles.end());
  msg.mode(kAngleMode);
}

class InspireController final : public detail::TriggerController {
 public:
  InspireController() : TriggerController(EefType::InspireFtp, static_cast<int>(kFingerNum), true) {
    left_.open("rt/inspire_hand/ctrl/l");
    right_.open("rt/inspire_hand/ctrl/r");
  }

 protected:
  void publishTrigger(bool left_closed, bool right_closed) final {
    send(left_, left_closed ? kCloseAngles : kOpenAngles);
    send(right_, right_closed ? kCloseAngles : kOpenAngles);
  }

  void publishPreset(bool walking) final {
    const Angles& angles = walking ? kWalkAngles : kTeleopAngles;
    send(left_, angles);
    send(right_, angles);
  }

 private:
  void onReplayTargets(const std::vector<double>& targets) final {
    if (targets.size() != 2 * kFingerNum) {
      if (replay_size_warn_.allow(detail::kLogInterval)) {
        WBC_LOG_WARN(kLogTag, "末端 inspire：回放目标维度 {}（期望 {}），已忽略（已省略 {} 条）",
                     targets.size(), 2 * kFingerNum, replay_size_warn_.suppressed());
      }
      return;
    }
    send(left_, replayAngles(targets, 0));
    send(right_, replayAngles(targets, kFingerNum));
  }

  void onRetargeted(hand::HandSide side, const double* q, int count) final {
    Angles angles{};
    for (int i = 0; i < count; ++i) {
      angles[static_cast<size_t>(i)] = toAngleSet(q[i]);
    }
    send(side == hand::HandSide::Left ? left_ : right_, angles);
  }

  // 录制值为 angle / 1000（见 HandStateMonitor），限幅到 [0, 1] 后换算回 [0, 1000]。
  static Angles replayAngles(const std::vector<double>& targets, size_t offset) {
    Angles angles{};
    for (size_t i = 0; i < kFingerNum; ++i) {
      angles[i] = toAngleSet(targets[offset + i]);
    }
    return angles;
  }

  static void send(detail::CmdPublisher<InspireCmd>& publisher, const Angles& angles) {
    InspireCmd msg;
    setAngles(msg, angles);
    publisher.write(msg);
  }

  detail::CmdPublisher<InspireCmd> left_;
  detail::CmdPublisher<InspireCmd> right_;
  detail::RateLimiter replay_size_warn_;
};

}  // namespace

namespace detail {

std::unique_ptr<HandController> makeInspireController() {
  return std::make_unique<InspireController>();
}

}  // namespace detail
}  // namespace wbc::eef
