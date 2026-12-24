// Inspire H1 dexterous hand controller (rt/inspire_h1/{left,right}/cmd).
//
// Publishes unitree_go::MotorCmds_ (6 motors per side):
//   - q in [0, 1] (1 = open, 0 = closed), mode = 1, dq = 0.25 on cmds[4];
//   - trigger open/close: {1,1,1,1,1,0} / all zeros;
//   - FSM presets: walk {1,1,1,1,1,1}, teleop {1,1,1,1,1,0}.
// Hand gesture retargeting is not supported; controller trigger and replay are supported.

#include <algorithm>
#include <array>
#include <cstddef>
#include <memory>

#include <unitree/idl/go2/MotorCmd_.hpp>
#include <unitree/idl/go2/MotorCmds_.hpp>

#include "eef/hand_controller.h"
#include "hand_controller_internal.h"

namespace wbc::eef {
namespace {

using GoMotorCmds = unitree_go::msg::dds_::MotorCmds_;

constexpr size_t kFingerNum = 6;
constexpr float kCommandSpeed = 0.25f;
constexpr std::array<float, kFingerNum> kOpenPose{1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 0.0f};
constexpr std::array<float, kFingerNum> kClosePose{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
constexpr std::array<float, kFingerNum> kWalkPose{1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f};

class InspireH1Controller final : public detail::TriggerController {
 public:
  InspireH1Controller() : TriggerController(EefType::InspireH1, 0, false) {
    left_.open("rt/inspire_h1/left/cmd");
    right_.open("rt/inspire_h1/right/cmd");
    left_msg_.cmds().resize(kFingerNum);
    right_msg_.cmds().resize(kFingerNum);
    for (size_t i = 0; i < kFingerNum; ++i) {
      left_msg_.cmds()[i].mode(1);
      left_msg_.cmds()[i].dq(1.0f);
      left_msg_.cmds()[i].q(kWalkPose[i]);
      right_msg_.cmds()[i].mode(1);
      right_msg_.cmds()[i].dq(1.0f);
      right_msg_.cmds()[i].q(kWalkPose[i]);
    }
    // Do not publish in the constructor; wait for an explicit FSM preset, trigger, or replay frame.
  }

 protected:
  void publishTrigger(bool left_closed, bool right_closed) final {
    send(left_, left_msg_, left_closed ? kClosePose : kOpenPose);
    send(right_, right_msg_, right_closed ? kClosePose : kOpenPose);
  }

  void publishPreset(bool walking) final {
    send(left_, left_msg_, walking ? kWalkPose : kOpenPose);
    send(right_, right_msg_, walking ? kWalkPose : kOpenPose);
  }

  // Recorded targets carry 6 values per side in [0, 1]; validate size and clamp to [0, 1].
  void onReplayTargets(const std::vector<double>& targets) final {
    if (targets.size() != 2 * kFingerNum) {
      if (replay_size_warn_.allow(detail::kLogInterval)) {
        WBC_LOG_WARN(kLogTag, "末端 inspire_h1：回放目标维度 {}（期望 {}），已忽略（已省略 {} 条）",
                     targets.size(), 2 * kFingerNum, replay_size_warn_.suppressed());
      }
      return;
    }
    std::array<float, kFingerNum> left{};
    std::array<float, kFingerNum> right{};
    for (size_t i = 0; i < kFingerNum; ++i) {
      left[i] = static_cast<float>(std::clamp(targets[i], 0.0, 1.0));
      right[i] = static_cast<float>(std::clamp(targets[kFingerNum + i], 0.0, 1.0));
    }
    send(left_, left_msg_, left);
    send(right_, right_msg_, right);
  }

 private:
  static void send(detail::CmdPublisher<GoMotorCmds>& publisher, GoMotorCmds& msg,
                   const std::array<float, kFingerNum>& pose) {
    for (size_t i = 0; i < kFingerNum; ++i) {
      msg.cmds()[i].q(pose[i]);
      msg.cmds()[i].mode(1);
    }
    msg.cmds()[4].dq(kCommandSpeed);
    publisher.write(msg);
  }

  detail::CmdPublisher<GoMotorCmds> left_;
  detail::CmdPublisher<GoMotorCmds> right_;
  GoMotorCmds left_msg_;
  GoMotorCmds right_msg_;
  detail::RateLimiter replay_size_warn_;
};

}  // namespace

namespace detail {

std::unique_ptr<HandController> makeInspireH1Controller() {
  return std::make_unique<InspireH1Controller>();
}

}  // namespace detail
}  // namespace wbc::eef
