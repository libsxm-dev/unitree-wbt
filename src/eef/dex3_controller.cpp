// 职责：dex3 灵巧手控制器。
//
// 每侧一个话题 rt/dex3/{left,right}/cmd（unitree_hg HandCmd_），7 个电机指令：
//   - 手柄 trigger：按比例闭合，q[0] 恒为 0，其余关节按左右手符号正反两个方向弯曲；
//   - 手势重映射：直接下发 7 个关节角（rad）；
//   - 运控预设：801 / 802 收拢（ratio=1），505 张开（ratio=0）。

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>

#include <unitree/idl/hg/HandCmd_.hpp>

#include "eef/hand_controller.h"
#include "hand_controller_internal.h"

namespace wbc::eef {
namespace {

using HgHandCmd = unitree_hg::msg::dds_::HandCmd_;
using HgMotorCmd = unitree_hg::msg::dds_::MotorCmd_;

constexpr size_t kMotorNum = 7;
constexpr float kKp = 1.0f;
constexpr float kKd = 0.2f;
constexpr float kMaxAngle = 1.5f;  // ratio=1 时各关节的目标角（rad）
constexpr double kTriggerDeadzone = 0.05;
constexpr float kLeftSign = 1.0f;
constexpr float kRightSign = -1.0f;

// trigger → 闭合比例：绝对值小于 0.05 视为 0，超出 [0, 1] 的值截断到该区间。
double closingRatio(double trigger) {
  if (std::fabs(trigger) < kTriggerDeadzone) {
    return 0.0;
  }
  return std::clamp(trigger, 0.0, 1.0);
}

// 第 i 个关节在给定闭合比例下的目标角：0 号关节不动，前 2 个与后 4 个方向相反。
float jointTarget(size_t i, double ratio, float sign) {
  if (i == 0) {
    return 0.0f;
  }
  return sign * (i < 3 ? 1.0f : -1.0f) * kMaxAngle * static_cast<float>(ratio);
}

class Dex3Controller final : public detail::ControllerBase {
 public:
  Dex3Controller() : ControllerBase(EefType::Dex3, static_cast<int>(kMotorNum)) {
    left_.open("rt/dex3/left/cmd");
    right_.open("rt/dex3/right/cmd");
    initMotors(left_msg_);
    initMotors(right_msg_);
  }

 private:
  void onTriggers(double left, double right) final {
    send(left_, left_msg_, closingRatio(left), kLeftSign);
    send(right_, right_msg_, closingRatio(right), kRightSign);
  }

  void onPreset(bool walking) final {
    const double ratio = walking ? 1.0 : 0.0;
    send(left_, left_msg_, ratio, kLeftSign);
    send(right_, right_msg_, ratio, kRightSign);
  }

  void onReplayTargets(const std::vector<double>& targets) final {
    if (targets.size() != 2 * kMotorNum) {
      if (replay_size_warn_.allow(detail::kLogInterval)) {
        WBC_LOG_WARN(kLogTag, "末端 dex3：回放目标维度 {}（期望 {}），已忽略（已省略 {} 条）",
                     targets.size(), 2 * kMotorNum, replay_size_warn_.suppressed());
      }
      return;
    }
    // 录制值为关节角（rad，左右各 7 维），按物理安全范围限幅后下发。
    constexpr double kMaxReplayAngle = 2.0;
    for (size_t i = 0; i < kMotorNum; ++i) {
      left_msg_.motor_cmd()[i].q(
          static_cast<float>(std::clamp(targets[i], -kMaxReplayAngle, kMaxReplayAngle)));
      right_msg_.motor_cmd()[i].q(
          static_cast<float>(std::clamp(targets[kMotorNum + i], -kMaxReplayAngle, kMaxReplayAngle)));
    }
    write(left_, left_msg_);
    write(right_, right_msg_);
  }

  void onRetargeted(hand::HandSide side, const double* q, int count) final {
    HgHandCmd& msg = side == hand::HandSide::Left ? left_msg_ : right_msg_;
    for (int i = 0; i < count; ++i) {
      msg.motor_cmd()[static_cast<size_t>(i)].q(static_cast<float>(q[i]));
    }
    write(side == hand::HandSide::Left ? left_ : right_, msg);
  }

  // mode = 0x10 | 关节号（使能、关闭超时），kp / kd 固定，dq / tau 为 0。
  static void initMotors(HgHandCmd& msg) {
    msg.motor_cmd().resize(kMotorNum);
    for (size_t i = 0; i < kMotorNum; ++i) {
      HgMotorCmd& motor = msg.motor_cmd()[i];
      motor.mode(static_cast<uint8_t>(0x10 | i));
      motor.dq(0.0f);
      motor.tau(0.0f);
      motor.kp(kKp);
      motor.kd(kKd);
    }
  }

  static void send(detail::CmdPublisher<HgHandCmd>& publisher, HgHandCmd& msg, double ratio,
                   float sign) {
    for (size_t i = 0; i < kMotorNum; ++i) {
      msg.motor_cmd()[i].q(jointTarget(i, ratio, sign));
    }
    write(publisher, msg);
  }

  static void write(detail::CmdPublisher<HgHandCmd>& publisher, const HgHandCmd& msg) {
    publisher.write(msg);
  }

  detail::CmdPublisher<HgHandCmd> left_;
  detail::CmdPublisher<HgHandCmd> right_;
  HgHandCmd left_msg_;
  HgHandCmd right_msg_;
  detail::RateLimiter replay_size_warn_;
};

}  // namespace

namespace detail {

std::unique_ptr<HandController> makeDex3Controller() {
  return std::make_unique<Dex3Controller>();
}

}  // namespace detail
}  // namespace wbc::eef
