// 职责：dex1（外走线）与 dex1_internal（内走线）夹爪控制器。
//
//   - dex1：每侧一个话题 rt/dex1/{left,right}/cmd，各 1 个电机指令；
//   - dex1_internal：单话题 rt/hand_sdk，4 个电机指令，电机 0 为左手、电机 2 为右手，
//     cmds[0].mode 携带控制权重；该话题必须持续发布才能保持控制权，所以每次调用都发布。

#include <cstddef>
#include <cstdint>
#include <memory>

#include <unitree/idl/go2/MotorCmd_.hpp>
#include <unitree/idl/go2/MotorCmds_.hpp>

#include "eef/hand_controller.h"
#include "hand_controller_internal.h"

namespace wbc::eef {
namespace {

using GoMotorCmd = unitree_go::msg::dds_::MotorCmd_;
using GoMotorCmds = unitree_go::msg::dds_::MotorCmds_;

constexpr float kGripperKp = 3.0f;
constexpr float kGripperKd = 0.5f;
constexpr float kGripperOpenQ = 5.5f;   // 张开
constexpr float kGripperCloseQ = 0.05f;  // 闭合

// dex1_internal：电机数量、左右手电机下标与控制权重。
constexpr size_t kMotorNum = 4;
constexpr size_t kLeftMotor = 0;
constexpr size_t kRightMotor = 2;
constexpr float kControlWeight = 1.0f;

float gripperQ(bool closed) { return closed ? kGripperCloseQ : kGripperOpenQ; }

// 写入一个夹爪电机的位置指令：mode=1、kp=3、kd=0.5、dq=0、tau=0。
void setGripper(GoMotorCmd& cmd, float q) {
  cmd.mode(1);
  cmd.q(q);
  cmd.dq(0.0f);
  cmd.kp(kGripperKp);
  cmd.kd(kGripperKd);
  cmd.tau(0.0f);
}

// dex1（外走线）：两侧各自的话题与消息。
class Dex1Controller final : public detail::TriggerController {
 public:
  Dex1Controller() : TriggerController(EefType::Dex1, 0, false) {
    left_.open("rt/dex1/left/cmd");
    right_.open("rt/dex1/right/cmd");
    left_msg_.cmds().resize(1);
    right_msg_.cmds().resize(1);
  }

 protected:
  void publishTrigger(bool left_closed, bool right_closed) final {
    send(left_, left_msg_, gripperQ(left_closed));
    send(right_, right_msg_, gripperQ(right_closed));
  }

  void publishPreset(bool /*walking*/) final {
    // 行走与遥操都是张开。
    send(left_, left_msg_, kGripperOpenQ);
    send(right_, right_msg_, kGripperOpenQ);
  }

 private:
  static void send(detail::CmdPublisher<GoMotorCmds>& publisher, GoMotorCmds& msg, float q) {
    setGripper(msg.cmds()[0], q);
    publisher.write(msg);
  }

  detail::CmdPublisher<GoMotorCmds> left_;
  detail::CmdPublisher<GoMotorCmds> right_;
  GoMotorCmds left_msg_;
  GoMotorCmds right_msg_;
};

// dex1_internal（内走线）：单话题 rt/hand_sdk，两侧共用一条消息。
class Dex1InternalController final : public detail::TriggerController {
 public:
  Dex1InternalController() : TriggerController(EefType::Dex1Internal, 0, false) {
    publisher_.open("rt/hand_sdk");
    msg_.cmds().resize(kMotorNum);
  }

 protected:
  void publishTrigger(bool left_closed, bool right_closed) final {
    send(gripperQ(left_closed), gripperQ(right_closed));
  }

  void publishPreset(bool /*walking*/) final {
    // 行走与遥操都是张开。
    send(kGripperOpenQ, kGripperOpenQ);
  }

 private:
  // 每次调用都发布（心跳）：权重放在 cmds[0].mode，左右手分别放在电机 0 与电机 2。
  // 与老版本的差异（未在真机核对，保留现状）：老版本从不给电机 2 写 mode，
  // 该字段一直是 IDL 默认值 0；这里经由 setGripper 写成 1（与主循环 trigger 下发一致）。
  void send(float left_q, float right_q) {
    setGripper(msg_.cmds()[kLeftMotor], left_q);
    setGripper(msg_.cmds()[kRightMotor], right_q);
    // 权重放在 cmds[0].mode，必须在 setGripper 之后写（setGripper 会把 mode 置 1）。
    msg_.cmds()[kLeftMotor].mode(static_cast<uint8_t>(kControlWeight * 100.0f));
    publisher_.write(msg_);
  }

  detail::CmdPublisher<GoMotorCmds> publisher_;
  GoMotorCmds msg_;
};

}  // namespace

namespace detail {

std::unique_ptr<HandController> makeDex1Controller() {
  return std::make_unique<Dex1Controller>();
}

std::unique_ptr<HandController> makeDex1InternalController() {
  return std::make_unique<Dex1InternalController>();
}

}  // namespace detail
}  // namespace wbc::eef
