// 职责：dex1 / dex1_internal 夹爪控制器。
//
// 控制律与 reference/xr_teleoperate 完全一致（见 eef/dex1_gripper_law.h）：
// kp 5.0、kd 0.05，夹爪值线性映射到电机位置，指令最多领先实测 0.18 rad，再经加权滑动平均。
// 控制通道：
//   - dex1（外走线）：G1D / H2D 用 200 Hz 线程，状态取 rt/dex1/{left,right}/state，指令发布到
//     rt/dex1/{left,right}/cmd（与 xr_teleoperate 的 Dex1_1_Gripper_Controller 相同）；
//   - dex1_internal（内走线）：G1D / H2D 随 lowcmd 下发（电机 31 / 33，250 Hz），本文件只转发夹爪值；
//   - wbc 机器人：两种末端都发布 rt/hand_sdk（电机 0 左手、电机 2 右手，cmds[0].mode 携带控制权重，
//     状态取 rt/lowstate 的电机 31 / 33）。

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

#include <unitree/idl/go2/MotorCmd_.hpp>
#include <unitree/idl/go2/MotorCmds_.hpp>
#include <unitree/idl/go2/MotorState_.hpp>
#include <unitree/idl/go2/MotorStates_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/idl/hg/MotorState_.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

#include "eef/dex1_gripper_law.h"
#include "eef/hand_controller.h"
#include "hand_controller_internal.h"

namespace wbc::eef {
namespace {

using GoMotorCmd = unitree_go::msg::dds_::MotorCmd_;
using GoMotorCmds = unitree_go::msg::dds_::MotorCmds_;
using GoMotorStates = unitree_go::msg::dds_::MotorStates_;
using HgLowState = unitree_hg::msg::dds_::LowState_;
using SteadyClock = std::chrono::steady_clock;

constexpr size_t kLeft = detail::kLeft;
constexpr size_t kRight = detail::kRight;

// rt/hand_sdk 的电机数量、左右手电机下标与控制权重。
constexpr size_t kMotorNum = 4;
constexpr size_t kLeftMotor = 0;
constexpr size_t kRightMotor = 2;
constexpr float kControlWeight = 1.0f;
// rt/lowstate 中的左右手夹爪电机下标。
constexpr size_t kLeftStateMotor = 31;
constexpr size_t kRightStateMotor = 33;
// 控制频率：与参考实现的外走线夹爪一致（200 Hz）。
constexpr auto kControlPeriod = std::chrono::microseconds(5000);
// 启动后等这么久仍没有收到夹爪电机状态就记一条错误（之后继续等）。
constexpr auto kStateWaitTimeout = std::chrono::seconds(5);
// 状态订阅的队列长度（与末端状态监视一致）。
constexpr int64_t kStateQueueLen = 10;

// 写入一个夹爪电机的位置指令：q、dq=0、kp=5.0、kd=0.05、tau=0（与参考实现一致）。
// 参考实现不设置 mode（保持 IDL 默认值 0），这里也不设置。
void setGripper(GoMotorCmd& cmd, double q) {
  cmd.q(static_cast<float>(q));
  cmd.dq(0.0f);
  cmd.kp(static_cast<float>(Dex1GripperLaw::kKp));
  cmd.kd(static_cast<float>(Dex1GripperLaw::kKd));
  cmd.tau(0.0f);
}

// 状态话题订阅：创建失败只记日志。
template <typename Msg>
class StateSubscription {
 public:
  template <typename Handler>
  StateSubscription(const std::string& topic, Handler handler) {
    if (!wbc::robot::isDdsInitialized()) {
      WBC_LOG_ERROR(kLogTag, "DDS 未初始化，状态话题 {} 的订阅未创建", topic);
      return;
    }
    try {
      auto subscriber = std::make_unique<unitree::robot::ChannelSubscriber<Msg>>(
          topic, [handler](const void* raw) { handler(*static_cast<const Msg*>(raw)); },
          kStateQueueLen);
      subscriber->InitChannel();
      subscriber_ = std::move(subscriber);
      WBC_LOG_DEBUG(kLogTag, "已订阅状态话题 {}", topic);
    } catch (const std::exception& e) {
      WBC_LOG_ERROR(kLogTag, "订阅状态话题 {} 失败: {}", topic, e.what());
    } catch (...) {
      WBC_LOG_ERROR(kLogTag, "订阅状态话题 {} 失败: 未知异常", topic);
    }
  }

 private:
  std::unique_ptr<unitree::robot::ChannelSubscriber<Msg>> subscriber_;
};

// 夹爪控制器共有的部分：trigger、手势重映射、运控预设都不适用（夹爪只按夹爪值控制）。
class GripperControllerBase : public HandController {
 public:
  bool supportsRetargeting() const final { return false; }
  void applyTriggers(double /*left*/, double /*right*/) final {}
  void applyRetargeted(hand::HandSide /*side*/, const hand::HandCommand& /*command*/) final {}
  void applyFsmPreset(FsmPreset /*preset*/) final {}
};

// 带 200 Hz 控制线程的夹爪控制器：每个周期读取最近一次夹爪值与电机位置，按控制律计算并发布指令。
// 派生类实现 readState() / publish()；派生类的析构函数必须先调用 stopThread()。
class ThreadedGripperBase : public GripperControllerBase {
 public:
  void applyGripperValues(double left, double right, bool left_ready, bool right_ready) final {
    std::lock_guard<std::mutex> lock(values_mutex_);
    values_[0] = left;
    values_[1] = right;
    ready_[0] = left_ready;
    ready_[1] = right_ready;
  }

 protected:
  // 读取左右电机当前位置；两侧都还没有收到过状态时返回 false（此时不下发指令）。
  virtual bool readState(double& left, double& right) const = 0;
  // 发布一条指令（每个周期恰好一次）。
  virtual void publish(double left_cmd, double right_cmd) = 0;

  void startThread() {
    running_.store(true);
    thread_ = std::thread([this] { loop(); });
  }

  void stopThread() {
    running_.store(false);
    if (thread_.joinable()) {
      thread_.join();
    }
  }

 private:
  void loop() {
    Dex1GripperLaw law;
    const auto started = SteadyClock::now();
    bool logged_missing = false;
    auto last_debug_log = SteadyClock::time_point{};
    auto next = SteadyClock::now();
    while (running_.load()) {
      next += kControlPeriod;
      const auto now = SteadyClock::now();
      if (next < now) {
        next = now;  // 本周期落后：重置基准，不追赶
      }
      double state[2] = {0.0, 0.0};
      if (!readState(state[0], state[1])) {
        if (!logged_missing && now - started >= kStateWaitTimeout) {
          logged_missing = true;
          WBC_LOG_ERROR(kLogTag, "{} 秒内没有收到夹爪电机状态，夹爪指令未下发", kStateWaitTimeout.count());
        }
        std::this_thread::sleep_until(next);
        continue;
      }
      double values[2] = {0.0, 0.0};
      bool ready[2] = {false, false};
      {
        std::lock_guard<std::mutex> lock(values_mutex_);
        values[0] = values_[0];
        values[1] = values_[1];
        ready[0] = ready_[0];
        ready[1] = ready_[1];
      }
      double commands[2] = {0.0, 0.0};
      law.step(values[0], values[1], ready[0], ready[1], state[0], state[1], commands[0], commands[1]);
      if (now - last_debug_log >= std::chrono::seconds(1)) {
        last_debug_log = now;
        WBC_LOG_DEBUG(kLogTag,
                      "夹爪：值 {:.2f} / {:.2f}，就绪 {} / {}，实测 {:.3f} / {:.3f}，指令 {:.3f} / {:.3f}",
                      values[0], values[1], ready[0], ready[1], state[0], state[1], commands[0],
                      commands[1]);
      }
      publish(commands[0], commands[1]);
      std::this_thread::sleep_until(next);
    }
  }

  std::mutex values_mutex_;
  double values_[2] = {0.0, 0.0};
  bool ready_[2] = {false, false};
  std::atomic<bool> running_{false};
  std::thread thread_;
};

// dex1（外走线）：rt/dex1/{left,right}/state 与 rt/dex1/{left,right}/cmd，两侧各自一条消息。
class Dex1ExternalGripperController final : public ThreadedGripperBase {
 public:
  Dex1ExternalGripperController() {
    left_.open("rt/dex1/left/cmd");
    right_.open("rt/dex1/right/cmd");
    left_msg_.cmds().resize(1);
    right_msg_.cmds().resize(1);
    left_state_ = makeState("rt/dex1/left/state", kLeft);
    right_state_ = makeState("rt/dex1/right/state", kRight);
    startThread();
  }

  ~Dex1ExternalGripperController() override { stopThread(); }

 protected:
  bool readState(double& left, double& right) const override {
    if (!state_seen_[kLeft].load() || !state_seen_[kRight].load()) {
      return false;
    }
    left = state_q_[kLeft].load();
    right = state_q_[kRight].load();
    return true;
  }

  void publish(double left_cmd, double right_cmd) override {
    setGripper(left_msg_.cmds()[0], left_cmd);
    left_.write(left_msg_);
    setGripper(right_msg_.cmds()[0], right_cmd);
    right_.write(right_msg_);
  }

 private:
  std::unique_ptr<StateSubscription<GoMotorStates>> makeState(const std::string& topic, size_t side) {
    return std::make_unique<StateSubscription<GoMotorStates>>(
        topic, [this, side](const GoMotorStates& msg) {
          if (msg.states().empty()) {
            return;
          }
          const float q = msg.states()[0].q();
          if (!std::isfinite(q)) {
            return;
          }
          state_q_[side].store(q);
          state_seen_[side].store(true);
        });
  }

  detail::CmdPublisher<GoMotorCmds> left_;
  detail::CmdPublisher<GoMotorCmds> right_;
  GoMotorCmds left_msg_;
  GoMotorCmds right_msg_;
  std::array<std::atomic<float>, 2> state_q_{0.0f, 0.0f};
  std::array<std::atomic<bool>, 2> state_seen_{false, false};
  std::unique_ptr<StateSubscription<GoMotorStates>> left_state_;
  std::unique_ptr<StateSubscription<GoMotorStates>> right_state_;
};

// wbc：rt/hand_sdk。4 个电机指令，电机 0 左手、电机 2 右手，cmds[0].mode 携带控制权重；
// 状态取 rt/lowstate 的电机 31 / 33。
class HandSdkGripperController final : public ThreadedGripperBase {
 public:
  HandSdkGripperController() {
    publisher_.open("rt/hand_sdk");
    msg_.cmds().resize(kMotorNum);
    low_state_ = std::make_unique<StateSubscription<HgLowState>>(
        "rt/lowstate", [this](const HgLowState& state) {
          const auto& motors = state.motor_state();
          const float left = motors[kLeftStateMotor].q();
          const float right = motors[kRightStateMotor].q();
          if (!std::isfinite(left) || !std::isfinite(right)) {
            return;
          }
          state_q_[kLeft].store(left);
          state_q_[kRight].store(right);
          state_seen_.store(true);
        });
    startThread();
  }

  ~HandSdkGripperController() override { stopThread(); }

 protected:
  bool readState(double& left, double& right) const override {
    if (!state_seen_.load()) {
      return false;
    }
    left = state_q_[kLeft].load();
    right = state_q_[kRight].load();
    return true;
  }

  void publish(double left_cmd, double right_cmd) override {
    // 每次都发布（心跳）：权重放在 cmds[0].mode，必须在 setGripper 之后写。
    setGripper(msg_.cmds()[kLeftMotor], left_cmd);
    setGripper(msg_.cmds()[kRightMotor], right_cmd);
    msg_.cmds()[kLeftMotor].mode(static_cast<uint8_t>(kControlWeight * 100.0f));
    publisher_.write(msg_);
  }

 private:
  detail::CmdPublisher<GoMotorCmds> publisher_;
  GoMotorCmds msg_;
  std::array<std::atomic<float>, 2> state_q_{0.0f, 0.0f};
  std::atomic<bool> state_seen_{false};
  std::unique_ptr<StateSubscription<HgLowState>> low_state_;
};

// dex1_internal、G1D / H2D：夹爪由 lowcmd 手臂控制线程下发（夹爪电机 31 / 33），这里只把夹爪值转给它。
class LowCmdGripperController final : public GripperControllerBase {
 public:
  explicit LowCmdGripperController(std::function<void(double, double, bool, bool)> sink)
      : sink_(std::move(sink)) {}

  void applyGripperValues(double left, double right, bool left_ready, bool right_ready) final {
    if (sink_) {
      sink_(left, right, left_ready, right_ready);
    }
  }

 private:
  std::function<void(double, double, bool, bool)> sink_;
};

std::unique_ptr<HandController> makeGripperController(
    EefType eef, RobotType robot, std::function<void(double, double, bool, bool)> lowcmd_sink) {
  if (robot == RobotType::Wbc) {
    return std::make_unique<HandSdkGripperController>();
  }
  if (eef == EefType::Dex1) {
    return std::make_unique<Dex1ExternalGripperController>();
  }
  if (!lowcmd_sink) {
    WBC_LOG_ERROR(kLogTag, "夹爪控制器不可用");
  }
  return std::make_unique<LowCmdGripperController>(std::move(lowcmd_sink));
}

}  // namespace

namespace detail {

std::unique_ptr<HandController> makeDex1Controller(
    RobotType robot, std::function<void(double, double, bool, bool)> lowcmd_sink) {
  return makeGripperController(EefType::Dex1, robot, std::move(lowcmd_sink));
}

std::unique_ptr<HandController> makeDex1InternalController(
    RobotType robot, std::function<void(double, double, bool, bool)> lowcmd_sink) {
  return makeGripperController(EefType::Dex1Internal, robot, std::move(lowcmd_sink));
}

}  // namespace detail
}  // namespace wbc::eef
