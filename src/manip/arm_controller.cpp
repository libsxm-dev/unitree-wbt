// 职责：lowcmd 手臂控制线程（250 Hz）。

#include "manip/arm_controller.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <exception>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>

#include "common/logging.h"
#include "eef/dex1_gripper_law.h"
#include "robot/dds.h"
#include "robot/lowcmd_crc.h"

namespace wbc::manip {
namespace {

using SteadyClock = std::chrono::steady_clock;
using LowCmd = unitree_hg::msg::dds_::LowCmd_;

constexpr const char* kLogTag = "manip";
constexpr const char* kTopicLowCmd = "rt/lowcmd";

bool isValidMotor(int motor) { return motor >= 0 && motor < robot::kMotorCount; }

}  // namespace

struct ArmController::Impl {
  Impl(const ArmControllerConfig& in_config, const robot::RobotStateMonitor& in_robot_state)
      : config(in_config), robot_state(in_robot_state) {
    if (config.arm_motors.size() != static_cast<size_t>(kArmDof)) {
      throw std::invalid_argument("arm_motors 必须是 " + std::to_string(kArmDof) + " 个电机");
    }
    std::array<bool, robot::kMotorCount> used{};
    for (const int motor : config.arm_motors) {
      if (!isValidMotor(motor) || used[static_cast<size_t>(motor)]) {
        throw std::invalid_argument("arm_motors 含有非法或重复的电机编号");
      }
      used[static_cast<size_t>(motor)] = true;
    }
    for (const int motor : config.head_motors) {
      if (!isValidMotor(motor) || used[static_cast<size_t>(motor)]) {
        throw std::invalid_argument("head_motors 含有非法或重复的电机编号");
      }
      used[static_cast<size_t>(motor)] = true;
    }
    if (config.head_motors.size() > 2) {
      throw std::invalid_argument("head_motors 最多两个电机（俯仰、偏航）");
    }
    for (const int motor : config.gripper_motors) {
      if (!isValidMotor(motor) || used[static_cast<size_t>(motor)]) {
        throw std::invalid_argument("gripper_motors 含有非法或重复的电机编号");
      }
      used[static_cast<size_t>(motor)] = true;
    }
    if (config.gripper_motors.size() != 0 && config.gripper_motors.size() != 2) {
      throw std::invalid_argument("gripper_motors 必须为空或两个电机（左手、右手）");
    }
    if (!(config.control_dt > 0.0) || !(config.velocity_limit > 0.0)) {
      throw std::invalid_argument("control_dt 与 velocity_limit 必须为正");
    }
    controlled = config.arm_motors;
    controlled.insert(controlled.end(), config.head_motors.begin(), config.head_motors.end());
  }

  bool start() {
    if (running.load()) {
      return true;
    }
    if (!robot::isDdsInitialized()) {
      WBC_LOG_ERROR(kLogTag, "DDS 未初始化，手臂控制线程未启动");
      return false;
    }
    robot::LowStateSnapshot state;
    const auto deadline = SteadyClock::now() + std::chrono::milliseconds(config.state_timeout_ms);
    while (SteadyClock::now() < deadline) {
      if (robot_state.lowStateSnapshot(state)) {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if (!robot_state.lowStateSnapshot(state)) {
      WBC_LOG_ERROR(kLogTag, "{} 秒内没有收到 CRC 校验通过的 rt/lowstate，手臂控制线程未启动",
                    config.state_timeout_ms / 1000);
      return false;
    }
    for (int i = 0; i < kArmDof; ++i) {
      startup_arm_q[static_cast<size_t>(i)] = state.q[static_cast<size_t>(config.arm_motors[static_cast<size_t>(i)])];
    }
    for (size_t i = 0; i < config.head_motors.size() && i < 2; ++i) {
      startup_head_q[i] = state.q[static_cast<size_t>(config.head_motors[i])];
    }
    {
      std::lock_guard<std::mutex> lock(target_mutex);
      for (const int motor : controlled) {
        target_q[static_cast<size_t>(motor)] = state.q[static_cast<size_t>(motor)];
        target_tau[static_cast<size_t>(motor)] = 0.0;
      }
    }

    try {
      publisher = std::make_unique<unitree::robot::ChannelPublisher<LowCmd>>(kTopicLowCmd);
      publisher->InitChannel();
    } catch (const std::exception& e) {
      WBC_LOG_ERROR(kLogTag, "创建 {} 发布通道失败: {}", kTopicLowCmd, e.what());
      publisher.reset();
      return false;
    }
    running.store(true);
    worker = std::thread([this] { loop(); });
    WBC_LOG_INFO(kLogTag, "手臂控制线程已启动：{} Hz，受控电机 {} 个，速度上限 {} rad/s",
                 static_cast<int>(std::lround(1.0 / config.control_dt)), controlled.size(),
                 config.velocity_limit);
    return true;
  }

  void stop() {
    if (running.exchange(false) && worker.joinable()) {
      worker.join();
      WBC_LOG_INFO(kLogTag, "手臂控制线程已停止");
    }
  }

  void loop() {
    const auto period = std::chrono::duration_cast<SteadyClock::duration>(
        std::chrono::duration<double>(config.control_dt));
    const auto stale = std::chrono::milliseconds(config.stale_state_ms);
    LowCmd cmd{};
    uint64_t stale_count = 0;
    uint64_t invalid_target_count = 0;
    auto next = SteadyClock::now();
    while (running.load()) {
      next += period;
      const auto now = SteadyClock::now();
      if (next < now) {
        next = now;  // 本周期落后：重置基准，不追赶
      }

      const auto publish = [this](LowCmd& message) {
        try {
          if (!publisher->Write(message)) {
            WBC_LOG_WARN(kLogTag, "lowcmd 发布失败");
          }
        } catch (const std::exception& e) {
          WBC_LOG_WARN(kLogTag, "lowcmd 发布异常: {}", e.what());
        }
      };

      // 释放：下发一次全零指令，之后不再下发，直到收到新的目标。
      if (release_requested.exchange(false)) {
        LowCmd zero{};
        robot::LowStateSnapshot release_state;
        if (robot_state.lowStateSnapshot(release_state)) {
          zero.mode_machine() = static_cast<uint8_t>(release_state.mode_machine);
        }
        zero.crc() = robot::frameCrc(&zero, sizeof(LowCmd));
        publish(zero);
        released.store(true);
        WBC_LOG_INFO(kLogTag, "已下发一次全零 lowcmd，停止下发直到收到新的目标");
      }
      if (released.load()) {
        std::this_thread::sleep_until(next);
        continue;
      }

      robot::LowStateSnapshot state;
      if (!robot_state.lowStateSnapshot(state) || now - state.received_at > stale) {
        // 状态不可用时不下发：机器人侧按"指令消失"处理。
        if (stale_count++ % 250 == 0) {
          WBC_LOG_ERROR(kLogTag, "rt/lowstate 超过 {} ms 没有更新，暂停下发 lowcmd", config.stale_state_ms);
        }
        std::this_thread::sleep_until(next);
        continue;
      }

      std::array<double, robot::kMotorCount> q_target{};
      std::array<double, robot::kMotorCount> tau_target{};
      {
        std::lock_guard<std::mutex> lock(target_mutex);
        q_target = target_q;
        tau_target = target_tau;
      }
      bool finite = true;
      for (const int motor : controlled) {
        finite = finite && std::isfinite(q_target[static_cast<size_t>(motor)]) &&
                 std::isfinite(tau_target[static_cast<size_t>(motor)]);
      }
      if (!finite) {
        if (invalid_target_count++ % 250 == 0) {
          WBC_LOG_WARN(kLogTag, "手臂目标含非有限值，本周期保持当前位置且不下发力矩");
        }
        for (const int motor : controlled) {
          q_target[static_cast<size_t>(motor)] = state.q[static_cast<size_t>(motor)];
          tau_target[static_cast<size_t>(motor)] = 0.0;
        }
      }

      cmd.mode_pr() = 0;
      cmd.mode_machine() = static_cast<uint8_t>(state.mode_machine);
      // 速度限幅：每组整组缩放，使组内最快的一个关节每周期移动不超过 速度上限 × control_dt。
      const auto write_group = [&](const std::vector<int>& motors, double velocity_limit) {
        if (motors.empty()) {
          return;
        }
        double max_delta = 0.0;
        for (const int motor : motors) {
          max_delta = std::max(max_delta, std::fabs(q_target[static_cast<size_t>(motor)] -
                                                    state.q[static_cast<size_t>(motor)]));
        }
        const double step = velocity_limit * config.control_dt;
        const double scale = step > 0.0 ? std::max(max_delta / step, 1.0) : 1.0;
        for (const int motor : motors) {
          const size_t index = static_cast<size_t>(motor);
          auto& joint = cmd.motor_cmd()[index];
          joint.mode(1);
          joint.q(static_cast<float>(state.q[index] + (q_target[index] - state.q[index]) / scale));
          joint.dq(0.0f);
          joint.tau(static_cast<float>(tau_target[index]));
          joint.kp(static_cast<float>(config.kp[index]));
          joint.kd(static_cast<float>(config.kd[index]));
        }
      };
      write_group(config.arm_motors, config.velocity_limit);
      write_group(config.head_motors, config.head_velocity_limit);
      if (config.gripper_motors.size() == 2) {
        // 夹爪：按 xr_teleoperate 的夹爪控制律计算指令位置（实测位置取 lowstate 的夹爪电机）。
        const size_t left = static_cast<size_t>(config.gripper_motors[0]);
        const size_t right = static_cast<size_t>(config.gripper_motors[1]);
        if (std::isfinite(state.q[left]) && std::isfinite(state.q[right])) {
          double values[2] = {0.0, 0.0};
          bool ready[2] = {false, false};
          {
            std::lock_guard<std::mutex> lock(gripper_mutex);
            values[0] = gripper_values[0];
            values[1] = gripper_values[1];
            ready[0] = gripper_ready[0];
            ready[1] = gripper_ready[1];
          }
          double commands[2] = {0.0, 0.0};
          gripper_law.step(values[0], values[1], ready[0], ready[1], state.q[left], state.q[right],
                           commands[0], commands[1]);
          const size_t motors[2] = {left, right};
          for (int i = 0; i < 2; ++i) {
            auto& joint = cmd.motor_cmd()[motors[i]];
            joint.mode(1);
            joint.q(static_cast<float>(commands[i]));
            joint.dq(0.0f);
            joint.tau(0.0f);
            joint.kp(static_cast<float>(config.kp[motors[i]]));
            joint.kd(static_cast<float>(config.kd[motors[i]]));
          }
        }
      }
      cmd.crc() = robot::frameCrc(&cmd, sizeof(LowCmd));
      publish(cmd);
      std::this_thread::sleep_until(next);
    }
  }

  ArmControllerConfig config;
  const robot::RobotStateMonitor& robot_state;
  std::vector<int> controlled;  // 手臂 + 头部电机
  std::unique_ptr<unitree::robot::ChannelPublisher<LowCmd>> publisher;
  std::thread worker;
  std::atomic<bool> running{false};

  std::mutex target_mutex;
  std::array<double, robot::kMotorCount> target_q{};
  std::array<double, robot::kMotorCount> target_tau{};
  std::atomic<bool> release_requested{false};
  std::atomic<bool> released{false};
  // 夹爪：主循环写入最近一次夹爪值，发布线程读取。
  std::mutex gripper_mutex;
  double gripper_values[2] = {0.0, 0.0};
  bool gripper_ready[2] = {false, false};
  eef::Dex1GripperLaw gripper_law;  // 只在发布线程里使用

  std::array<double, kArmDof> startup_arm_q{};
  std::array<double, 2> startup_head_q{};
};

ArmController::ArmController(const ArmControllerConfig& config,
                             const robot::RobotStateMonitor& robot_state)
    : impl_(std::make_unique<Impl>(config, robot_state)) {}

ArmController::~ArmController() { impl_->stop(); }

bool ArmController::start() { return impl_->start(); }

void ArmController::stop() { impl_->stop(); }

bool ArmController::running() const { return impl_->running.load(); }

void ArmController::setArmTarget(const std::array<double, kArmDof>& q,
                                 const std::array<double, kArmDof>& tau_ff) {
  impl_->released.store(false);
  std::lock_guard<std::mutex> lock(impl_->target_mutex);
  for (int i = 0; i < kArmDof; ++i) {
    const size_t motor = static_cast<size_t>(impl_->config.arm_motors[static_cast<size_t>(i)]);
    impl_->target_q[motor] = q[static_cast<size_t>(i)];
    impl_->target_tau[motor] = tau_ff[static_cast<size_t>(i)];
  }
}

void ArmController::setGripperValues(double left, double right, bool left_ready, bool right_ready) {
  std::lock_guard<std::mutex> lock(impl_->gripper_mutex);
  impl_->gripper_values[0] = left;
  impl_->gripper_values[1] = right;
  impl_->gripper_ready[0] = left_ready;
  impl_->gripper_ready[1] = right_ready;
}

void ArmController::setHeadTarget(double pitch, double yaw) {
  if (impl_->config.head_motors.empty()) {
    return;
  }
  impl_->released.store(false);
  std::lock_guard<std::mutex> lock(impl_->target_mutex);
  impl_->target_q[static_cast<size_t>(impl_->config.head_motors[0])] = pitch;
  impl_->target_tau[static_cast<size_t>(impl_->config.head_motors[0])] = 0.0;
  if (impl_->config.head_motors.size() > 1) {
    impl_->target_q[static_cast<size_t>(impl_->config.head_motors[1])] = yaw;
    impl_->target_tau[static_cast<size_t>(impl_->config.head_motors[1])] = 0.0;
  }
}

void ArmController::release() { impl_->release_requested.store(true); }

bool ArmController::currentArmQ(std::array<double, kArmDof>& q) const {
  robot::LowStateSnapshot state;
  if (!impl_->robot_state.lowStateSnapshot(state)) {
    return false;
  }
  for (int i = 0; i < kArmDof; ++i) {
    q[static_cast<size_t>(i)] =
        state.q[static_cast<size_t>(impl_->config.arm_motors[static_cast<size_t>(i)])];
  }
  return true;
}

bool ArmController::currentArmDq(std::array<double, kArmDof>& dq) const {
  robot::LowStateSnapshot state;
  if (!impl_->robot_state.lowStateSnapshot(state)) {
    return false;
  }
  for (int i = 0; i < kArmDof; ++i) {
    dq[static_cast<size_t>(i)] =
        state.dq[static_cast<size_t>(impl_->config.arm_motors[static_cast<size_t>(i)])];
  }
  return true;
}

bool ArmController::currentMotorQ(int motor, double& q) const {
  if (!isValidMotor(motor)) {
    return false;
  }
  robot::LowStateSnapshot state;
  if (!impl_->robot_state.lowStateSnapshot(state)) {
    return false;
  }
  q = state.q[static_cast<size_t>(motor)];
  return true;
}

const std::array<double, kArmDof>& ArmController::startupArmQ() const { return impl_->startup_arm_q; }

std::array<double, 2> ArmController::startupHeadQ() const { return impl_->startup_head_q; }

}  // namespace wbc::manip
