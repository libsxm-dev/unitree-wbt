// 职责：BrainCo 灵巧手控制器。
//
// 每侧一个话题 rt/brainco/{left,right}/cmd（unitree_go MotorCmds_），6 个电机指令，
// q ∈ [0, 1]（0 张开、1 闭合）。指令约定：
//   - 启动时先把所有电机的 dq 置 1.0（最大速度）；
//   - 之后每次下发都把 cmds[0].dq 置 0.3；
//   - 触发开合：张开 {0,1,0,0,0,0}、闭合 {1,1,1,1,1,1}；行走预设 {0,0,0,0,0,0}、
//     遥操预设 {0,1,0,0,0,0}。
//
// 启动时会等待两侧的状态话题（各最多 1 秒）；超时则最多重启两次 brainco_hand.service。
// 仍然不可用时只记 error 日志并照常下发指令。
//
// 重要限制：本仓库无法得知“串口上到底有没有手”。brainco_hand_server 现在在没有
// 有效手设备时不会退出（它留在进程内等待热插拔，并限速打印原因），因此主程序侧
// 不会通过状态话题超时判断“设备无效”并反复重启服务——这只在旧服务自行退出时才发生。
// 重启命令固定为 kRestartCommand，不受环境变量或配置文件改写。

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <utility>

#include <unitree/idl/go2/MotorCmds_.hpp>
#include <unitree/idl/go2/MotorStates_.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

#include "eef/hand_controller.h"
#include "hand_controller_internal.h"

namespace wbc::eef {
namespace {

using GoMotorCmds = unitree_go::msg::dds_::MotorCmds_;
using GoMotorStates = unitree_go::msg::dds_::MotorStates_;
using Pose = std::array<float, 6>;

constexpr size_t kFingerNum = 6;
constexpr float kInitialSpeed = 1.0f;
constexpr float kCommandSpeed = 0.3f;

constexpr Pose kOpenPose = {0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f};
constexpr Pose kClosePose = {1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f};
constexpr Pose kWalkPose = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

constexpr const char* kLeftStateTopic = "rt/brainco/left/state";
constexpr const char* kRightStateTopic = "rt/brainco/right/state";
constexpr const char* kRestartCommand =
    "systemctl --no-ask-password restart brainco_hand.service";
constexpr int kMaxRestartAttempts = 2;
constexpr auto kStateTimeout = std::chrono::seconds(1);
constexpr auto kRestartInterval = std::chrono::milliseconds(500);
constexpr auto kPollInterval = std::chrono::milliseconds(10);
constexpr size_t kMaxCommandOutput = 512;

// 等待状态话题出现数据；timeout 内收到过至少一条返回 true。
bool waitForStateTopic(const char* topic, std::chrono::milliseconds timeout) {
  std::atomic<bool> received{false};
  try {
    unitree::robot::ChannelSubscriber<GoMotorStates> subscriber(
        topic, [&received](const void* /*message*/) { received.store(true); }, 1);
    subscriber.InitChannel();
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!received.load() && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(kPollInterval);
    }
  } catch (const std::exception& e) {
    WBC_LOG_WARN(kLogTag, "订阅 BrainCo 状态话题 {} 失败: {}", topic, e.what());
    return false;
  }
  return received.load();
}

// 重启 BrainCo 手服务（默认实现）。失败只记日志，不抛异常。
void restartHandService() {
  const std::string command = kRestartCommand;
  // LC_ALL=C 让报错信息可预期；--no-ask-password 保证不会等待交互式授权。
  // 该命令经由 /bin/sh 执行，输出合并到标准输出以便写进日志。
  FILE* pipe = popen(("LC_ALL=C " + command + " 2>&1").c_str(), "r");
  if (pipe == nullptr) {
    WBC_LOG_WARN(kLogTag, "无法执行 BrainCo 手服务重启命令: {}", command);
    return;
  }
  std::string output;
  char buffer[256] = {};
  while (output.size() < kMaxCommandOutput && std::fgets(buffer, sizeof(buffer), pipe) != nullptr) {
    output += buffer;
  }
  const int status = pclose(pipe);
  if (status != 0) {
    WBC_LOG_WARN(kLogTag, "重启 BrainCo 手服务失败（退出码 {}）: {}", status, output);
  } else {
    WBC_LOG_INFO(kLogTag, "已重启 BrainCo 手服务");
  }
}

// 等待手服务上线：两侧状态话题各最多等 1 秒；超时则最多重启两次（间隔 500 ms）。
// restart_service 由调用方注入（生产代码传入默认实现，测试传入假函数）。
bool waitForHandService(const std::function<void()>& restart_service) {
  for (int attempt = 0; attempt <= kMaxRestartAttempts; ++attempt) {
    const bool left_ok = waitForStateTopic(kLeftStateTopic, kStateTimeout);
    const bool right_ok = waitForStateTopic(kRightStateTopic, kStateTimeout);
    if (left_ok && right_ok) {
      return true;
    }
    if (attempt == kMaxRestartAttempts) {
      break;
    }
    WBC_LOG_WARN(kLogTag,
                 "BrainCo status topic timed out ({}: {}, {}: {}); "
                 "interface: {}. Restart attempt {}/{} for brainco_hand.service",
                 kLeftStateTopic, left_ok ? "ok" : "no data", kRightStateTopic,
                 right_ok ? "ok" : "no data",
                 std::getenv("WBC_NET_INTERFACE") ? std::getenv("WBC_NET_INTERFACE") : "(default)",
                 attempt + 1, kMaxRestartAttempts);
    restart_service();
    std::this_thread::sleep_for(kRestartInterval);
  }
  return false;
}

class BraincoController final : public detail::TriggerController {
 public:
  explicit BraincoController(std::function<void()> restart_service)
      : TriggerController(EefType::Brainco, static_cast<int>(kFingerNum), true),
        restart_service_(std::move(restart_service)) {
    left_.open("rt/brainco/left/cmd");
    right_.open("rt/brainco/right/cmd");
    left_msg_.cmds().resize(kFingerNum);
    right_msg_.cmds().resize(kFingerNum);

    if (!waitForHandService(restart_service_)) {
      WBC_LOG_ERROR(kLogTag, "BrainCo 手服务不可用（状态话题超时），按常规下发指令");
    }
    // 等服务上线后再发初始化速度，避免重启期间把这条消息发丢。
    publishInitialSpeed();
    // 初始姿态与行走预设一致，迟滞状态也按"收拢"记。
    closed_ = {true, true};
  }

 protected:
  void publishTrigger(bool left_closed, bool right_closed) final {
    send(left_, left_msg_, left_closed ? kClosePose : kOpenPose);
    send(right_, right_msg_, right_closed ? kClosePose : kOpenPose);
  }

  void publishPreset(bool walking) final {
    const Pose& pose = walking ? kWalkPose : kOpenPose;
    send(left_, left_msg_, pose);
    send(right_, right_msg_, pose);
  }

 private:
  void onReplayTargets(const std::vector<double>& targets) final {
    if (targets.size() < 2 * kFingerNum) {
      return;
    }
    send(left_, left_msg_, replayPose(targets, 0));
    send(right_, right_msg_, replayPose(targets, kFingerNum));
  }

  void onRetargeted(hand::HandSide side, const double* q, int count) final {
    Pose pose{};
    for (int i = 0; i < count; ++i) {
      pose[static_cast<size_t>(i)] = static_cast<float>(std::clamp(q[i], 0.0, 1.0));
    }
    if (side == hand::HandSide::Left) {
      send(left_, left_msg_, pose);
    } else {
      send(right_, right_msg_, pose);
    }
  }

  // 录制值 [0..5] 左手、[6..11] 右手；与旧版 set_replay_targets 一致（float，不缩放）。
  static Pose replayPose(const std::vector<double>& targets, size_t offset) {
    Pose pose{};
    for (size_t i = 0; i < kFingerNum; ++i) {
      pose[i] = static_cast<float>(std::clamp(targets[offset + i], 0.0, 1.0));
    }
    return pose;
  }

  // 初始化：所有电机的 dq 置 1.0（最大速度），q 保持 0。
  void publishInitialSpeed() {
    for (auto& cmd : left_msg_.cmds()) {
      cmd.dq(kInitialSpeed);
    }
    for (auto& cmd : right_msg_.cmds()) {
      cmd.dq(kInitialSpeed);
    }
    left_.write(left_msg_);
    right_.write(right_msg_);
  }

  static void send(detail::CmdPublisher<GoMotorCmds>& publisher, GoMotorCmds& msg,
                   const Pose& pose) {
    msg.cmds()[0].dq(kCommandSpeed);
    for (size_t i = 0; i < kFingerNum; ++i) {
      msg.cmds()[i].q(pose[i]);
    }
    publisher.write(msg);
  }

  detail::CmdPublisher<GoMotorCmds> left_;
  detail::CmdPublisher<GoMotorCmds> right_;
  GoMotorCmds left_msg_;
  GoMotorCmds right_msg_;
  // 状态话题超时后用来重启手服务的函数（构造时注入）。
  std::function<void()> restart_service_;
};

}  // namespace

namespace detail {

std::unique_ptr<HandController> makeBraincoController() {
  return std::make_unique<BraincoController>(restartHandService);
}

std::unique_ptr<HandController> makeBraincoController(std::function<void()> restart_service) {
  return std::make_unique<BraincoController>(std::move(restart_service));
}

}  // namespace detail
}  // namespace wbc::eef
