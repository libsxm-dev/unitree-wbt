#pragma once
// 末端控制器内部公共部分：仅供 src/eef/ 下的源文件使用，不属于对外接口。
//
// 约定：
//   - 指令用 Unitree SDK2 的 ChannelPublisher 直接发布，每次调用恰好发布一次
//     （dex1_internal 依赖这一点维持心跳），不使用带后台线程的 RealTimePublisher；
//   - 所有接口都不抛异常：DDS 未初始化、通道创建失败、写入失败都只记日志，
//     通道不可用时发布退化为空操作；
//   - 一把互斥锁保护迟滞状态与发布过程，允许多个线程同时调用。

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

#include <unitree/robot/channel/channel_publisher.hpp>

#include "common/config.h"
#include "common/logging.h"
#include "robot/dds.h"
#include "eef/hand_controller.h"
#include "hand/hand_retarget.h"

namespace wbc::eef {

// 本模块日志的模块标签（WBC_LOG_* 的第一个参数）。
inline constexpr const char* kLogTag = "eef";

}  // namespace wbc::eef

namespace wbc::eef::detail {

// 运控编号：801 / 802 为行走，505 为遥操。
constexpr int kFsmWalkRun = 801;
constexpr int kFsmWalkRun1 = 802;
constexpr int kFsmTeleop = 505;

// trigger 迟滞阈值：高于 0.8 闭合，低于 0.2 张开，中间保持上一状态。
constexpr double kTriggerCloseThreshold = 0.8;
constexpr double kTriggerOpenThreshold = 0.2;

// 同一类日志的最小输出间隔（高频调用下的限频）。
constexpr auto kLogInterval = std::chrono::seconds(1);

// 左右手在内部数组中的下标。
constexpr size_t kLeft = 0;
constexpr size_t kRight = 1;

inline size_t sideIndex(hand::HandSide side) {
  return side == hand::HandSide::Left ? kLeft : kRight;
}

// 运控编号是否为行走（801 / 802）。
bool isWalkRunFsm(int fsm_id);

// 限频器：第一次调用放行，之后每隔 interval 才再放行一次，其余调用只计数。
class RateLimiter {
 public:
  bool allow(std::chrono::milliseconds interval);
  // 自上次放行以来被抑制的条数（不清零，由调用方在放行时读取）。
  int64_t suppressed() const { return suppressed_; }

 private:
  std::chrono::steady_clock::time_point last_{};
  int64_t suppressed_ = 0;
  bool first_ = true;
};

// 指令发布通道：创建失败后 write() 为空操作。
template <typename Msg>
class CmdPublisher {
 public:
  CmdPublisher() = default;

  // 创建话题为 topic 的发布通道。
  // DDS 未初始化或 SDK 抛异常时记 error 日志并保持不可用。
  void open(const std::string& topic) {
    channel_.reset();
    if (!wbc::robot::isDdsInitialized()) {
      WBC_LOG_ERROR(kLogTag, "DDS 未初始化，指令话题 {} 的发布通道未创建", topic);
      return;
    }
    try {
      auto channel = std::make_unique<unitree::robot::ChannelPublisher<Msg>>(topic);
      channel->InitChannel();
      channel_ = std::move(channel);
      WBC_LOG_DEBUG(kLogTag, "已创建指令发布通道 {}", topic);
    } catch (const std::exception& e) {
      WBC_LOG_ERROR(kLogTag, "创建指令发布通道 {} 失败: {}", topic, e.what());
    } catch (...) {
      WBC_LOG_ERROR(kLogTag, "创建指令发布通道 {} 失败: 未知异常", topic);
    }
  }

  // 发布一条指令。通道不可用（已记过 error）或 SDK 写入失败（限频记 warn）时返回 false。
  bool write(const Msg& msg) {
    if (!channel_) {
      return false;
    }
    if (channel_->Write(msg)) {
      return true;
    }
    if (write_error_.allow(kLogInterval)) {
      WBC_LOG_WARN(kLogTag, "写入指令话题 {} 失败（已省略 {} 条同类日志）",
                   channel_->GetChannelName(), write_error_.suppressed());
    }
    return false;
  }

 private:
  std::unique_ptr<unitree::robot::ChannelPublisher<Msg>> channel_;
  RateLimiter write_error_;
};

// 全部末端控制器的公共逻辑：trigger 迟滞、运控预设入口、手势重映射入口。
// 派生类只需要实现"收到什么就发布什么"，锁与日志由基类统一处理。
class ControllerBase : public HandController {
 public:
  bool supportsRetargeting() const final { return retarget_size_ > 0; }
  void applyTriggers(double left, double right) final;
  void applyRetargeted(hand::HandSide side, const hand::HandCommand& command) final;
  void applyFsmPreset(int fsm_id) final;
  void applyReplayTargets(const std::vector<double>& targets) final;

 protected:
  // retarget_size：手势重映射指令的维度（Dex3 为 7，BrainCo / Inspire 为 6，
  // 0 表示不支持）。
  ControllerBase(EefType eef, int retarget_size)
      : eef_(eef), retarget_size_(retarget_size) {}

  // 以下三个函数在持有 mutex_ 的情况下被调用。
  virtual void onTriggers(double left, double right) = 0;
  virtual void onPreset(bool walking) = 0;
  virtual void onRetargeted(hand::HandSide side, const double* q, int count) = 0;
  // 回放目标：调用前已校验为有限值，具体布局由各末端控制器定义。
  virtual void onReplayTargets(const std::vector<double>& /*targets*/) {}

  std::mutex mutex_;
  // 每侧最近一次下发的开合状态，供迟滞与预设使用。
  std::array<bool, 2> closed_{{false, false}};

 private:
  // trigger 非有限值时按 0（张开）处理，并限频记 warn。
  double sanitizeTrigger(double trigger);
  // 迟滞：高于 0.8 闭合，低于 0.2 张开，中间保持上一状态。
  static bool nextClosed(bool current, double trigger);

  EefType eef_;
  int retarget_size_;
  RateLimiter trigger_warn_;
  RateLimiter retarget_warn_;
};

// 非 dex3 末端的公共逻辑：trigger 只决定开/合两个状态，预设只区分行走与遥操。
class TriggerController : public ControllerBase {
 protected:
  // walking_closes_hand：行走预设是否让手收拢。dex1 / dex1_internal 不走这里（没有预设）。
  TriggerController(EefType eef, int retarget_size, bool walking_closes_hand)
      : ControllerBase(eef, retarget_size), walking_closes_hand_(walking_closes_hand) {}

  // 两侧各下发一次开合指令（每侧一条消息；dex1_internal 两侧共用一条）。
  virtual void publishTrigger(bool left_closed, bool right_closed) = 0;
  // 下发运控预设姿态：walking 为 true 表示 801 / 802，false 表示 505。
  virtual void publishPreset(bool walking) = 0;

 private:
  void onTriggers(double /*left*/, double /*right*/) final {
    publishTrigger(closed_[kLeft], closed_[kRight]);
  }
  void onPreset(bool walking) final {
    const bool closed = walking && walking_closes_hand_;
    closed_ = {closed, closed};
    publishPreset(walking);
  }

  // 默认不支持手势重映射（retarget_size 为 0，基类不会调用到这里）；
  // 支持的末端覆盖该函数。
  void onRetargeted(hand::HandSide /*side*/, const double* /*q*/, int /*count*/) override {}

  bool walking_closes_hand_;
};

// 各末端控制器的构造入口（定义在各自的源文件中）。
// dex1 / dex1_internal：wbc 走 rt/hand_sdk，g1d / h2d 把夹爪值交给 lowcmd 手臂控制线程。
std::unique_ptr<HandController> makeDex1Controller(
    RobotType robot, std::function<void(double, double, bool, bool)> lowcmd_sink);
std::unique_ptr<HandController> makeDex1InternalController(
    RobotType robot, std::function<void(double, double, bool, bool)> lowcmd_sink);
std::unique_ptr<HandController> makeDex3Controller();
std::unique_ptr<HandController> makeBraincoController();
std::unique_ptr<HandController> makeInspireController();
std::unique_ptr<HandController> makeInspireH1Controller();

// 仅供测试使用：restart_service 替换"重启 BrainCo 手服务"的默认实现
// （默认执行 systemctl --no-ask-password restart brainco_hand.service），
// 这样单元测试可以验证超时路径，又不会真的改动系统服务。
std::unique_ptr<HandController> makeBraincoController(std::function<void()> restart_service);

}  // namespace wbc::eef::detail
