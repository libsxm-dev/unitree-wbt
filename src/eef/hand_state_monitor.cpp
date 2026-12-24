// 职责：末端状态与指令的订阅（数据采集用）。
//
// 每种末端订阅各自的状态话题与指令话题，把最近一次收到的数值换算后保存在内存里，
// 供录制线程随时读取。回调在 SDK 的订阅线程里执行，读取在录制线程里进行，
// 因此所有读写都经过同一把互斥锁。订阅创建失败只记 error 日志，对应数据保持全 0。

#include "eef/hand_state_monitor.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include <unitree/idl/go2/MotorCmds_.hpp>
#include <unitree/idl/go2/MotorStates_.hpp>
#include <unitree/idl/hg/HandCmd_.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/HandState_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

#include "common/config.h"
#include "common/logging.h"
#include "robot/dds.h"
#include "inspire_hand_ctrl.hpp"
#include "inspire_hand_state.hpp"

namespace wbc::eef {
namespace {

// 本模块日志的模块标签（WBC_LOG_* 的第一个参数）。
constexpr const char* kLogTag = "eef";

using GoMotorCmds = unitree_go::msg::dds_::MotorCmds_;
using GoMotorStates = unitree_go::msg::dds_::MotorStates_;
using HgHandCmd = unitree_hg::msg::dds_::HandCmd_;
using HgHandState = unitree_hg::msg::dds_::HandState_;
using HgLowCmd = unitree_hg::msg::dds_::LowCmd_;
using HgLowState = unitree_hg::msg::dds_::LowState_;
using InspireCmd = inspire::inspire_hand_ctrl;
using InspireState = inspire::inspire_hand_state;

constexpr size_t kDex3MotorNum = 7;    // dex3 每侧关节数
constexpr size_t kFingerNum = 6;       // brainco / inspire 每侧手指电机数
constexpr double kDex1FullScale = 5.5;  // dex1 夹爪行程（rad）
constexpr double kInspireFullScale = 1000.0;  // inspire 角度满量程
constexpr size_t kDex1InternalLeftMotor = 31;   // rt/lowstate 中的左手电机
constexpr size_t kDex1InternalRightMotor = 33;  // rt/lowstate 中的右手电机
constexpr int64_t kQueueLen = 10;  // 订阅队列长度（与旧版一致）

// 把电机列表的前 count 个位置按 scale 换算后写入 destination[offset...]。
template <typename Motor>
void writeMotorSlice(const std::vector<Motor>& motors, size_t count, size_t offset,
                     double scale, std::vector<double>& destination) {
  const size_t n = std::min(count, motors.size());
  for (size_t i = 0; i < n; ++i) {
    destination[offset + i] = static_cast<double>(motors[i].q()) / scale;
  }
}

void writeAngleSlice(const std::vector<int16_t>& angles, size_t count, size_t offset,
                     double scale, std::vector<double>& destination) {
  const size_t n = std::min(count, angles.size());
  for (size_t i = 0; i < n; ++i) {
    destination[offset + i] = static_cast<double>(angles[i]) / scale;
  }
}

}  // namespace

struct HandStateMonitor::Impl {
  explicit Impl(EefType eef_type)
      : eef(eef_type),
        state(static_cast<size_t>(HandStateMonitor::dimension(eef_type)), 0.0),
        command(static_cast<size_t>(HandStateMonitor::dimension(eef_type)), 0.0) {}

  EefType eef;
  // mutex 必须先于 state / command / subscriptions 声明：析构时最后销毁，
  // 保证订阅线程在成员失效之前就已经退出。
  mutable std::mutex mutex;
  std::vector<double> state;
  std::vector<double> command;

  // 不同消息类型的订阅者没有公共基类，用一层空接口统一持有。
  struct Subscription {
    virtual ~Subscription() = default;
  };

  template <typename Msg>
  struct Channel final : Subscription {
    Channel(const std::string& topic, const std::function<void(const void*)>& handler)
        : subscriber(topic, handler, kQueueLen) {
      subscriber.InitChannel();
    }
    unitree::robot::ChannelSubscriber<Msg> subscriber;
  };

  std::vector<std::unique_ptr<Subscription>> subscriptions;
  int failed_subscriptions = 0;

  // 订阅 topic；handler 在持有 mutex 的情况下收到反序列化后的消息。
  template <typename Msg, typename Handler>
  void subscribe(const std::string& topic, Handler handler) {
    try {
      auto channel = std::make_unique<Channel<Msg>>(
          topic, [this, handler](const void* raw) {
            std::lock_guard<std::mutex> lock(mutex);
            handler(*static_cast<const Msg*>(raw));
          });
      subscriptions.push_back(std::move(channel));
    } catch (const std::exception& e) {
      ++failed_subscriptions;
      WBC_LOG_ERROR(kLogTag, "订阅末端话题 {} 失败: {}", topic, e.what());
    } catch (...) {
      ++failed_subscriptions;
      WBC_LOG_ERROR(kLogTag, "订阅末端话题 {} 失败: 未知异常", topic);
    }
  }

  // 两侧话题共用的订阅：makeTopic(side, "state" / "cmd")。
  template <typename Msg, typename Handler>
  void subscribeSides(const char* left_topic, const char* right_topic, Handler handler) {
    subscribe<Msg>(left_topic, [handler](const Msg& msg) { handler(msg, size_t{0}); });
    subscribe<Msg>(right_topic, [handler](const Msg& msg) { handler(msg, size_t{1}); });
  }

  void subscribeDex3() {
    subscribeSides<HgHandState>(
        "rt/dex3/left/state", "rt/dex3/right/state", [this](const HgHandState& msg, size_t side) {
          if (msg.motor_state().size() < kDex3MotorNum) {
            return;
          }
          for (size_t i = 0; i < kDex3MotorNum; ++i) {
            state[side * kDex3MotorNum + i] = msg.motor_state()[i].q();
          }
        });
    subscribeSides<HgHandCmd>(
        "rt/dex3/left/cmd", "rt/dex3/right/cmd", [this](const HgHandCmd& msg, size_t side) {
          if (msg.motor_cmd().size() < kDex3MotorNum) {
            return;
          }
          for (size_t i = 0; i < kDex3MotorNum; ++i) {
            command[side * kDex3MotorNum + i] = msg.motor_cmd()[i].q();
          }
        });
  }

  // dex1（外走线）、G1D / H2D：rt/dex1/{left,right}/state 与 rt/dex1/{left,right}/cmd。
  void subscribeDex1External() {
    subscribeSides<GoMotorStates>(
        "rt/dex1/left/state", "rt/dex1/right/state", [this](const GoMotorStates& msg, size_t side) {
          if (msg.states().empty()) {
            return;
          }
          state[side] = static_cast<double>(msg.states()[0].q()) / kDex1FullScale;
        });
    subscribeSides<GoMotorCmds>(
        "rt/dex1/left/cmd", "rt/dex1/right/cmd", [this](const GoMotorCmds& msg, size_t side) {
          if (msg.cmds().empty()) {
            return;
          }
          command[side] = static_cast<double>(msg.cmds()[0].q()) / kDex1FullScale;
        });
  }

  // dex1（wbc）与 dex1_internal：状态取 rt/lowstate 电机 31 / 33；指令 wbc 取 rt/hand_sdk（电机 0 / 2），
  // g1d / h2d 的 dex1_internal 取 rt/lowcmd（电机 31 / 33）。
  void subscribeGripper(bool lowcmd) {
    subscribe<HgLowState>("rt/lowstate", [this](const HgLowState& msg) {
      const auto& motors = msg.motor_state();
      if (motors.size() <= kDex1InternalRightMotor) return;
      state[0] = static_cast<double>(motors[kDex1InternalLeftMotor].q()) / kDex1FullScale;
      state[1] = static_cast<double>(motors[kDex1InternalRightMotor].q()) / kDex1FullScale;
    });
    if (lowcmd) {
      subscribe<HgLowCmd>("rt/lowcmd", [this](const HgLowCmd& msg) {
        const auto& cmds = msg.motor_cmd();
        if (cmds.size() <= kDex1InternalRightMotor) return;
        command[0] = static_cast<double>(cmds[kDex1InternalLeftMotor].q()) / kDex1FullScale;
        command[1] = static_cast<double>(cmds[kDex1InternalRightMotor].q()) / kDex1FullScale;
      });
    } else {
      subscribe<GoMotorCmds>("rt/hand_sdk", [this](const GoMotorCmds& msg) {
        if (msg.cmds().size() <= 2) {
          return;
        }
        command[0] = static_cast<double>(msg.cmds()[0].q()) / kDex1FullScale;
        command[1] = static_cast<double>(msg.cmds()[2].q()) / kDex1FullScale;
      });
    }
  }

  void subscribeBrainco() {
    subscribeSides<GoMotorStates>(
        "rt/brainco/left/state", "rt/brainco/right/state",
        [this](const GoMotorStates& msg, size_t side) {
          writeMotorSlice(msg.states(), kFingerNum, side * kFingerNum, 1.0, state);
        });
    subscribeSides<GoMotorCmds>(
        "rt/brainco/left/cmd", "rt/brainco/right/cmd", [this](const GoMotorCmds& msg, size_t side) {
          writeMotorSlice(msg.cmds(), kFingerNum, side * kFingerNum, 1.0, command);
        });
  }

  // inspire_h1：rt/inspire_h1/{left,right}/{state,cmd}，数值范围 [0, 1]。
  void subscribeInspireH1() {
    subscribeSides<GoMotorStates>(
        "rt/inspire_h1/left/state", "rt/inspire_h1/right/state",
        [this](const GoMotorStates& msg, size_t side) {
          writeMotorSlice(msg.states(), kFingerNum, side * kFingerNum, 1.0, state);
        });
    subscribeSides<GoMotorCmds>(
        "rt/inspire_h1/left/cmd", "rt/inspire_h1/right/cmd",
        [this](const GoMotorCmds& msg, size_t side) {
          writeMotorSlice(msg.cmds(), kFingerNum, side * kFingerNum, 1.0, command);
        });
  }

  // inspire_ftp 与 inspire_dfx 相同（wbc 场景下的用户约定，见 hand_controller 注释）。
  void subscribeInspire() {
    subscribeSides<InspireState>(
        "rt/inspire_hand/state/l", "rt/inspire_hand/state/r",
        [this](const InspireState& msg, size_t side) {
          writeAngleSlice(msg.angle_act(), kFingerNum, side * kFingerNum, kInspireFullScale, state);
        });
    subscribeSides<InspireCmd>(
        "rt/inspire_hand/ctrl/l", "rt/inspire_hand/ctrl/r",
        [this](const InspireCmd& msg, size_t side) {
          writeAngleSlice(msg.angle_set(), kFingerNum, side * kFingerNum, kInspireFullScale,
                          command);
        });
  }
};

HandStateMonitor::HandStateMonitor(EefType eef, RobotType robot)
    : impl_(std::make_unique<Impl>(eef)) {
  if (eef == EefType::None) {
    return;
  }
  // SDK 在 ChannelFactory 初始化之前创建通道会直接崩溃，这里提前拦下。
  if (!wbc::robot::isDdsInitialized()) {
    WBC_LOG_ERROR(kLogTag, "DDS 未初始化，末端状态监视器未订阅任何话题（请先调用 initializeDds）");
    return;
  }

  switch (eef) {
    case EefType::Dex3:
      impl_->subscribeDex3();
      break;
    case EefType::Dex1:
      if (robot == RobotType::Wbc) {
        impl_->subscribeGripper(false);
      } else {
        impl_->subscribeDex1External();
      }
      break;
    case EefType::Dex1Internal:
      impl_->subscribeGripper(robot != RobotType::Wbc);
      break;
    case EefType::Brainco:
      impl_->subscribeBrainco();
      break;
    case EefType::InspireFtp:
    case EefType::InspireDfx:
      impl_->subscribeInspire();
      break;
    case EefType::InspireH1:
      impl_->subscribeInspireH1();
      break;
    case EefType::None:
      break;
  }
  if (impl_->failed_subscriptions > 0) {
    WBC_LOG_WARN(kLogTag, "末端状态监视器 {} 有 {} 个话题订阅失败，对应数据保持为 0",
                 toString(eef), impl_->failed_subscriptions);
  } else {
    WBC_LOG_INFO(kLogTag, "末端状态监视器已就绪: {}（维度 {}）", toString(eef), dimension(eef));
  }
}

HandStateMonitor::~HandStateMonitor() = default;

int HandStateMonitor::dimension(EefType eef) {
  switch (eef) {
    case EefType::Dex3:
      return 14;  // 左 7 + 右 7
    case EefType::Dex1:
    case EefType::Dex1Internal:
      return 2;
    case EefType::Brainco:
    case EefType::InspireFtp:
    case EefType::InspireDfx:
    case EefType::InspireH1:
      return 12;  // 左 6 + 右 6
    case EefType::None:
      return 0;
  }
  return 0;
}

std::vector<double> HandStateMonitor::state() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->state;
}

std::vector<double> HandStateMonitor::command() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->command;
}

}  // namespace wbc::eef
