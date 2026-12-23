// 职责：机器人状态订阅（运控状态、关节位置、里程计、电池电量、骨盆与躯干 IMU）。
//
// 各路订阅互相独立：各自持有锁与最新值，一路回调出异常或一路订阅失败
// 都不影响其它路。回调只做"加锁、拷贝、返回"，不做任何耗时操作。

#include "robot/robot_state.h"

#include <array>
#include <cstddef>
#include <exception>
#include <mutex>
#include <optional>
#include <utility>

#include <unitree/idl/go2/SportModeState_.hpp>
#include <unitree/idl/hg/BmsState_.hpp>
#include <unitree/idl/hg/IMUState_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/idl/hg/SportModeState_.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

#include "common/logging.h"
#include "robot/dds.h"
#include "robot/lowcmd_crc.h"

namespace wbc::robot {
namespace {

constexpr const char* kLogTag = "robot";
constexpr int64_t kQueueLen = 10;  // 订阅队列长度：回调来不及处理时淘汰最旧的一帧
constexpr size_t kJointCount = 29;
constexpr size_t kOdomDim = 7;

using HgSportState = unitree_hg::msg::dds_::SportModeState_;
using HgLowState = unitree_hg::msg::dds_::LowState_;
using HgBmsState = unitree_hg::msg::dds_::BmsState_;
using HgImu = unitree_hg::msg::dds_::IMUState_;
using GoSportState = unitree_go::msg::dds_::SportModeState_;

// 一路订阅对应的最新值。写入（回调线程）与读取（主循环 / HTTP 线程）通过互斥锁隔离。
template <typename T>
class LatestValue {
 public:
  // 写入新值。首次写入返回 true。
  bool store(const T& value) {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool first = !has_value_;
    value_ = value;
    has_value_ = true;
    return first;
  }

  // 读取最新值。尚未收到数据时返回 false。
  bool load(T& out) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!has_value_) {
      return false;
    }
    out = value_;
    return true;
  }

 private:
  mutable std::mutex mutex_;
  bool has_value_ = false;
  T value_{};
};

// 执行回调主体；任何异常都只记一条 debug 日志，绝不让它冒出订阅线程。
template <typename Fn>
void guardedCallback([[maybe_unused]] const char* topic, Fn&& fn) {
  try {
    fn();
  } catch (const std::exception& e) {
    WBC_LOG_DEBUG(kLogTag, "处理 {} 回调时异常: {}", topic, e.what());
  } catch (...) {
    WBC_LOG_DEBUG(kLogTag, "处理 {} 回调时出现未知异常", topic);
  }
}

}  // namespace

struct RobotStateMonitor::Impl {
  LatestValue<int> fsm_id;
  LatestValue<std::array<double, kJointCount>> joints;
  LatestValue<std::array<double, kOdomDim>> odometry;
  LatestValue<int> battery_soc;
  LatestValue<LowStateSnapshot> low_state;
  LatestValue<ImuSample> pelvis_imu;  // rt/lowstate 的 imu_state
  LatestValue<ImuSample> torso_imu;   // rt/secondary_imu
  uint64_t bad_crc_count = 0;

  unitree::robot::ChannelSubscriber<HgSportState> sport_sub;
  unitree::robot::ChannelSubscriber<HgLowState> low_sub;
  unitree::robot::ChannelSubscriber<GoSportState> odom_sub;
  unitree::robot::ChannelSubscriber<HgBmsState> bms_sub;
  unitree::robot::ChannelSubscriber<HgImu> secondary_imu_sub;

  Impl()
      : sport_sub(kTopicSportModeState),
        low_sub(kTopicLowState),
        odom_sub(kTopicOdomModeState),
        bms_sub(kTopicBmsState),
        secondary_imu_sub(kTopicSecondaryImu) {}

  void start() {
    if (!isDdsInitialized()) {
      WBC_LOG_ERROR(kLogTag, "DDS 未初始化，状态订阅未创建（请先调用 initializeDds）");
      return;
    }
    initSubscriber(sport_sub, kTopicSportModeState, [this](const void* msg) {
      guardedCallback(kTopicSportModeState, [&] { onSportModeState(msg); });
    });
    initSubscriber(low_sub, kTopicLowState, [this](const void* msg) {
      guardedCallback(kTopicLowState, [&] { onLowState(msg); });
    });
    initSubscriber(odom_sub, kTopicOdomModeState, [this](const void* msg) {
      guardedCallback(kTopicOdomModeState, [&] { onOdomModeState(msg); });
    });
    initSubscriber(bms_sub, kTopicBmsState, [this](const void* msg) {
      guardedCallback(kTopicBmsState, [&] { onBmsState(msg); });
    });
    initSubscriber(secondary_imu_sub, kTopicSecondaryImu, [this](const void* msg) {
      guardedCallback(kTopicSecondaryImu, [&] { onSecondaryImu(msg); });
    });
  }

  // 关闭订阅。CloseChannel 会等待该订阅的回调线程退出，之后不会再有回调进入。
  void close() noexcept {
    sport_sub.CloseChannel();
    low_sub.CloseChannel();
    odom_sub.CloseChannel();
    bms_sub.CloseChannel();
    secondary_imu_sub.CloseChannel();
  }

 private:
  template <typename Msg, typename Handler>
  void initSubscriber(unitree::robot::ChannelSubscriber<Msg>& subscriber, const char* topic,
                      Handler handler) {
    try {
      subscriber.InitChannel(handler, kQueueLen);
      WBC_LOG_INFO(kLogTag, "已订阅 {}", topic);
    } catch (const std::exception& e) {
      WBC_LOG_ERROR(kLogTag, "订阅 {} 失败: {}", topic, e.what());
    }
  }

  void onSportModeState(const void* msg) {
    const auto& state = *static_cast<const HgSportState*>(msg);
    if (fsm_id.store(static_cast<int>(state.fsm_id()))) {
      WBC_LOG_INFO(kLogTag, "已收到 {} 数据", kTopicSportModeState);
    }
  }

  void onLowState(const void* msg) {
    const auto& state = *static_cast<const HgLowState*>(msg);
    const auto& motors = state.motor_state();
    std::array<double, kJointCount> q{};
    for (size_t i = 0; i < kJointCount; ++i) {
      q[i] = motors[i].q();
    }
    if (joints.store(q)) {
      WBC_LOG_INFO(kLogTag, "已收到 {} 数据", kTopicLowState);
    }

    // 完整快照只接受 CRC 正确的帧；首次与每 1000 次记一条日志，避免刷屏。
    if (state.crc() != frameCrc(&state, sizeof(HgLowState))) {
      if (bad_crc_count++ % 1000 == 0) {
        WBC_LOG_WARN(kLogTag, "{} 的 CRC 校验失败（累计 {} 次），该帧已丢弃", kTopicLowState,
                     bad_crc_count);
      }
      return;
    }
    LowStateSnapshot snapshot;
    snapshot.mode_machine = static_cast<int>(state.mode_machine());
    for (int i = 0; i < kMotorCount; ++i) {
      const auto& motor = motors[static_cast<size_t>(i)];
      snapshot.q[static_cast<size_t>(i)] = motor.q();
      snapshot.dq[static_cast<size_t>(i)] = motor.dq();
      snapshot.motor_state[static_cast<size_t>(i)] = motor.motorstate();
    }
    snapshot.received_at = std::chrono::steady_clock::now();
    if (pelvis_imu.store(toImuSample(state.imu_state()))) {
      WBC_LOG_INFO(kLogTag, "已收到 {} 中的骨盆 IMU 数据", kTopicLowState);
    }
    if (low_state.store(snapshot)) {
      WBC_LOG_INFO(kLogTag, "已收到 CRC 校验通过的 {} 完整状态（mode_machine {}）", kTopicLowState,
                   snapshot.mode_machine);
    }
  }

  void onOdomModeState(const void* msg) {
    const auto& odom = *static_cast<const GoSportState*>(msg);
    const auto& position = odom.position();
    const auto& quaternion = odom.imu_state().quaternion();
    // 按话题发布的原始顺序放入：位置 3 维在前，四元数 4 维在后，不做重排。
    std::array<double, kOdomDim> value{};
    for (size_t i = 0; i < 3; ++i) {
      value[i] = position[i];
    }
    for (size_t i = 0; i < 4; ++i) {
      value[3 + i] = quaternion[i];
    }
    if (odometry.store(value)) {
      WBC_LOG_INFO(kLogTag, "已收到 {} 数据", kTopicOdomModeState);
    }
  }

  // IMU 状态 → 13 维：四元数 4、陀螺仪 3、加速度计 3、欧拉角 3（保持消息里的顺序）。
  static ImuSample toImuSample(const HgImu& imu) {
    ImuSample sample{};
    for (size_t i = 0; i < 4; ++i) {
      sample[i] = imu.quaternion()[i];
    }
    for (size_t i = 0; i < 3; ++i) {
      sample[4 + i] = imu.gyroscope()[i];
      sample[7 + i] = imu.accelerometer()[i];
      sample[10 + i] = imu.rpy()[i];
    }
    return sample;
  }

  void onSecondaryImu(const void* msg) {
    const auto& imu = *static_cast<const HgImu*>(msg);
    if (torso_imu.store(toImuSample(imu))) {
      WBC_LOG_INFO(kLogTag, "已收到 {}（躯干 IMU）数据", kTopicSecondaryImu);
    }
  }

  void onBmsState(const void* msg) {
    const auto& bms = *static_cast<const HgBmsState*>(msg);
    if (battery_soc.store(static_cast<int>(bms.soc()))) {
      WBC_LOG_INFO(kLogTag, "已收到 {} 数据", kTopicBmsState);
    }
  }
};

RobotStateMonitor::RobotStateMonitor() : impl_(std::make_unique<Impl>()) { impl_->start(); }

RobotStateMonitor::~RobotStateMonitor() { impl_->close(); }

std::optional<int> RobotStateMonitor::fsmId() const {
  int value = 0;
  if (!impl_->fsm_id.load(value)) {
    return std::nullopt;
  }
  return value;
}

bool RobotStateMonitor::jointPositions(std::array<double, 29>& q) const {
  return impl_->joints.load(q);
}

bool RobotStateMonitor::odometry(std::array<double, 7>& position_quaternion) const {
  return impl_->odometry.load(position_quaternion);
}

std::optional<int> RobotStateMonitor::batteryLevel() const {
  int value = 0;
  if (!impl_->battery_soc.load(value)) {
    return std::nullopt;
  }
  return value;
}

bool RobotStateMonitor::lowStateSnapshot(LowStateSnapshot& out) const {
  return impl_->low_state.load(out);
}
bool RobotStateMonitor::pelvisImu(ImuSample& out) const { return impl_->pelvis_imu.load(out); }
bool RobotStateMonitor::torsoImu(ImuSample& out) const { return impl_->torso_imu.load(out); }

}  // namespace wbc::robot
