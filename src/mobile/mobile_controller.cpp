// 职责：G1D / H2D 下半身控制（底盘、升降立柱、腰部俯仰）的 DDS 收发与周期发布。
//
// 线程结构（详见 mobile_controller.h）：
//   - 底盘 / 立柱线程：30 Hz，发布 rt/cmd_hispeed 与 rt/cmd_vel_no_limit；
//   - 腰部俯仰线程：200 Hz，发布 rt/waistpitchcmd；
//   - 订阅回调线程：由 SDK 管理，回调只做"加锁、拷贝、返回"；
//   - 主循环线程：通过原子量写目标，通过短临界区读状态快照。
// 指令发布在锁外进行；锁只保护阶段标志、线程唤醒与状态快照。

#include "mobile/mobile_controller.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <exception>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

#include <unitree/idl/hg/MotorCmd_.hpp>
#include <unitree/idl/hg/MotorState_.hpp>
#include <unitree/idl/ros2/Odometry_.hpp>
#include <unitree/idl/ros2/Point32_.hpp>
#include <unitree/idl/ros2/Twist_.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>

#include "common/logging.h"
#include "robot/dds.h"

namespace wbc::mobile {
namespace {

constexpr const char* kLogTag = "mobile";

// 话题名（与 reference/xr_teleoperate/teleop/robot_control/mobile_control.py 一致）。
constexpr const char* kTopicLiftCmd = "rt/cmd_hispeed";
constexpr const char* kTopicLiftState = "rt/hispeed_state";
constexpr const char* kTopicChassisCmd = "rt/cmd_vel_no_limit";
constexpr const char* kTopicChassisState = "rt/slamware_ros_sdk_server_node/odom";
constexpr const char* kTopicWaistPitchCmd = "rt/waistpitchcmd";
constexpr const char* kTopicWaistPitchState = "rt/waistpitchstate";

// 腰部俯仰关节参数。
constexpr uint8_t kWaistPitchMode = 1;         // FOC，带指令超时保护
// 腰部俯仰电机增益：G1D 与 H2D 共用，用户指定为 kp 1000、kd 40。
constexpr double kWaistPitchKp = 1000.0;
constexpr double kWaistPitchKd = 40.0;
constexpr double kWaistPitchMin = 0.0;         // rad，直立
constexpr double kWaistPitchMax = 2.3562;      // rad，俯身到底
constexpr double kWaistPitchTravelSeconds = 5.0;  // 按住方向键扫完 G1D 整个行程的时间
// 速度按 G1D 的行程取：G1D 约 5 秒扫完整个范围；H2D 的上限 2.0 rad 约 4.2 秒扫完。
constexpr double kWaistPitchSpeed =
    (kWaistPitchMax - kWaistPitchMin) / kWaistPitchTravelSeconds;
constexpr double kWaistPitchLimitTolerance = 0.01;  // rad，实测进入上限这个范围内就算到底
constexpr double kWaistPitchDirectionThreshold = 0.5;  // > 0.5 俯身，< -0.5 抬起
constexpr double kWaistPitchRaiseDirection = -1.0;
constexpr double kWaistPitchHomeTolerance = 0.05;  // rad
constexpr auto kWaistPitchHomeTimeout = std::chrono::seconds(6);
constexpr auto kWaistPitchHomePollInterval = std::chrono::milliseconds(20);
constexpr auto kWaistPitchSettleTime = std::chrono::milliseconds(100);

// stop() 时底盘与立柱连续发送零指令的周期数。
constexpr int kZeroCyclesOnStop = 3;

// 看门狗：主循环超过这么久没有调用任何设置函数，底盘 / 立柱按零指令下发、腰部俯仰停止。
constexpr int64_t kCommandTimeoutNs = 300'000'000;  // 300 ms

constexpr int32_t kQueueLen = 10;  // 订阅队列长度：回调来不及处理时淘汰最旧的一帧
constexpr auto kStatePollInterval = std::chrono::milliseconds(10);
constexpr auto kWriteFailureLogInterval = std::chrono::seconds(1);

using Point32Msg = geometry_msgs::msg::dds_::Point32_;
using TwistMsg = geometry_msgs::msg::dds_::Twist_;
using OdometryMsg = nav_msgs::msg::dds_::Odometry_;
using MotorCmdMsg = unitree_hg::msg::dds_::MotorCmd_;
using MotorStateMsg = unitree_hg::msg::dds_::MotorState_;
using SteadyClock = std::chrono::steady_clock;

// 一路状态对应的最新值。写入（回调线程）与读取（主循环 / 发布线程）通过互斥锁隔离。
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

  // 读取最新值。尚未收到数据时返回 false，out 保持不变。
  bool load(T& out) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!has_value_) {
      return false;
    }
    out = value_;
    return true;
  }

  bool has() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return has_value_;
  }

  void reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    value_ = T{};
    has_value_ = false;
  }

 private:
  mutable std::mutex mutex_;
  bool has_value_ = false;
  T value_{};
};

// 高频调用连续失败时的日志节流：第一次失败记 warn；之后的失败记 debug，
// 且两次输出之间至少间隔 min_interval。只由一个线程使用。
class FailureLog {
 public:
  explicit FailureLog(SteadyClock::duration min_interval) : min_interval_(min_interval) {}

  // 记录一次失败，返回本次是否需要输出日志。
  bool record() {
    ++count_;
    const auto now = SteadyClock::now();
    if (count_ == 1) {
      last_log_ = now;
      return true;
    }
    if (now - last_log_ < min_interval_) {
      return false;
    }
    last_log_ = now;
    return true;
  }

  bool isFirst() const { return count_ == 1; }
  int64_t count() const { return count_; }

 private:
  SteadyClock::duration min_interval_;
  int64_t count_ = 0;
  SteadyClock::time_point last_log_{};
};

SteadyClock::duration periodFromFps(double fps) {
  return std::chrono::duration_cast<SteadyClock::duration>(
      std::chrono::duration<double>(1.0 / fps));
}

// 执行回调主体；任何异常都只记一条 debug 日志，绝不让它冒出订阅线程。
template <typename Fn>
void guardedCallback(const char* topic, Fn&& fn) {
  try {
    fn();
  } catch (const std::exception& e) {
    WBC_LOG_DEBUG(kLogTag, "处理 {} 回调时异常: {}", topic, e.what());
  } catch (...) {
    WBC_LOG_DEBUG(kLogTag, "处理 {} 回调时出现未知异常", topic);
  }
}

}  // namespace

struct MobileController::Impl {
  explicit Impl(const MobileConfig& cfg) : config(cfg) {}

  MobileConfig config;

  // 调用方线程写入、发布线程读取。
  std::atomic<double> lift_speed{0.0};
  std::atomic<double> chassis_vx{0.0};
  std::atomic<double> chassis_vyaw{0.0};
  std::atomic<double> pitch_direction{0.0};
  // 最近一次调用设置函数的时间（纳秒）；0 表示从未调用。看门狗用它判断主循环是否还在更新目标。
  std::atomic<int64_t> last_command_ns{0};
  std::atomic<bool> watchdog_enabled{false};
  std::atomic<bool> abort_requested{false};

  // 腰部俯仰线程写入、调用方读取。
  std::atomic<double> pitch_command{0.0};
  // 腰部俯仰电机最近一帧状态里的 mode / motorstate / 电压（只用于日志诊断）。
  std::atomic<int> pitch_mode{0};
  std::atomic<int> pitch_motor_state{0};
  std::atomic<double> pitch_voltage{0.0};

  // 订阅回调线程写入、其它线程读取。
  LatestValue<std::array<double, 2>> lift_state;     // [高度 m, 速度]
  LatestValue<std::array<double, 2>> chassis_state;  // [x_vel, yaw_vel]
  LatestValue<double> pitch_state;                   // q（rad）

  // 发布通道。构造时只保存话题名，真正的通道在 start() 里创建。
  unitree::robot::ChannelPublisher<Point32Msg> lift_pub{kTopicLiftCmd};
  unitree::robot::ChannelPublisher<TwistMsg> chassis_pub{kTopicChassisCmd};
  unitree::robot::ChannelPublisher<MotorCmdMsg> pitch_pub{kTopicWaistPitchCmd};
  // 订阅通道。直接用 ChannelFactory 创建（而不是 ChannelSubscriber），这样关闭时可以
  // 先在调用线程显式关闭底层的 DataReader，原因见 closeSubscriber()。
  unitree::robot::ChannelPtr<Point32Msg> lift_sub;
  unitree::robot::ChannelPtr<OdometryMsg> chassis_sub;
  unitree::robot::ChannelPtr<MotorStateMsg> pitch_sub;
  bool lift_open = false;     // 立柱的订阅与发布通道是否已创建
  bool chassis_open = false;  // 底盘的订阅与发布通道是否已创建
  bool pitch_open = false;    // 腰部俯仰的订阅与发布通道是否已创建

  std::mutex lifecycle_mutex;  // 串行化 start() 与 stop()
  std::mutex mutex;            // 保护下面的阶段与唤醒标志
  std::condition_variable cv;
  enum class Phase { Stopped, Running, Stopping };
  Phase phase = Phase::Stopped;
  bool chassis_stop = false;  // 底盘 / 立柱线程退出
  bool pitch_stop = false;    // 腰部俯仰线程退出
  int zero_cycles_left = 0;   // 底盘 / 立柱线程退出前还要发的零指令次数

  std::thread chassis_thread;
  std::thread pitch_thread;

  // ---------------------------------------------------------------------
  // 通道
  // ---------------------------------------------------------------------

  template <typename Msg, typename Handler>
  unitree::robot::ChannelPtr<Msg> createSubscriber(const char* topic, Handler handler) {
    try {
      return unitree::robot::ChannelFactory::Instance()->CreateRecvChannel<Msg>(
          topic, std::move(handler), kQueueLen);
    } catch (const std::exception& e) {
      throw std::runtime_error(std::string("订阅 ") + topic + " 失败: " + e.what());
    } catch (...) {
      throw std::runtime_error(std::string("订阅 ") + topic + " 失败: 未知异常");
    }
  }

  template <typename Msg>
  void initPublisher(unitree::robot::ChannelPublisher<Msg>& publisher, const char* topic) {
    try {
      publisher.InitChannel();
    } catch (const std::exception& e) {
      throw std::runtime_error(std::string("创建 ") + topic + " 发布通道失败: " + e.what());
    } catch (...) {
      throw std::runtime_error(std::string("创建 ") + topic + " 发布通道失败: 未知异常");
    }
  }

  // 创建全部已启用的订阅与发布通道。任一失败时抛 std::runtime_error，由 start() 捕获。
  void openChannels() {
    lift_sub = createSubscriber<Point32Msg>(kTopicLiftState, [this](const void* msg) {
      guardedCallback(kTopicLiftState, [&] { onLiftState(msg); });
    });
    lift_open = true;
    initPublisher(lift_pub, kTopicLiftCmd);

    if (config.chassis) {
      chassis_sub = createSubscriber<OdometryMsg>(kTopicChassisState, [this](const void* msg) {
        guardedCallback(kTopicChassisState, [&] { onChassisState(msg); });
      });
      chassis_open = true;
      initPublisher(chassis_pub, kTopicChassisCmd);
    }

    if (config.waist_pitch) {
      pitch_sub = createSubscriber<MotorStateMsg>(kTopicWaistPitchState, [this](const void* msg) {
        guardedCallback(kTopicWaistPitchState, [&] { onPitchState(msg); });
      });
      pitch_open = true;
      initPublisher(pitch_pub, kTopicWaistPitchCmd);
    }
  }

  // 关闭全部已创建的通道。返回后不会再有订阅回调进入。
  void closeChannels() noexcept {
    if (lift_open) {
      closeOne(lift_sub, lift_pub, kTopicLiftState);
      lift_open = false;
    }
    if (chassis_open) {
      closeOne(chassis_sub, chassis_pub, kTopicChassisState);
      chassis_open = false;
    }
    if (pitch_open) {
      closeOne(pitch_sub, pitch_pub, kTopicWaistPitchState);
      pitch_open = false;
    }
  }

  template <typename SubMsg, typename PubMsg>
  void closeOne(unitree::robot::ChannelPtr<SubMsg>& subscriber,
                unitree::robot::ChannelPublisher<PubMsg>& publisher, const char* topic) noexcept {
    closeSubscriber(subscriber, topic);
    try {
      publisher.CloseChannel();
    } catch (...) {
    }
  }

  // 关闭一路订阅通道。
  //
  // 数据持续到达时不能直接释放通道：SDK 的 DdsReader 析构只是把底层 DataReader 的句柄
  // 置空；如果此刻 DDS 的回调线程正在执行回调，最后一个引用就会由回调线程释放，
  // 析构发生在回调线程上，cyclonedds-cxx 的 EntityDelegate::prevent_callbacks() 会因此
  // 触发断言（关闭了断言的库则死锁）。压测（1 kHz 发布、反复开关订阅）下
  // ChannelSubscriber::CloseChannel() 大约每 100 次关闭中止一次。
  // 在调用线程显式 close() 则没有这个问题：它会等正在执行的回调结束，并保证之后不再有
  // 回调，随后的析构就不会发生在回调线程上。释放通道时 SDK 的监听器析构还会等它自己的
  // 队列线程退出，因此本函数返回后不会再有回调进入。
  template <typename Msg>
  void closeSubscriber(unitree::robot::ChannelPtr<Msg>& channel, const char* topic) noexcept {
    if (!channel) {
      return;
    }
    try {
      // GetNative() 返回 const 引用，而这一版 ddscxx 的 close() 不是 const 成员；
      // 底层对象本身不是 const，去掉 const 是安全的。
      const_cast<dds::sub::DataReader<Msg>&>(channel->GetReader()->GetNative()).close();
    } catch (const std::exception& e) {
      WBC_LOG_WARN(kLogTag, "关闭 {} 的订阅时异常: {}", topic, e.what());
    } catch (...) {
      WBC_LOG_WARN(kLogTag, "关闭 {} 的订阅时出现未知异常", topic);
    }
    channel.reset();
  }

  // ---------------------------------------------------------------------
  // 订阅回调：只做"加锁、拷贝、返回"
  // ---------------------------------------------------------------------

  void onLiftState(const void* msg) {
    const auto& state = *static_cast<const Point32Msg*>(msg);
    const std::array<double, 2> value{static_cast<double>(state.y()),
                                      static_cast<double>(state.z())};
    if (lift_state.store(value)) {
      WBC_LOG_INFO(kLogTag, "已收到 {} 数据", kTopicLiftState);
    }
  }

  void onChassisState(const void* msg) {
    const auto& twist = static_cast<const OdometryMsg*>(msg)->twist().twist();
    const std::array<double, 2> value{static_cast<double>(twist.linear().x()),
                                      static_cast<double>(twist.angular().z())};
    if (chassis_state.store(value)) {
      WBC_LOG_INFO(kLogTag, "已收到 {} 数据", kTopicChassisState);
    }
  }

  void onPitchState(const void* msg) {
    const auto& state = *static_cast<const MotorStateMsg*>(msg);
    const double q = static_cast<double>(state.q());
    if (std::isfinite(q)) {
      pitch_mode.store(state.mode());
      pitch_motor_state.store(state.motorstate());
      pitch_voltage.store(state.vol());
    }
    if (!std::isfinite(q)) {
      // 关节角含 NaN / Inf 时丢弃这一帧：一旦写进指令，积分项会一直是 NaN。
      WBC_LOG_DEBUG(kLogTag, "{} 的 q 不是有限值，已丢弃该帧", kTopicWaistPitchState);
      return;
    }
    if (pitch_state.store(q)) {
      WBC_LOG_INFO(kLogTag, "已收到 {} 数据（电机 mode {}，state {}，电压 {:.1f} V，q {:.4f} rad）",
                   kTopicWaistPitchState, state.mode(), state.motorstate(), state.vol(), q);
      if (state.vol() < 1.0) {
        // 其它电机正常时母线电压约 47.5 V；没有电压说明电机没有上电或被禁用，指令不会生效。
        WBC_LOG_WARN(kLogTag,
                     "腰部俯仰电机没有母线电压（mode {}，state {}，电压 {:.1f} V）："
                     "电机不会响应指令，请检查机器人侧",
                     state.mode(), state.motorstate(), state.vol());
      }
    }
  }

  // ---------------------------------------------------------------------
  // 发布
  // ---------------------------------------------------------------------

  // 发送一条立柱指令（只写 z）。返回是否成功。
  bool writeLift(double z, FailureLog& failures) {
    Point32Msg msg;  // x、y 保持 0
    msg.z(static_cast<float>(z));
    return write(lift_pub, msg, kTopicLiftCmd, failures);
  }

  // 发送一条底盘速度指令（只写 linear.x 与 angular.z）。返回是否成功。
  bool writeChassis(double vx, double vyaw, FailureLog& failures) {
    TwistMsg msg;
    msg.linear().x(vx);
    msg.angular().z(vyaw);
    return write(chassis_pub, msg, kTopicChassisCmd, failures);
  }

  template <typename Msg>
  bool write(unitree::robot::ChannelPublisher<Msg>& publisher, const Msg& msg,
             const char* topic, FailureLog& failures) {
    bool ok = false;
    try {
      ok = publisher.Write(msg);
    } catch (...) {
      ok = false;
    }
    if (!ok && failures.record()) {
      if (failures.isFirst()) {
        WBC_LOG_WARN(kLogTag, "发布 {} 失败", topic);
      } else {
        WBC_LOG_DEBUG(kLogTag, "发布 {} 再次失败（累计 {} 次）", topic, failures.count());
      }
    }
    return ok;
  }

  // 重力前馈（N·m）。回调为空、抛异常或返回非有限值时按 0 处理。
  double waistPitchTauFf(FailureLog& failures) {
    if (!config.waist_pitch_tau_ff) {
      return 0.0;
    }
    double tau = 0.0;
    bool ok = true;
    try {
      tau = config.waist_pitch_tau_ff();
    } catch (const std::exception& e) {
      WBC_LOG_DEBUG(kLogTag, "腰部俯仰重力前馈回调异常: {}", e.what());
      ok = false;
    } catch (...) {
      WBC_LOG_DEBUG(kLogTag, "腰部俯仰重力前馈回调出现未知异常");
      ok = false;
    }
    if (!std::isfinite(tau)) {
      tau = 0.0;
      ok = false;
    }
    if (!ok && failures.record()) {
      WBC_LOG_WARN(kLogTag, "腰部俯仰重力前馈不可用（回调异常或返回非有限值），本次按 0 处理"
                            "（累计 {} 次）",
                   failures.count());
    }
    return tau;
  }

  // ---------------------------------------------------------------------
  // 线程
  // ---------------------------------------------------------------------

  void runChassisLift() {
    try {
      chassisLiftLoop();
    } catch (const std::exception& e) {
      WBC_LOG_ERROR(kLogTag, "底盘 / 立柱发布线程异常退出: {}", e.what());
    } catch (...) {
      WBC_LOG_ERROR(kLogTag, "底盘 / 立柱发布线程异常退出（未知异常）");
    }
  }

  void runWaistPitch(double initial_q) {
    try {
      waistPitchLoop(initial_q);
    } catch (const std::exception& e) {
      WBC_LOG_ERROR(kLogTag, "腰部俯仰发布线程异常退出: {}", e.what());
    } catch (...) {
      WBC_LOG_ERROR(kLogTag, "腰部俯仰发布线程异常退出（未知异常）");
    }
  }

  // 底盘 / 立柱发布线程：固定节拍，每个周期发一条立柱指令和一条底盘速度指令。
  void chassisLiftLoop() {
    const auto period = periodFromFps(config.publish_fps);
    FailureLog write_failures{kWriteFailureLogInterval};
    auto next = SteadyClock::now();
    while (true) {
      double lift = 0.0;
      double vx = 0.0;
      double vyaw = 0.0;
      bool last_zero_cycle = false;
      {
        // 目标与阶段一起读：stop() 在同一把锁里把目标清零并进入 Stopping，
        // 因此每个周期要么整条是旧指令，要么整条是零指令。
        std::lock_guard<std::mutex> lock(mutex);
        lift = lift_speed.load();
        vx = chassis_vx.load();
        vyaw = chassis_vyaw.load();
        if (phase == Phase::Stopping) {
          last_zero_cycle = (--zero_cycles_left <= 0);
        }
      }

      if (commandStale()) {
        // 主循环卡顿或已停止更新：按零指令下发，底盘不会一直按最后的指令运动。
        lift = 0.0;
        vx = 0.0;
        vyaw = 0.0;
      }

      writeLift(lift, write_failures);
      if (config.chassis) {
        writeChassis(vx, vyaw, write_failures);
      }

      if (last_zero_cycle) {
        WBC_LOG_DEBUG(kLogTag, "已发送 {} 个周期的零指令，底盘 / 立柱线程退出",
                      kZeroCyclesOnStop);
        return;
      }

      std::unique_lock<std::mutex> lock(mutex);
      next += period;
      const auto now = SteadyClock::now();
      if (next + period < now) {
        next = now;  // 落后超过一个周期：从现在重新起算，不追赶
      }
      if (cv.wait_until(lock, next, [this] { return chassis_stop; })) {
        return;
      }
    }
  }

  // 腰部俯仰发布线程：固定节拍，积分目标角度并做"领先量"限幅后发布。
  void waistPitchLoop(double initial_q) {
    const auto period = periodFromFps(config.waist_pitch_fps);
    const double max_dt = 5.0 / config.waist_pitch_fps;
    FailureLog write_failures{kWriteFailureLogInterval};
    FailureLog ff_failures{kWriteFailureLogInterval};
    double q_cmd = initial_q;    // 上一次发出的指令，下一次积分的起点
    double measured = initial_q; // 最近一次实测角度
    auto last_debug_log = SteadyClock::time_point{};
    auto last = SteadyClock::now();
    auto next = last;
    while (true) {
      const auto start = SteadyClock::now();
      // 限制 dt，调度卡顿一次也不会积分出很大的跳变。
      const double dt =
          std::clamp(std::chrono::duration<double>(start - last).count(), 0.0, max_dt);
      last = start;

      double direction = pitch_direction.load();
      if (commandStale()) {
        direction = 0.0;  // 主循环卡顿或已停止更新：腰部俯仰保持不动
      }
      pitch_state.load(measured);  // 理论上 start() 之后一直有数据；没有时保持上一次的值

      double velocity = 0.0;
      if (direction > kWaistPitchDirectionThreshold) {
        velocity = kWaistPitchSpeed;
      } else if (direction < -kWaistPitchDirectionThreshold) {
        velocity = -kWaistPitchSpeed;
      }

      // 指令最多领先实测 lead：腰部俯仰不做重力补偿，躯干靠位置误差产生的力矩（kp × 误差）撑住，
      const double lead = config.waist_pitch_lead;
      double q_target = q_cmd + velocity * dt;
      if (velocity > 0.0) {
        q_target = std::min(q_target, config.waist_pitch_max + lead);
        if (measured >= config.waist_pitch_max - kWaistPitchLimitTolerance) {
          q_target = std::min(q_target, q_cmd);
        }
      } else {
        q_target = std::max(q_target, kWaistPitchMin);
      }
      q_cmd = std::clamp(q_target, measured - lead, measured + lead);
      if (direction != 0.0 && start - last_debug_log >= std::chrono::seconds(1)) {
        last_debug_log = start;
        if (pitch_voltage.load() < 1.0) {
          WBC_LOG_WARN(kLogTag,
                       "腰部俯仰：方向 {:.0f}，指令 q {:.4f}，实测 q {:.4f}，但电机没有母线电压"
                       "（mode {}，state {}），电机不会动作，请检查机器人侧",
                       direction, q_cmd, measured, pitch_mode.load(), pitch_motor_state.load());
        } else {
          WBC_LOG_DEBUG(kLogTag, "腰部俯仰：方向 {:.0f}，实测 q {:.4f}，指令 q {:.4f}，电机 mode {} state {} 电压 {:.1f} V",
                        direction, measured, q_cmd, pitch_mode.load(), pitch_motor_state.load(),
                        pitch_voltage.load());
        }
      }

      MotorCmdMsg msg;
      msg.mode(kWaistPitchMode);
      msg.q(static_cast<float>(q_cmd));
      msg.dq(0.0f);
      msg.tau(static_cast<float>(waistPitchTauFf(ff_failures)));
      msg.kp(static_cast<float>(kWaistPitchKp));
      msg.kd(static_cast<float>(kWaistPitchKd));
      write(pitch_pub, msg, kTopicWaistPitchCmd, write_failures);
      pitch_command.store(q_cmd);

      std::unique_lock<std::mutex> lock(mutex);
      next += period;
      const auto now = SteadyClock::now();
      if (next + period < now) {
        next = now;  // 落后超过一个周期：从现在重新起算，不追赶
      }
      if (cv.wait_until(lock, next, [this] { return pitch_stop; })) {
        return;
      }
    }
  }

  // ---------------------------------------------------------------------
  // 启动 / 停止
  // ---------------------------------------------------------------------

  void touchCommands() {
    last_command_ns.store(
        std::chrono::duration_cast<std::chrono::nanoseconds>(SteadyClock::now().time_since_epoch())
            .count());
  }

  // 主循环是否已经超过 kCommandTimeout 没有更新目标。
  bool commandStale() const {
    if (!watchdog_enabled.load()) {
      return false;
    }
    const int64_t now =
        std::chrono::duration_cast<std::chrono::nanoseconds>(SteadyClock::now().time_since_epoch())
            .count();
    const int64_t last = last_command_ns.load();
    return last == 0 || now - last > kCommandTimeoutNs;
  }

  bool configValid() const {
    if (!std::isfinite(config.publish_fps) || config.publish_fps <= 0.0) {
      WBC_LOG_ERROR(kLogTag, "publish_fps 必须是正的有限值，当前为 {}", config.publish_fps);
      return false;
    }
    if (config.waist_pitch &&
        (!std::isfinite(config.waist_pitch_fps) || config.waist_pitch_fps <= 0.0)) {
      WBC_LOG_ERROR(kLogTag, "waist_pitch_fps 必须是正的有限值，当前为 {}",
                    config.waist_pitch_fps);
      return false;
    }
    if (config.waist_pitch &&
        (!std::isfinite(config.waist_pitch_lead) || config.waist_pitch_lead <= 0.0)) {
      WBC_LOG_ERROR(kLogTag, "waist_pitch_lead 必须是正的有限值，当前为 {}",
                    config.waist_pitch_lead);
      return false;
    }
    if (config.state_timeout_ms < 0) {
      WBC_LOG_ERROR(kLogTag, "state_timeout_ms 不能为负，当前为 {}", config.state_timeout_ms);
      return false;
    }
    if (config.waist_pitch &&
        (!std::isfinite(config.waist_pitch_max) || config.waist_pitch_max <= 0.0)) {
      WBC_LOG_ERROR(kLogTag, "waist_pitch_max 必须是正的有限值，当前为 {}", config.waist_pitch_max);
      return false;
    }
    return true;
  }

  // 等待每个已启用状态话题的首帧，最多 state_timeout_ms。
  bool waitForStates() {
    WBC_LOG_INFO(kLogTag, "等待状态话题首帧（最多 {} ms）...", config.state_timeout_ms);
    const auto deadline =
        SteadyClock::now() + std::chrono::milliseconds(config.state_timeout_ms);
    while (true) {
      const bool lift_ready = lift_state.has();
      const bool chassis_ready = !config.chassis || chassis_state.has();
      const bool pitch_ready = !config.waist_pitch || pitch_state.has();
      if (lift_ready && chassis_ready && pitch_ready) {
        WBC_LOG_INFO(kLogTag, "状态话题首帧已就绪（升降立柱 {}，底盘 {}，腰部俯仰 {}）",
                     lift_ready ? "有" : "未启用", chassis_ready ? "有" : "未启用",
                     pitch_ready ? "有" : "未启用");
        return true;
      }
      if (SteadyClock::now() >= deadline) {
        WBC_LOG_ERROR(kLogTag,
                      "等待状态话题首帧超时（{} ms）：升降立柱 {}，底盘 {}，腰部俯仰 {}",
                      config.state_timeout_ms, lift_ready ? "已就绪" : "无数据",
                      config.chassis ? (chassis_ready ? "已就绪" : "无数据") : "未启用",
                      config.waist_pitch ? (pitch_ready ? "已就绪" : "无数据") : "未启用");
        return false;
      }
      std::this_thread::sleep_for(kStatePollInterval);
    }
  }

  // start() 的主体。失败时返回 false 或抛异常，由 start() 统一清理。
  bool startImpl() {
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (phase == Phase::Running) {
        WBC_LOG_WARN(kLogTag, "下半身控制已在运行，忽略重复的 start()");
        return true;
      }
    }
    if (!wbc::robot::isDdsInitialized()) {
      WBC_LOG_ERROR(kLogTag, "DDS 未初始化，下半身控制未启动（请先调用 initializeDds）");
      return false;
    }
    if (!configValid()) {
      return false;
    }

    // 每次启动都从干净的状态开始：目标清零，并重新等待状态首帧。
    lift_speed.store(0.0);
    chassis_vx.store(0.0);
    chassis_vyaw.store(0.0);
    pitch_direction.store(0.0);
    pitch_command.store(0.0);
    lift_state.reset();
    chassis_state.reset();
    pitch_state.reset();

    openChannels();
    if (!waitForStates()) {
      return false;
    }

    double initial_q = 0.0;
    if (config.waist_pitch) {
      pitch_state.load(initial_q);
      WBC_LOG_INFO(kLogTag, "当前腰部俯仰角 q: {:.4f} rad", initial_q);
    }

    {
      std::lock_guard<std::mutex> lock(mutex);
      chassis_stop = false;
      pitch_stop = false;
      zero_cycles_left = 0;
      phase = Phase::Running;
    }
    if (config.waist_pitch) {
      pitch_thread = std::thread([this, initial_q] { runWaistPitch(initial_q); });
    }
    chassis_thread = std::thread([this] { runChassisLift(); });

    last_command_ns.store(0);
    abort_requested.store(false);
    watchdog_enabled.store(true);
    WBC_LOG_INFO(kLogTag,
                 "下半身控制已启动：底盘 {}，腰部俯仰 {}，发布频率 {} Hz / {} Hz",
                 config.chassis ? "启用" : "未启用", config.waist_pitch ? "启用" : "未启用",
                 config.publish_fps, config.waist_pitch_fps);
    return true;
  }

  // 腰部俯仰回零：抬起直到 |q| 小于容差（最多 6 s），然后释放方向并留 0.1 s
  // 让线程发出稳定后的指令。
  void waistPitchGoHome() {
    WBC_LOG_INFO(kLogTag, "腰部俯仰回零开始...");
    pitch_direction.store(kWaistPitchRaiseDirection);
    const auto deadline = SteadyClock::now() + kWaistPitchHomeTimeout;
    bool reached = false;
    double q = 0.0;
    while (!abort_requested.load() && SteadyClock::now() < deadline) {
      if (pitch_state.load(q) && std::fabs(q - kWaistPitchMin) < kWaistPitchHomeTolerance) {
        reached = true;
        break;
      }
      std::this_thread::sleep_for(kWaistPitchHomePollInterval);
    }
    if (reached) {
      WBC_LOG_INFO(kLogTag, "腰部俯仰已回到零位（q = {:.4f} rad）", q);
    } else if (abort_requested.load()) {
      pitch_state.load(q);
      WBC_LOG_WARN(kLogTag, "收到强制收尾请求，腰部俯仰停在 {:.4f} rad", q);
    } else {
      pitch_state.load(q);
      WBC_LOG_WARN(kLogTag, "腰部俯仰在 {} s 内未回到零位，停在 {:.4f} rad",
                   kWaistPitchHomeTimeout.count(), q);
    }
    pitch_direction.store(0.0);
    std::this_thread::sleep_for(kWaistPitchSettleTime);
  }

  // stop() 的主体。
  void stopImpl() {
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (phase != Phase::Running) {
        return;
      }
      phase = Phase::Stopping;
      watchdog_enabled.store(false);  // 收尾（含腰部俯仰回零）期间不看门狗
      // 底盘与立柱立即改发零指令；线程再发 kZeroCyclesOnStop 个周期后自行退出。
      lift_speed.store(0.0);
      chassis_vx.store(0.0);
      chassis_vyaw.store(0.0);
      zero_cycles_left = kZeroCyclesOnStop;
    }

    if (config.waist_pitch) {
      if (config.return_waist_pitch_on_stop) {
        waistPitchGoHome();
      } else {
        // 不回零：只释放方向，同样留 0.1 s 让线程发出稳定后的指令。
        pitch_direction.store(0.0);
        std::this_thread::sleep_for(kWaistPitchSettleTime);
      }
      {
        std::lock_guard<std::mutex> lock(mutex);
        pitch_stop = true;
      }
      cv.notify_all();
    }

    joinThreads();
    closeChannels();
    {
      std::lock_guard<std::mutex> lock(mutex);
      phase = Phase::Stopped;
    }
    WBC_LOG_INFO(kLogTag, "下半身控制已停止");
  }

  void joinThreads() noexcept {
    try {
      if (chassis_thread.joinable()) {
        chassis_thread.join();
      }
      if (pitch_thread.joinable()) {
        pitch_thread.join();
      }
    } catch (const std::exception& e) {
      WBC_LOG_ERROR(kLogTag, "等待发布线程退出时异常: {}", e.what());
    } catch (...) {
      WBC_LOG_ERROR(kLogTag, "等待发布线程退出时出现未知异常");
    }
  }

  // 兜底清理：无论启动或停止走到哪一步出错，都把线程停掉、通道关掉。不抛异常。
  void forceStop() noexcept {
    {
      std::lock_guard<std::mutex> lock(mutex);
      chassis_stop = true;
      pitch_stop = true;
    }
    cv.notify_all();
    joinThreads();
    closeChannels();
    {
      std::lock_guard<std::mutex> lock(mutex);
      phase = Phase::Stopped;
    }
  }
};

MobileController::MobileController(const MobileConfig& config)
    : impl_(std::make_unique<Impl>(config)) {}

MobileController::~MobileController() { stop(); }

bool MobileController::start() {
  std::lock_guard<std::mutex> lifecycle(impl_->lifecycle_mutex);
  try {
    if (impl_->startImpl()) {
      return true;
    }
  } catch (const std::exception& e) {
    WBC_LOG_ERROR(kLogTag, "下半身控制启动失败: {}", e.what());
  } catch (...) {
    WBC_LOG_ERROR(kLogTag, "下半身控制启动失败（未知异常）");
  }
  impl_->forceStop();
  return false;
}

void MobileController::stop() {
  std::lock_guard<std::mutex> lifecycle(impl_->lifecycle_mutex);
  try {
    impl_->stopImpl();
  } catch (const std::exception& e) {
    WBC_LOG_ERROR(kLogTag, "下半身控制停止时异常: {}", e.what());
    impl_->forceStop();
  } catch (...) {
    WBC_LOG_ERROR(kLogTag, "下半身控制停止时出现未知异常");
    impl_->forceStop();
  }
}

bool MobileController::running() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->phase == Impl::Phase::Running;
}

void MobileController::requestAbort() { impl_->abort_requested.store(true); }

void MobileController::setLiftSpeed(double speed) {
  if (!std::isfinite(speed)) {
    speed = 0.0;
  }
  impl_->lift_speed.store(std::clamp(speed, -1.0, 1.0));
  impl_->touchCommands();
}

void MobileController::setChassisVelocity(double vx, double vyaw) {
  if (!std::isfinite(vx)) {
    vx = 0.0;
  }
  if (!std::isfinite(vyaw)) {
    vyaw = 0.0;
  }
  impl_->chassis_vx.store(vx);
  impl_->chassis_vyaw.store(vyaw);
  impl_->touchCommands();
}

void MobileController::setWaistPitchDirection(double direction) {
  if (!std::isfinite(direction)) {
    direction = 0.0;
  }
  impl_->pitch_direction.store(direction);
  impl_->touchCommands();
}

bool MobileController::hasLiftState() const { return impl_->lift_state.has(); }

double MobileController::liftHeight() const {
  std::array<double, 2> value{};
  impl_->lift_state.load(value);
  return value[0];
}

double MobileController::liftVelocity() const {
  std::array<double, 2> value{};
  impl_->lift_state.load(value);
  return value[1];
}

bool MobileController::hasChassisState() const { return impl_->chassis_state.has(); }

std::array<double, 2> MobileController::chassisVelocity() const {
  std::array<double, 2> value{};
  impl_->chassis_state.load(value);
  return value;
}

bool MobileController::hasWaistPitchState() const { return impl_->pitch_state.has(); }

double MobileController::waistPitchQ() const {
  double value = 0.0;
  impl_->pitch_state.load(value);
  return value;
}

double MobileController::waistPitchCommand() const { return impl_->pitch_command.load(); }

}  // namespace wbc::mobile
