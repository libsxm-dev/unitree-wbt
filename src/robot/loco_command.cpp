// 职责：运控客户端（LocoClient）的异步封装。
//
// LocoClient 的每次调用都是同步阻塞的（无机器人时约 1.5 秒），不能放在 50 Hz 主循环里。
// 这里用一个独立线程独占客户端：调用方只记录"想做什么"，线程按 20 ms 的节拍去执行。

#include "robot/loco_command.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <exception>
#include <mutex>
#include <optional>
#include <thread>
#include <utility>

#include <unitree/robot/g1/loco/g1_loco_client.hpp>

#include "common/logging.h"
#include "robot/dds.h"

namespace wbc::robot {
namespace {

constexpr const char* kLogTag = "robot";
constexpr auto kVelocityPeriod = std::chrono::milliseconds(20);  // 速度下发周期：50 Hz
constexpr float kClientTimeoutSeconds = 1.0f;
constexpr auto kVelocityFailureLogInterval = std::chrono::seconds(1);

using LocoClient = unitree::robot::g1::LocoClient;
using SteadyClock = std::chrono::steady_clock;

// 同一类调用连续失败时的日志节流：第一次失败必须记 warn；之后的失败记 debug，
// 且两次输出之间至少间隔 min_interval（传 0 表示每次都记）。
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
  void reset() { count_ = 0; }

 private:
  SteadyClock::duration min_interval_;
  int64_t count_ = 0;
  SteadyClock::time_point last_log_{};
};

}  // namespace

struct LocoCommandWorker::Impl {
  // 以下状态由调用方线程写入、工作线程读取。
  std::mutex mutex;
  std::condition_variable cv;
  // Stopping 期间线程仍在退出：此时既不接受新的 start()，也不再接收新请求。
  enum class State { Stopped, Running, Stopping };
  State state = State::Stopped;
  bool stop_requested = false;
  std::optional<int> pending_fsm;      // 最新一次状态切换请求（多次请求取最后一次）
  uint64_t pending_fsm_request_id = 0; // pending_fsm 对应的请求序号
  uint64_t switch_request_seq = 0;     // requestFsmSwitch() 的递增序号（0 保留为"无效"）
  std::optional<FsmSwitchResult> last_switch_result;  // 工作线程写入、调用方读取
  bool velocity_active = false;        // 是否周期下发速度
  bool zero_velocity_pending = false;  // stopVelocity() 请求的一次性零速度
  double vx = 0.0;
  double vy = 0.0;
  double vyaw = 0.0;
  bool bad_velocity_warned = false;

  std::thread thread;
  std::unique_ptr<LocoClient> client;  // 只由工作线程使用

  // 以下状态只属于工作线程。
  FailureLog fsm_failures{SteadyClock::duration::zero()};
  FailureLog velocity_failures{kVelocityFailureLogInterval};
  SteadyClock::time_point next_tick{};

  void run() {
    try {
      loop();
    } catch (const std::exception& e) {
      WBC_LOG_ERROR(kLogTag, "运控工作线程异常退出: {}", e.what());
    } catch (...) {
      WBC_LOG_ERROR(kLogTag, "运控工作线程异常退出（未知异常）");
    }
  }

 private:
  bool stopRequested() {
    std::lock_guard<std::mutex> lock(mutex);
    return stop_requested;
  }

  void loop() {
    while (true) {
      std::optional<int> fsm;
      uint64_t fsm_request_id = 0;
      bool send_zero = false;
      bool send_velocity = false;
      double vx = 0.0;
      double vy = 0.0;
      double vyaw = 0.0;
      {
        // 没有任务时在这里阻塞等待，不忙等；stop() 会唤醒它。
        std::unique_lock<std::mutex> lock(mutex);
        cv.wait(lock, [this] {
          return stop_requested || pending_fsm.has_value() || zero_velocity_pending ||
                 velocity_active;
        });
        if (stop_requested) {
          return;
        }
        if (pending_fsm.has_value()) {
          fsm = pending_fsm;
          fsm_request_id = pending_fsm_request_id;
          pending_fsm.reset();
        }
        send_zero = zero_velocity_pending;
        zero_velocity_pending = false;
        send_velocity = velocity_active;
        vx = this->vx;
        vy = this->vy;
        vyaw = this->vyaw;
      }

      // 耗时调用都在锁外执行；每次调用前重新检查停止标志，
      // 这样 stop() 最多只等正在执行的那一次调用返回。
      if (fsm.has_value() && !stopRequested()) {
        switchFsm(*fsm, fsm_request_id);
      }
      if (send_zero && !stopRequested()) {
        sendVelocity(0.0, 0.0, 0.0);
      }
      if (send_velocity && !stopRequested()) {
        sendVelocity(vx, vy, vyaw);
      }

      std::unique_lock<std::mutex> lock(mutex);
      if (!velocity_active) {
        continue;  // 没有周期任务：回到 cv.wait
      }
      // 固定节拍：上一个节拍加 20 ms；落后太多（调用超时）时从现在重新起算，不追赶。
      const auto now = SteadyClock::now();
      if (next_tick + kVelocityPeriod < now) {
        next_tick = now;
      }
      next_tick += kVelocityPeriod;
      cv.wait_until(lock, next_tick, [this] { return stop_requested; });
    }
  }

  void switchFsm(int fsm_id, uint64_t request_id) {
    int ret = 0;
    try {
      ret = client->SetFsmId(fsm_id);
    } catch (const std::exception& e) {
      WBC_LOG_ERROR(kLogTag, "切换运控状态到 {} 时异常: {}", fsm_id, e.what());
      recordSwitchResult(request_id, fsm_id, 0, false);
      return;
    }
    recordSwitchResult(request_id, fsm_id, ret, true);
    if (ret != 0) {
      reportFsmFailure(fsm_id, ret);
      return;
    }
    if (fsm_failures.count() > 0) {
      WBC_LOG_INFO(kLogTag, "运控状态切换恢复正常");
    }
    fsm_failures.reset();
    WBC_LOG_INFO(kLogTag, "运控状态已切换为 {}", fsm_id);
  }

  // 记录最近一次切换的结果，供调用方（退出流程）判断请求是否被机器人接受。
  void recordSwitchResult(uint64_t request_id, int fsm_id, int code, bool called) {
    std::lock_guard<std::mutex> lock(mutex);
    last_switch_result = FsmSwitchResult{request_id, fsm_id, code, called};
  }

  void sendVelocity(double vx, double vy, double vyaw) {
    int ret = 0;
    try {
      ret = client->Move(static_cast<float>(vx), static_cast<float>(vy),
                         static_cast<float>(vyaw));
    } catch (const std::exception& e) {
      WBC_LOG_ERROR(kLogTag, "下发速度时异常: {}", e.what());
      return;
    }
    if (ret != 0) {
      reportVelocityFailure(ret);
      return;
    }
    if (velocity_failures.count() > 0) {
      WBC_LOG_INFO(kLogTag, "速度下发恢复正常");
    }
    velocity_failures.reset();
  }

  // 状态切换失败：第一次 warn，之后每次都记 debug。
  void reportFsmFailure(int fsm_id, int ret) {
    if (!fsm_failures.record()) {
      return;
    }
    if (fsm_failures.isFirst()) {
      WBC_LOG_WARN(kLogTag, "切换运控状态到 {} 失败，返回码 {}", fsm_id, ret);
    } else {
      WBC_LOG_DEBUG(kLogTag, "切换运控状态到 {} 再次失败，返回码 {}（累计 {} 次）", fsm_id, ret,
                    fsm_failures.count());
    }
  }

  // 速度下发失败：第一次 warn，之后记 debug 并按时间限频（速度是 50 Hz 的高频调用）。
  void reportVelocityFailure(int ret) {
    if (!velocity_failures.record()) {
      return;
    }
    if (velocity_failures.isFirst()) {
      WBC_LOG_WARN(kLogTag, "下发速度失败，返回码 {}", ret);
    } else {
      WBC_LOG_DEBUG(kLogTag, "下发速度再次失败，返回码 {}（累计 {} 次）", ret,
                    velocity_failures.count());
    }
  }
};

LocoCommandWorker::LocoCommandWorker() : impl_(std::make_unique<Impl>()) {}

LocoCommandWorker::~LocoCommandWorker() { stop(); }

bool LocoCommandWorker::start() {
  Impl& s = *impl_;
  std::lock_guard<std::mutex> lock(s.mutex);
  if (s.state == Impl::State::Running) {
    WBC_LOG_WARN(kLogTag, "运控工作线程已在运行，忽略重复的 start()");
    return true;
  }
  if (s.state == Impl::State::Stopping) {
    WBC_LOG_WARN(kLogTag, "运控工作线程正在停止，start() 失败");
    return false;
  }
  if (!isDdsInitialized()) {
    WBC_LOG_ERROR(kLogTag, "DDS 未初始化，运控工作线程未启动（请先调用 initializeDds）");
    return false;
  }

  try {
    s.client = std::make_unique<LocoClient>();
    s.client->Init();
    s.client->SetTimeout(kClientTimeoutSeconds);
  } catch (const std::exception& e) {
    WBC_LOG_ERROR(kLogTag, "创建运控客户端失败: {}", e.what());
    s.client.reset();
    return false;
  }

  s.pending_fsm.reset();
  s.pending_fsm_request_id = 0;
  s.last_switch_result.reset();
  s.zero_velocity_pending = false;
  s.velocity_active = false;
  s.stop_requested = false;
  s.state = Impl::State::Running;
  try {
    s.thread = std::thread([&s] { s.run(); });
  } catch (const std::exception& e) {
    WBC_LOG_ERROR(kLogTag, "启动运控工作线程失败: {}", e.what());
    s.state = Impl::State::Stopped;
    return false;
  }
  WBC_LOG_INFO(kLogTag, "运控工作线程已启动（速度下发周期 {} ms）", kVelocityPeriod.count());
  return true;
}

void LocoCommandWorker::stop() {
  Impl& s = *impl_;
  std::thread thread;
  {
    std::lock_guard<std::mutex> lock(s.mutex);
    if (s.state != Impl::State::Running) {
      return;
    }
    s.state = Impl::State::Stopping;
    s.stop_requested = true;
    s.pending_fsm.reset();
    s.pending_fsm_request_id = 0;
    s.zero_velocity_pending = false;
    s.velocity_active = false;
    thread = std::move(s.thread);
  }
  s.cv.notify_all();
  // 线程可能正阻塞在一次客户端调用里（无机器人时最长约 1.5 秒），只能等它返回。
  if (thread.joinable()) {
    thread.join();
  }
  {
    std::lock_guard<std::mutex> lock(s.mutex);
    s.state = Impl::State::Stopped;
  }
  WBC_LOG_INFO(kLogTag, "运控工作线程已停止");
}

uint64_t LocoCommandWorker::requestFsmSwitch(int fsm_id) {
  Impl& s = *impl_;
  uint64_t request_id = 0;
  {
    std::lock_guard<std::mutex> lock(s.mutex);
    if (s.state != Impl::State::Running) {
      WBC_LOG_DEBUG(kLogTag, "运控工作线程未运行，忽略状态切换请求 {}", fsm_id);
      return 0;
    }
    request_id = ++s.switch_request_seq;
    s.pending_fsm = fsm_id;
    s.pending_fsm_request_id = request_id;
  }
  s.cv.notify_all();
  return request_id;
}

std::optional<FsmSwitchResult> LocoCommandWorker::lastSwitchResult() const {
  Impl& s = *impl_;
  std::lock_guard<std::mutex> lock(s.mutex);
  return s.last_switch_result;
}

void LocoCommandWorker::setVelocity(double vx, double vy, double vyaw) {
  Impl& s = *impl_;
  {
    std::lock_guard<std::mutex> lock(s.mutex);
    if (s.state != Impl::State::Running) {
      return;
    }
    if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(vyaw)) {
      // 速度含 NaN/Inf 时按零速度下发（让机器人停下），而不是把坏数据发给运控。
      vx = 0.0;
      vy = 0.0;
      vyaw = 0.0;
      if (!s.bad_velocity_warned) {
        s.bad_velocity_warned = true;
        WBC_LOG_WARN(kLogTag, "速度指令含 NaN 或 Inf，已按零速度处理");
      }
    }
    s.vx = vx;
    s.vy = vy;
    s.vyaw = vyaw;
    s.velocity_active = true;
  }
  s.cv.notify_all();
}

void LocoCommandWorker::stopVelocity() {
  Impl& s = *impl_;
  {
    std::lock_guard<std::mutex> lock(s.mutex);
    if (s.state != Impl::State::Running) {
      return;
    }
    s.velocity_active = false;
    s.zero_velocity_pending = true;
  }
  s.cv.notify_all();
}

}  // namespace wbc::robot
