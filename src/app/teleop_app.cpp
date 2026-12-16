// 职责：遥操作主程序（TeleopApp）——把 VR 输入、重定向、运控指令、末端控制与数据采集
// 串联成 50 Hz 的主循环。
//
// 线程结构见 include/app/teleop_app.h。本文件只占用主循环线程（以及析构时的当前线程）：
//   - 每周期读取 VR 快照与真实运控状态，处理按键，重定向并下发 505 指令；
//   - 阻塞调用（运控客户端、语音播报、MCAP 写盘、图像拉流）都由各模块自己的工作线程完成。
//
// 状态：
//   - 本地模式跟随真实运控状态（rt/sportmodestate）：505 遥操、801 走跑；
//   - 遥操模式（_arm_loco / _robot / _smpl_stable / _smpl_fast）由命令行或左手 grip 单击决定；
//   - "姿态输出"开关由 B 键切换：关闭时冻结并重复发布最后一帧，录制同步暂停。
//
// 安全约定：真实运控状态未知时不发送任何遥操作指令与速度。
//
// 退出（Ctrl+C / SIGTERM）时 shutdown() 依次：清零速度 → 停止 505 发送流 →
// 机器人处于 505（或 X 键刚请求进入 505）时请求切回 801 并等待真实状态变化（最多 3 秒）→
// 末端下发 801 预设 → 保存正在录制的数据集 → 停止各工作线程。
// 收尾中的等待可以被第二个 Ctrl+C（requestAbort()）立即打断；切回 801 的等待除外
// （退出后机器人必须回到 801）。

#include "app/teleop_app.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <ctime>
#include <exception>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "common/logging.h"
#include "common/math.h"
#include "eef/hand_controller.h"
#include "eef/hand_state_monitor.h"
#include "hand/hand_retarget.h"
#include "record/image_stream.h"
#include "record/recorder.h"
#include "retarget/body_resampler.h"
#include "retarget/g1_model.h"
#include "retarget/gmr_retarget.h"
#include "retarget/smpl_retarget.h"
#include "retarget/yaw_anchor.h"
#include "robot/dds.h"
#include "robot/loco_command.h"
#include "robot/robot_state.h"
#include "robot/teleop_publisher.h"
#include "robot/tts_worker.h"
#include "vr/vr_state.h"
#include "vr/xr_server.h"

namespace wbc::app {
namespace {

using SteadyClock = std::chrono::steady_clock;

constexpr const char* kLogTag = "app";

// 主循环周期：50 Hz（505 协议要求每 20 ms 一帧）。
constexpr auto kLoopPeriod = std::chrono::milliseconds(20);
constexpr int kLoopFrequencyHz = 50;
constexpr int kRecordFrequencyHz = 30;
constexpr auto kStatsInterval = std::chrono::seconds(1);

// X 键请求切换后，等待真实运控状态变化的最长时间。
constexpr auto kFsmSwitchTimeout = std::chrono::seconds(3);
// 退出时留给语音线程播完 "Saved" 的最长时间。
constexpr auto kTtsDrainTimeout = std::chrono::seconds(2);
// 退出时等待写盘线程收尾当前 episode（episodeSaved() 变为真）的最长时间。
constexpr auto kEpisodeSaveTimeout = std::chrono::seconds(5);
constexpr auto kEpisodeSavePollInterval = std::chrono::milliseconds(10);
// 退出时留给运控线程下发零速度的时间。
constexpr auto kVelocityStopGrace = std::chrono::milliseconds(100);
// 退出时等待真实运控状态从 505 变回 801 的最长时间，以及轮询间隔。
constexpr auto kExitFsmSwitchTimeout = std::chrono::seconds(3);
constexpr auto kExitFsmPollInterval = std::chrono::milliseconds(10);
// 收尾结束后留出的时间：让 801 末端预设等最后几条指令真正发到机器人。
constexpr auto kFinalCommandGrace = std::chrono::milliseconds(200);
// 强制收尾（第二个 Ctrl+C）检查标志的间隔。
constexpr auto kAbortPollInterval = std::chrono::milliseconds(10);

// 摇杆 → 速度（与旧版一致）：左摇杆纵向前后、左摇杆横向横移、右摇杆横向转向。
constexpr double kMaxForwardSpeed = 0.8;   // m/s
constexpr double kMaxLateralSpeed = 0.7;   // m/s
constexpr double kMaxYawSpeed = 1.0;       // rad/s
constexpr double kStickDeadzone = 0.05;

// 左手 grip 单击判定：0.5 的阈值带 0.1 迟滞。
constexpr double kGripPressThreshold = 0.6;
constexpr double kGripReleaseThreshold = 0.4;

// 语音提示（speaker_id 与旧版一致）。
constexpr int kSpeakerId = 1;
constexpr const char* kSpeechRecording = "Recording";
constexpr const char* kSpeechSaved = "Saved";

// 发送流名称：wbc_<启动时刻 Unix 秒>_<发送序号><模式后缀>。
constexpr const char* kStreamPrefix = "wbc_";

// 速度指令（m/s、m/s、rad/s）。
struct Velocity {
  double vx = 0.0;
  double vy = 0.0;
  double vyaw = 0.0;
};

double withDeadzone(double value) {
  return std::fabs(value) < kStickDeadzone ? 0.0 : value;
}

// 摇杆 → 速度。任一手柄不在本帧数据中时按零速度处理；含非有限值时同样按零速度。
Velocity velocityFromSticks(const vr::VrSnapshot& snapshot) {
  Velocity velocity;
  if (!snapshot.left.present || !snapshot.right.present) {
    return velocity;
  }
  velocity.vx = withDeadzone(snapshot.left.axis_y * kMaxForwardSpeed);
  velocity.vy = withDeadzone(-snapshot.left.axis_x * kMaxLateralSpeed);
  velocity.vyaw = withDeadzone(-snapshot.right.axis_x * kMaxYawSpeed);
  if (!std::isfinite(velocity.vx) || !std::isfinite(velocity.vy) ||
      !std::isfinite(velocity.vyaw)) {
    return {};
  }
  return velocity;
}

// 遥操模式轮换顺序：_arm_loco → _robot → _smpl_stable → _smpl_fast → _arm_loco。
TeleopMode nextMode(TeleopMode mode) {
  switch (mode) {
    case TeleopMode::ArmLoco: return TeleopMode::Robot;
    case TeleopMode::Robot: return TeleopMode::SmplStable;
    case TeleopMode::SmplStable: return TeleopMode::SmplFast;
    case TeleopMode::SmplFast: return TeleopMode::ArmLoco;
  }
  return TeleopMode::ArmLoco;
}

// 遥操模式切换时的语音提示。
const char* modeSpeech(TeleopMode mode) {
  switch (mode) {
    case TeleopMode::ArmLoco: return "Arm loco";
    case TeleopMode::Robot: return "Robot";
    case TeleopMode::SmplStable: return "SMPL stable";
    case TeleopMode::SmplFast: return "SMPL fast";
  }
  return "Arm loco";
}

std::string fsmText(const std::optional<int>& fsm) {
  return fsm.has_value() ? std::to_string(*fsm) : std::string("未知");
}

// 限频日志：第一次立即放行，之后两次放行之间至少间隔 interval_。
class RateLimitedLog {
 public:
  explicit RateLimitedLog(std::chrono::milliseconds interval) : interval_(interval) {}

  bool allow() {
    const auto now = SteadyClock::now();
    if (last_ != SteadyClock::time_point{} && now - last_ < interval_) {
      ++suppressed_;
      return false;
    }
    last_ = now;
    return true;
  }

  // 自上次放行以来被省略的次数；读取后清零。
  int64_t takeSuppressed() {
    const int64_t count = suppressed_;
    suppressed_ = 0;
    return count;
  }

 private:
  std::chrono::milliseconds interval_;
  SteadyClock::time_point last_{};
  int64_t suppressed_ = 0;
};

}  // namespace

// ---------------------------------------------------------------------------
// TeleopApp::Impl
// ---------------------------------------------------------------------------
struct TeleopApp::Impl {
  explicit Impl(const AppConfig& in_config)
      : config(in_config),
        mode(in_config.teleop_mode),
        start_unix_seconds(static_cast<int64_t>(std::time(nullptr))) {}

  bool start();
  void run();
  void requestStop() { stop_requested.store(true); }
  void requestAbort() { abort_requested.store(true); }
  void shutdown();

 private:
  // --- 生命周期 ---
  void logStartupInfo() const;
  void speak(const char* text) const;
  // 可被强制收尾打断的等待：分片睡眠，abort_requested 置位后立即返回 false。
  bool waitUnlessAborted(std::chrono::milliseconds total) const;

  // --- 主循环各阶段 ---
  void step();
  void syncFsm(const std::optional<int>& fsm);
  void expirePendingSwitch(const std::optional<int>& fsm);
  void handleButtons(const vr::VrSnapshot& snapshot, const std::optional<int>& fsm);
  void handleWalkRun(const vr::VrSnapshot& snapshot, bool streaming);
  void handleTeleop(const vr::VrSnapshot& snapshot, bool streaming);
  void updateEdges(const vr::VrSnapshot& snapshot);
  void logStats();

  // --- 运控状态切换的副作用 ---
  void enterTeleop();
  void leaveTeleop(int new_fsm);

  // --- 按键 ---
  void onXPressed(const std::optional<int>& fsm);
  void onBPressed();
  void onYPressed(const std::optional<int>& fsm);
  void onAPressed();
  void onGripClick();

  // --- 录制请求（不阻塞主循环）---
  void retryPendingRecorderRequests();

  // --- 505 遥操 ---
  void computeFrame();
  void publishFrame();
  void submitRecording(const Velocity& velocity);
  void updateEndEffector(const vr::VrSnapshot& snapshot);
  void updateHand(hand::HandRetargeter& retargeter, const vr::HandState& state,
                  hand::HandSide side);

  // --- 速度 ---
  void applyVelocity(const Velocity& velocity, bool streaming);
  void releaseVelocity();

  // --- 状态 ---
  AppConfig config;
  TeleopMode mode;
  int64_t start_unix_seconds = 0;
  std::atomic<bool> stop_requested{false};
  std::atomic<bool> abort_requested{false};  // 第二个 Ctrl+C：收尾中的等待立即结束
  bool started = false;
  bool shut_down = false;
  std::atomic<bool> shutting_down{false};  // shutdown() 已开始：保存回调不再播报

  // 模块对象。析构时在 shutdown() 里按依赖顺序显式释放。
  std::unique_ptr<robot::RobotStateMonitor> robot_state;
  std::unique_ptr<eef::HandStateMonitor> hand_state;
  std::unique_ptr<eef::HandController> hand_controller;
  std::unique_ptr<robot::TeleopPublisher> publisher;
  std::unique_ptr<robot::LocoCommandWorker> loco;
  std::unique_ptr<robot::TtsWorker> tts;
  std::unique_ptr<vr::XrServer> xr_server;
  std::unique_ptr<record::Recorder> recorder;

  // 重定向。
  retarget::BodyResampler resampler{kLoopFrequencyHz};
  retarget::GmrRetargeter gmr;
  retarget::YawAnchor robot_yaw{retarget::YawAnchor::Axis::Z};  // _robot 根姿态（Z-up）
  retarget::YawAnchor smpl_yaw{retarget::YawAnchor::Axis::Y};   // _smpl_* 骨盆全局旋转（Y-up）
  std::unique_ptr<hand::HandRetargeter> left_hand;
  std::unique_ptr<hand::HandRetargeter> right_hand;

  // 本地模式与按键状态。
  std::optional<int> last_fsm;                    // 上一次同步到的真实运控状态
  std::optional<int> pending_fsm;                 // X 键已请求、尚未生效的状态切换
  SteadyClock::time_point pending_deadline{};
  bool pose_output_enabled = true;                // "姿态输出"开关（B 键）
  bool velocity_held = false;                     // 运控线程是否正在周期下发速度
  // 上一条 episode 仍在保存时按下的 Y / A：等收尾完成后由主循环自动补做，不阻塞主循环。
  bool pending_record_start = false;
  bool pending_record_delete = false;
  // 姿态输出暂停期间切换遥操模式后，需要按新模式补算一帧（之后继续重复发布该帧）。
  bool compute_once_while_paused = false;
  bool x_down = false;
  bool y_down = false;
  bool a_down = false;
  bool b_down = false;
  bool grip_pressed = false;
  bool grip_clicked = false;

  // 当前帧。
  vr::BodyState body;                             // 重采样后的全身动捕
  std::vector<double> frame;                      // 当前模式下待发布的 frame
  std::vector<double> action_frame;               // 数据集里的 actions.frame
  bool frame_valid = false;
  int64_t stream_seq = 0;                         // 发送流序号（每次 startStream 加一）

  // 诊断。
  int64_t cycle_count = 0;
  SteadyClock::time_point stats_start{};
  int64_t stats_cycles = 0;
  RateLimitedLog frame_failure_log{std::chrono::seconds(1)};
  RateLimitedLog stream_failure_log{std::chrono::seconds(1)};
  RateLimitedLog hand_failure_log{std::chrono::seconds(1)};
};

// ---------------------------------------------------------------------------
// 生命周期
// ---------------------------------------------------------------------------
bool TeleopApp::Impl::start() {
  if (started) {
    WBC_LOG_WARN(kLogTag, "主程序已启动，忽略重复的 start()");
    return true;
  }

  try {
    robot::initializeDds(config.network_interface);
  } catch (const std::exception& e) {
    WBC_LOG_ERROR(kLogTag, "{}", e.what());
    return false;
  }

  try {
    robot_state = std::make_unique<robot::RobotStateMonitor>();
    hand_state = std::make_unique<eef::HandStateMonitor>(config.eef);
    hand_controller = eef::createHandController(config.eef);
    publisher = std::make_unique<robot::TeleopPublisher>();

    loco = std::make_unique<robot::LocoCommandWorker>();
    if (!loco->start()) {
      WBC_LOG_ERROR(kLogTag, "运控指令线程启动失败，无法切换运控状态与下发速度");
      return false;
    }

    tts = std::make_unique<robot::TtsWorker>();
    if (!tts->start()) {
      WBC_LOG_WARN(kLogTag, "语音线程启动失败，本次运行没有语音提示");
    }

    xr_server = std::make_unique<vr::XrServer>();
    if (!xr_server->start()) {
      WBC_LOG_ERROR(kLogTag, "VR 服务启动失败（端口 TCP {} / UDP {} 可能被占用）", vr::kTcpPort,
                             vr::kBroadcastPort);
      return false;
    }

    record::RecorderConfig recorder_config;
    recorder_config.dataset_dir = config.dataset_dir;
    recorder_config.task_name = config.task_name;
    recorder_config.task_goal = config.task_goal;
    recorder_config.eef = config.eef;
    recorder_config.frequency = kRecordFrequencyHz;
    recorder = std::make_unique<record::Recorder>(recorder_config, *robot_state, *hand_state);
    // Recorder::stop() 是异步的：写盘线程收尾完成后在写盘线程上回调这里。
    // 退出流程自己等待并播报（见 shutdown()），避免同一条 episode 播报两次。
    recorder->setSaveCallback([this](bool saved) {
      if (!saved) {
        WBC_LOG_ERROR(kLogTag, "episode 保存失败");
        return;
      }
      WBC_LOG_INFO(kLogTag, "录制已停止并保存");
      if (!shutting_down.load()) {
        speak(kSpeechSaved);
      }
    });

    if (config.control_mode == ControlMode::Hand) {
      hand::HandKind kind = hand::HandKind::Dex3;
      if (eef::handKindFor(config.eef, kind)) {
        left_hand = std::make_unique<hand::HandRetargeter>(kind, hand::HandSide::Left);
        right_hand = std::make_unique<hand::HandRetargeter>(kind, hand::HandSide::Right);
      } else {
        WBC_LOG_WARN(kLogTag, "末端 {} 不支持手势重映射，手势控制不会下发任何指令", toString(config.eef));
      }
    }
  } catch (const std::exception& e) {
    WBC_LOG_ERROR(kLogTag, "创建模块对象失败: {}", e.what());
    return false;
  }

  started = true;
  logStartupInfo();
  // 启动时不播报任何语音（旧版 C++ 没有启动提示）：只保留录制开始 / 保存的提示。
  return true;
}

void TeleopApp::Impl::logStartupInfo() const {
  WBC_LOG_INFO(kLogTag, "按键：X 切换 801/505；Y 开始/结束录制（仅 505）；A 删除上一条 episode；"
                        "B 暂停/恢复姿态输出；左手 grip 单击切换遥操模式");
  WBC_LOG_INFO(kLogTag, "当前遥操模式 {}（frame {} 维），末端 {}，末端控制方式 {}", modeSuffix(mode),
                        modeFrameSize(mode), toString(config.eef), toString(config.control_mode));
  WBC_LOG_INFO(kLogTag, "DDS 网卡 {}（域号 {}）；VR 端口 TCP {} / UDP 广播 {}；图像端口 UDP {}",
                        config.network_interface, robot::kDdsDomain, vr::kTcpPort,
                        vr::kBroadcastPort, record::ImageStreamReceiver::kDefaultPort);
  WBC_LOG_INFO(kLogTag, "数据集目录 {}，任务 {}（目标：{}），采集帧率 {} Hz，主循环 {} Hz", config.dataset_dir,
                        config.task_name, config.task_goal, kRecordFrequencyHz, kLoopFrequencyHz);
}

void TeleopApp::Impl::speak(const char* text) const {
  if (tts) {
    tts->speak(text, kSpeakerId);
  }
}

bool TeleopApp::Impl::waitUnlessAborted(std::chrono::milliseconds total) const {
  const auto deadline = SteadyClock::now() + total;
  while (!abort_requested.load()) {
    const auto now = SteadyClock::now();
    if (now >= deadline) {
      return true;
    }
    const auto remaining =
        std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now);
    std::this_thread::sleep_for(std::min(remaining, kAbortPollInterval));
  }
  return false;
}

void TeleopApp::Impl::run() {
  auto next = SteadyClock::now();
  while (!stop_requested.load()) {
    step();

    next += kLoopPeriod;
    const auto now = SteadyClock::now();
    if (next < now) {
      next = now;  // 本周期落后：重置基准，不追赶
    }
    std::this_thread::sleep_until(next);
  }
  // 主循环一退出就清零速度：此后不再有周期更新，运控线程必须立刻停止按最后一次速度下发。
  // 运控线程的 stopVelocity() 是异步的（补发一次零速度），这里留出一次下发的时间。
  if (velocity_held) {
    releaseVelocity();
    std::this_thread::sleep_for(kVelocityStopGrace);
  }
  WBC_LOG_INFO(kLogTag, "主循环已退出，共运行 {} 个周期", cycle_count);
}

void TeleopApp::Impl::shutdown() {
  if (shut_down) {
    return;
  }
  shut_down = true;
  shutting_down.store(true);
  stop_requested.store(true);

  // 第一件事必须是清零速度：下面的保存与语音排空可能要等好几秒，
  // 这期间运控线程仍会以 50 Hz 按最后一次摇杆速度下发，机器人会继续走。
  // run() 返回时已经清过一次；这里覆盖"未经过 run() 直接析构"等仍然持有速度的情况。
  if (loco && velocity_held) {
    velocity_held = false;
    loco->stopVelocity();
    std::this_thread::sleep_for(kVelocityStopGrace);
  }

  // 启动失败（未进入主循环）时不对末端与发送流做任何动作。
  if (started) {
    // 先停 505 发送流，再处理运控状态：切换期间不能再有遥操作指令发到机器人。
    if (publisher) {
      publisher->stopStream();
    }

    // 机器人仍在 505 时切回 801。老版本退出时既不切运控也不下发 801 预设（只收拢末端），
    // 这里按需求显式请求切回 801。其它编号（含 802）与未知状态都不切换，
    // 避免在不确定时改变机器人状态。
    // X 键刚请求进入 505、真实状态还没变的窗口内按 Ctrl+C：机器人在途的请求是切到 505，
    // 退出时同样要把它切回 801（运控线程"最新一次请求生效"，会覆盖排队中的 505 请求）。
    const std::optional<int> fsm = robot_state ? robot_state->fsmId() : std::nullopt;
    const bool pending_teleop = pending_fsm.has_value() && *pending_fsm == robot::kFsmTeleop;
    const bool need_back =
        (fsm.has_value() && *fsm == robot::kFsmTeleop) || pending_teleop;
    if (need_back) {
      if (!loco || !robot_state) {
        WBC_LOG_WARN(kLogTag, "退出：运控线程或状态订阅不可用，无法请求切回 801");
      } else {
        WBC_LOG_INFO(kLogTag, "退出：{}，请求切回 801",
                      pending_teleop ? "X 键已请求进入 505（真实状态尚未变化）" : "机器人处于 505 运控");
        const uint64_t request_id = loco->requestFsmSwitch(robot::kFsmWalkRun);
        pending_fsm.reset();
        if (request_id == 0) {
          WBC_LOG_WARN(kLogTag, "退出：运控线程未运行，无法请求切回 801");
        } else {
          const auto deadline = SteadyClock::now() + kExitFsmSwitchTimeout;
          bool switched = false;
          bool rejected = false;
          int reject_code = 0;
          while (true) {
            // 只有确认"我们的 801 请求已被运控线程执行"之后才能接受"已是 801"：
            // X 键在途的 505 请求会先把真实状态变成 505，再被这次请求覆盖回 801。
            const std::optional<robot::FsmSwitchResult> result = loco->lastSwitchResult();
            const bool executed = result.has_value() && result->request_id == request_id;
            // 机器人明确拒绝（返回码非 0）时继续等也没有意义：立即结束等待。
            if (executed && result->code != 0) {
              rejected = true;
              reject_code = result->code;
              break;
            }
            const std::optional<int> current = robot_state->fsmId();
            switched = executed && current.has_value() && *current == robot::kFsmWalkRun;
            // 强制收尾（第二个 Ctrl+C）不会打断这里的等待：退出后机器人必须回到 801。
            if (switched || SteadyClock::now() >= deadline) {
              break;
            }
            std::this_thread::sleep_for(kExitFsmPollInterval);
          }
          if (switched) {
            WBC_LOG_INFO(kLogTag, "退出：已切回 801 运控");
          } else if (rejected) {
            WBC_LOG_WARN(kLogTag, "退出：机器人拒绝切换到 801（返回码 {}），停止等待", reject_code);
          } else {
            WBC_LOG_WARN(kLogTag, "退出：未能确认切回 801（{} 秒内真实运控状态未变为 801）",
                         kExitFsmSwitchTimeout.count());
          }
        }
      }
    } else if (!fsm.has_value()) {
      WBC_LOG_WARN(kLogTag, "退出：未收到 rt/sportmodestate，无法判断是否需要切回 801，不切换运控状态");
    } else if (*fsm == robot::kFsmWalkRun) {
      WBC_LOG_INFO(kLogTag, "退出：已在 801 运控，无需切换");
    } else {
      WBC_LOG_WARN(kLogTag, "退出：当前运控状态 {} 不是 505 / 801，退出时不切换运控状态", *fsm);
    }

    // 无论切换是否成功，末端都进入 801 运控定义的预设状态（与旧版 apply_fsm_preset(801) 一致）。
    if (hand_controller) {
      hand_controller->applyFsmPreset(robot::kFsmWalkRun);
      WBC_LOG_INFO(kLogTag, "退出：末端已下发 801 预设（eef={}）", toString(config.eef));
    }
  }

  if (recorder && recorder->isRecording()) {
    WBC_LOG_INFO(kLogTag, "退出时仍在录制，保存当前 episode");
    recorder->stop();  // 立即返回：写盘线程在后台排空队列、写汇总并关闭文件
    // 等 episodeSaved() 变为真（最多 5 秒），再播报并停止语音线程。
    const auto deadline = SteadyClock::now() + kEpisodeSaveTimeout;
    while (!recorder->episodeSaved() && !abort_requested.load() && SteadyClock::now() < deadline) {
      std::this_thread::sleep_for(kEpisodeSavePollInterval);
    }
    if (recorder->episodeSaved()) {
      speak(kSpeechSaved);
      // TtsWorker 没有"播报完成"的查询接口，这里最多等 2 秒再关闭语音线程。
      waitUnlessAborted(kTtsDrainTimeout);
    } else if (abort_requested.load()) {
      WBC_LOG_WARN(kLogTag, "收到强制收尾请求，放弃等待 episode 保存完成");
    } else {
      WBC_LOG_WARN(kLogTag, "episode 未在 {} 秒内保存完成", kEpisodeSaveTimeout.count());
    }
  }

  if (tts) {
    tts->stop();
  }
  if (loco) {
    loco->stop();
  }
  if (xr_server) {
    xr_server->stop();
  }

  // 采集器只持有线程与文件，不含 DDS 实体，可以正常析构。
  recorder.reset();

  // DDS 实体（状态订阅、指令发布、运控与语音客户端）故意不关闭、不析构：
  // CycloneDDS 的 C++ 封装在"关闭实体时回调仍在执行"时会触发断言并 abort
  // （EntityDelegate::prevent_callbacks）。机器人的状态话题频率很高，退出时几乎
  // 必然有回调在途，无法保证安全关闭。程序在完成上述有序收尾后由 main 直接结束
  // 进程，机器人侧按"数据流消失"处理，效果与正常关闭一致。
  if (started) {
    std::this_thread::sleep_for(kFinalCommandGrace);
  }
  WBC_LOG_INFO(kLogTag, "各工作线程与 VR 服务已停止");
}

// ---------------------------------------------------------------------------
// 主循环
// ---------------------------------------------------------------------------
void TeleopApp::Impl::step() {
  const vr::VrSnapshot snapshot = xr_server->snapshot();
  const bool streaming = xr_server->isStreaming();
  const std::optional<int> fsm = robot_state->fsmId();
  ++cycle_count;

  syncFsm(fsm);
  expirePendingSwitch(fsm);
  retryPendingRecorderRequests();
  if (streaming) {
    handleButtons(snapshot, fsm);
  } else {
    grip_clicked = false;
  }

  if (fsm.has_value() && *fsm == robot::kFsmTeleop) {
    handleTeleop(snapshot, streaming);
  } else if (fsm.has_value() && *fsm == robot::kFsmWalkRun) {
    handleWalkRun(snapshot, streaming);
  } else {
    releaseVelocity();  // 其它状态（含未知）下不保留任何速度指令
  }

  updateEdges(snapshot);
  logStats();
}

void TeleopApp::Impl::syncFsm(const std::optional<int>& fsm) {
  if (!fsm.has_value() || fsm == last_fsm) {
    return;
  }
  // 启动时本地模式按 801 处理（与旧版一致）：首次收到 801 不触发副作用。
  const int previous = last_fsm.value_or(robot::kFsmWalkRun);
  const bool first_sync = !last_fsm.has_value();
  last_fsm = fsm;
  pending_fsm.reset();
  if (!first_sync || previous != *fsm) {
    WBC_LOG_INFO(kLogTag, "运控状态变化: {} -> {}", previous, *fsm);
  }

  if (previous != robot::kFsmTeleop && *fsm == robot::kFsmTeleop) {
    enterTeleop();
  } else if (previous == robot::kFsmTeleop && *fsm != robot::kFsmTeleop) {
    leaveTeleop(*fsm);
  }
}

void TeleopApp::Impl::enterTeleop() {
  resampler.reset();
  gmr.reset();
  // 进入遥操是完全重新开始：锚点与输出偏航基准都清零，首帧偏航才真的是 0
  // （B 键暂停 / 恢复用只清锚点的 reset()，保留暂停前的输出偏航）。
  robot_yaw.resetAll();
  smpl_yaw.resetAll();
  frame_valid = false;
  compute_once_while_paused = false;
  publisher->stopStream();
  hand_controller->applyFsmPreset(robot::kFsmTeleop);  // 张开
  WBC_LOG_INFO(kLogTag, "进入 505 遥操：重定向状态已重置，首帧偏航记为 0");
}

void TeleopApp::Impl::leaveTeleop(int new_fsm) {
  publisher->stopStream();
  frame_valid = false;
  compute_once_while_paused = false;
  pending_record_start = false;  // Y 键只在 505 下有效：离开时丢弃尚未开始的录制请求
  velocity_held = false;
  loco->stopVelocity();
  if (new_fsm == robot::kFsmWalkRun || new_fsm == robot::kFsmWalkRun1) {
    hand_controller->applyFsmPreset(new_fsm);
  } else {
    hand_controller->applyTriggers(1.0, 1.0);  // 闭合
  }
  WBC_LOG_INFO(kLogTag, "离开 505 遥操：已停止发送并清零速度");
}

void TeleopApp::Impl::expirePendingSwitch(const std::optional<int>& fsm) {
  if (!pending_fsm.has_value() || SteadyClock::now() < pending_deadline) {
    return;
  }
  WBC_LOG_WARN(kLogTag, "已请求切换到 {}，但 3 秒内真实运控状态未变化（当前 {}），"
                        "清除待切换标记",
                        *pending_fsm, fsmText(fsm));
  pending_fsm.reset();
}

// ---------------------------------------------------------------------------
// 按键
// ---------------------------------------------------------------------------
void TeleopApp::Impl::handleButtons(const vr::VrSnapshot& snapshot,
                                     const std::optional<int>& fsm) {
  const bool x = snapshot.left.present && snapshot.left.primary_button;
  const bool y = snapshot.left.present && snapshot.left.secondary_button;
  const bool a = snapshot.right.present && snapshot.right.primary_button;
  const bool b = snapshot.right.present && snapshot.right.secondary_button;

  if (x && !x_down) {
    onXPressed(fsm);
  }
  if (b && !b_down) {
    onBPressed();
  }
  if (y && !y_down) {
    onYPressed(fsm);
  }
  if (a && !a_down) {
    onAPressed();
  }
  if (grip_clicked) {
    grip_clicked = false;
    onGripClick();
  }
}

void TeleopApp::Impl::updateEdges(const vr::VrSnapshot& snapshot) {
  x_down = snapshot.left.present && snapshot.left.primary_button;
  y_down = snapshot.left.present && snapshot.left.secondary_button;
  a_down = snapshot.right.present && snapshot.right.primary_button;
  b_down = snapshot.right.present && snapshot.right.secondary_button;

  // grip 单击：先越过按下阈值、再回落到释放阈值以下才算一次。
  grip_clicked = false;
  const double grip = snapshot.left.present ? snapshot.left.grip : 0.0;
  if (!grip_pressed && grip > kGripPressThreshold) {
    grip_pressed = true;
  } else if (grip_pressed && grip < kGripReleaseThreshold) {
    grip_pressed = false;
    grip_clicked = true;
  }
}

void TeleopApp::Impl::onXPressed(const std::optional<int>& fsm) {
  if (!fsm.has_value()) {
    WBC_LOG_WARN(kLogTag, "X 键：尚未收到 rt/sportmodestate，忽略状态切换");
    return;
  }
  if (pending_fsm.has_value()) {
    WBC_LOG_DEBUG(kLogTag, "X 键：已请求切换到 {}，等待真实状态变化，忽略本次按键", *pending_fsm);
    return;
  }
  const int next = (*fsm == robot::kFsmWalkRun) ? robot::kFsmTeleop : robot::kFsmWalkRun;
  loco->requestFsmSwitch(next);
  pending_fsm = next;
  pending_deadline = SteadyClock::now() + kFsmSwitchTimeout;
  WBC_LOG_INFO(kLogTag, "X 键：请求切换运控状态 {} -> {}", *fsm, next);
}

void TeleopApp::Impl::onBPressed() {
  if (pose_output_enabled) {
    pose_output_enabled = false;
    recorder->pause();
    robot_yaw.setOutputOffset(robot_yaw.outputYaw());
    smpl_yaw.setOutputOffset(smpl_yaw.outputYaw());
    resampler.reset();
    WBC_LOG_INFO(kLogTag, "B 键：姿态输出已暂停，继续重复发布最后一帧");
    return;
  }
  pose_output_enabled = true;
  recorder->requestResume();
  resampler.reset();
  gmr.reset();
  robot_yaw.reset();  // 锚点清空、输出偏航基准保留，恢复后从暂停前的偏航继续
  smpl_yaw.reset();
  WBC_LOG_INFO(kLogTag, "B 键：姿态输出已恢复");
}

// 上一条 episode 仍在保存时按下的 Y / A 请求：等写盘线程收尾完成后补做。
// start() / deleteLastEpisode() 在收尾期间立即返回 false，绝不阻塞 50 Hz 主循环。
void TeleopApp::Impl::retryPendingRecorderRequests() {
  if (!pending_record_start && !pending_record_delete) {
    return;
  }
  if (recorder->isFinalizing()) {
    return;
  }
  if (pending_record_start) {
    pending_record_start = false;
    if (recorder->start()) {
      WBC_LOG_INFO(kLogTag, "上一条 episode 已保存完成，开始录制");
      speak(kSpeechRecording);
    } else {
      WBC_LOG_ERROR(kLogTag, "开始录制失败");
    }
  }
  if (pending_record_delete) {
    pending_record_delete = false;
    if (!recorder->deleteLastEpisode()) {
      WBC_LOG_DEBUG(kLogTag, "没有可删除的 episode");
    }
  }
}

void TeleopApp::Impl::onYPressed(const std::optional<int>& fsm) {
  if (!fsm.has_value() || *fsm != robot::kFsmTeleop) {
    WBC_LOG_DEBUG(kLogTag, "Y 键：仅在 505 遥操状态下有效，当前 {}，忽略", fsmText(fsm));
    return;
  }
  if (recorder->isRecording()) {
    // 立即返回，不阻塞主循环（505 指令继续下发）；保存完成后由回调播报 "Saved"。
    recorder->stop();
    pending_record_start = false;
    WBC_LOG_INFO(kLogTag, "Y 键：录制已停止，正在后台保存");
    return;
  }
  if (pending_record_start) {
    pending_record_start = false;  // 再按一次 Y：取消尚未开始的录制请求
    WBC_LOG_INFO(kLogTag, "Y 键：已取消等待中的开始录制请求");
    return;
  }
  if (recorder->isFinalizing()) {
    pending_record_start = true;
    WBC_LOG_INFO(kLogTag, "Y 键：上一条 episode 仍在保存，收尾完成后自动开始录制");
    return;
  }
  if (recorder->start()) {
    WBC_LOG_INFO(kLogTag, "Y 键：开始录制");
    speak(kSpeechRecording);
  } else {
    WBC_LOG_ERROR(kLogTag, "Y 键：开始录制失败");
  }
}

void TeleopApp::Impl::onAPressed() {
  if (recorder->isRecording()) {
    WBC_LOG_DEBUG(kLogTag, "A 键：正在录制，不能删除上一条 episode");
    return;
  }
  if (recorder->isFinalizing()) {
    pending_record_delete = true;
    WBC_LOG_INFO(kLogTag, "A 键：上一条 episode 仍在保存，收尾完成后自动删除");
    return;
  }
  if (!recorder->deleteLastEpisode()) {
    WBC_LOG_DEBUG(kLogTag, "A 键：没有可删除的 episode");
  }
}

void TeleopApp::Impl::onGripClick() {
  mode = nextMode(mode);
  // 协议要求切换动作前停止旧发送端；新模式的 frame 维度不同，旧帧不能再用。
  publisher->stopStream();
  frame_valid = false;
  if (!pose_output_enabled) {
    // 姿态输出暂停中：505 仍须持续发送（暂停语义是"重复发布最后一帧"），
    // 所以用当前人体数据按新模式补算一帧，之后继续重复发布这一帧，直到按 B 恢复。
    compute_once_while_paused = true;
  }
  WBC_LOG_INFO(kLogTag, "左手 grip 单击：遥操模式切换为 {}（frame {} 维）{}", modeSuffix(mode),
                        modeFrameSize(mode), pose_output_enabled ? "" : "（姿态输出暂停中，补算一帧后保持）");
  speak(modeSpeech(mode));
}

// ---------------------------------------------------------------------------
// 速度
// ---------------------------------------------------------------------------
void TeleopApp::Impl::applyVelocity(const Velocity& velocity, bool streaming) {
  if (!streaming) {
    releaseVelocity();
    return;
  }
  loco->setVelocity(velocity.vx, velocity.vy, velocity.vyaw);
  velocity_held = true;
}

void TeleopApp::Impl::releaseVelocity() {
  if (!velocity_held) {
    return;
  }
  velocity_held = false;
  loco->stopVelocity();
}

// ---------------------------------------------------------------------------
// 801 走跑运控
// ---------------------------------------------------------------------------
void TeleopApp::Impl::handleWalkRun(const vr::VrSnapshot& snapshot, bool streaming) {
  applyVelocity(velocityFromSticks(snapshot), streaming);
}

// ---------------------------------------------------------------------------
// 505 遥操
// ---------------------------------------------------------------------------
void TeleopApp::Impl::handleTeleop(const vr::VrSnapshot& snapshot, bool streaming) {
  // _arm_loco 可同时用摇杆行走：速度与姿态输出开关无关，每周期都下发。
  // 其余模式不保留速度指令，否则运控线程会按最后一次速度一直下发。
  Velocity velocity;
  if (mode == TeleopMode::ArmLoco) {
    velocity = velocityFromSticks(snapshot);
    applyVelocity(velocity, streaming);
    if (!streaming) {
      // 头显断流 / 未在发送时实际下发的速度是零：数据集里也必须记零，
      // 否则 actions.frame 的速度三维与机器人真实运动不一致（VR 快照会一直保留旧值）。
      velocity = {};
    }
  } else {
    releaseVelocity();
  }

  if (pose_output_enabled) {
    // 重采样没有产出新结果时沿用上一帧，不重复求解。
    if (resampler.update(snapshot.body, body) && body.present) {
      computeFrame();
    }
  } else if (compute_once_while_paused) {
    // 暂停期间切换了遥操模式：按新模式补算一帧（用当前最新的人体数据，不经过重采样）。
    compute_once_while_paused = false;
    if (snapshot.body.present) {
      body = snapshot.body;
      computeFrame();
    }
  }

  publishFrame();
  if (pose_output_enabled && frame_valid && publisher->active() && recorder->isRecording()) {
    submitRecording(velocity);
  }
  updateEndEffector(snapshot);
}

void TeleopApp::Impl::computeFrame() {
  bool ok = false;
  switch (mode) {
    case TeleopMode::ArmLoco: {
      std::array<double, 14> arms{};
      ok = gmr.retargetArms(body, arms);
      if (ok) {
        frame.assign(arms.begin(), arms.end());
      }
      break;
    }
    case TeleopMode::Robot: {
      std::array<double, retarget::G1Model::kQposSize> qpos{};
      ok = gmr.retargetFullBody(body, qpos);
      if (ok) {
        frame.assign(qpos.begin(), qpos.end());
        // 根四元数：GMR 输出 (w, x, y, z)，协议要求 (x, y, z, w)；先做偏航锚定。
        const Quat root{qpos[3], qpos[4], qpos[5], qpos[6]};
        const Quat anchored = robot_yaw.apply(root);
        frame[3] = anchored.x;
        frame[4] = anchored.y;
        frame[5] = anchored.z;
        frame[6] = anchored.w;
      }
      break;
    }
    case TeleopMode::SmplStable:
    case TeleopMode::SmplFast: {
      std::array<Vec3, vr::kBodyJointCount> axis_angles = retarget::computeSmplAxisAngles(body);
      // 0 号骨盆是全局旋转（Y-up）：转成四元数做偏航锚定后再转回轴角。
      const Quat pelvis = smpl_yaw.apply(quatFromRotVec(axis_angles[0]));
      axis_angles[0] = rotVecFromQuat(pelvis);
      frame.assign(static_cast<size_t>(vr::kBodyJointCount) * 3, 0.0);
      for (size_t i = 0; i < axis_angles.size(); ++i) {
        frame[i * 3] = axis_angles[i].x;
        frame[i * 3 + 1] = axis_angles[i].y;
        frame[i * 3 + 2] = axis_angles[i].z;
      }
      ok = true;
      break;
    }
  }

  if (!ok) {
    if (frame_failure_log.allow()) {
      WBC_LOG_DEBUG(kLogTag, "模式 {} 重定向失败，沿用上一帧（期间另有 {} 次失败未记录）", modeSuffix(mode),
                             frame_failure_log.takeSuppressed());
    }
    return;
  }
  frame_valid = true;
}

void TeleopApp::Impl::publishFrame() {
  if (!frame_valid) {
    return;
  }
  if (!publisher->active()) {
    const std::string name = std::string(kStreamPrefix) + std::to_string(start_unix_seconds) +
                             "_" + std::to_string(++stream_seq) + modeSuffix(mode);
    if (!publisher->startStream(name)) {
      if (stream_failure_log.allow()) {
        WBC_LOG_ERROR(kLogTag, "开始发送 {} 失败（期间另有 {} 次失败未记录）", name,
                               stream_failure_log.takeSuppressed());
      }
      return;
    }
  }
  // 暂停时同样走到这里：重复发布最后一帧，帧号照常递增。
  publisher->publish(frame);
}

void TeleopApp::Impl::submitRecording(const Velocity& velocity) {
  const std::string name = publisher->name();
  if (mode != TeleopMode::ArmLoco) {
    recorder->submitFrame(name, frame);
    return;
  }
  // _arm_loco 的 actions.frame：14 维手臂 + 3 维速度 (vx, vy, vyaw)。
  action_frame = frame;
  action_frame.push_back(velocity.vx);
  action_frame.push_back(velocity.vy);
  action_frame.push_back(velocity.vyaw);
  recorder->submitFrame(name, action_frame);
}

void TeleopApp::Impl::updateEndEffector(const vr::VrSnapshot& snapshot) {
  if (config.control_mode == ControlMode::Controller) {
    hand_controller->applyTriggers(snapshot.left.trigger, snapshot.right.trigger);
    return;
  }
  if (snapshot.input_device != 2) {
    return;  // 当前输入设备不是手势：保持上一帧指令
  }
  if (left_hand) {
    updateHand(*left_hand, snapshot.left_hand, hand::HandSide::Left);
  }
  if (right_hand) {
    updateHand(*right_hand, snapshot.right_hand, hand::HandSide::Right);
  }
}

void TeleopApp::Impl::updateHand(hand::HandRetargeter& retargeter, const vr::HandState& state,
                                 hand::HandSide side) {
  if (!state.present || !state.active) {
    return;  // 该手不在场或追踪质量低：保持上一帧指令
  }
  hand::HandCommand command;
  if (!retargeter.retarget(state.positions, command)) {
    if (hand_failure_log.allow()) {
      WBC_LOG_DEBUG(kLogTag, "手势重映射失败，保持上一帧指令（期间另有 {} 次失败未记录）", hand_failure_log.takeSuppressed());
    }
    return;
  }
  hand_controller->applyRetargeted(side, command);
}

// ---------------------------------------------------------------------------
// 诊断
// ---------------------------------------------------------------------------
void TeleopApp::Impl::logStats() {
  const auto now = SteadyClock::now();
  if (stats_start == SteadyClock::time_point{}) {
    stats_start = now;
    stats_cycles = 0;
    return;
  }
  ++stats_cycles;
  const auto elapsed = now - stats_start;
  if (elapsed < kStatsInterval) {
    return;
  }
  const double hz = static_cast<double>(stats_cycles) /
                    std::chrono::duration<double>(elapsed).count();
  const int64_t frame_id = publisher->frameId();
  const bool streaming = xr_server->isStreaming();
  const bool recording = recorder->isRecording();
  WBC_LOG_DEBUG(kLogTag, "周期统计：实际频率 {:.1f} Hz，模式 {}，fsm {}，帧号 {}，VR {}，"
                         "姿态输出 {}，录制 {}",
                         hz, modeSuffix(mode), fsmText(last_fsm), frame_id,
                         streaming ? "发送中" : "未发送", pose_output_enabled ? "开" : "关",
                         recording ? "录制中" : "未录制");
  stats_start = now;
  stats_cycles = 0;
}

// ---------------------------------------------------------------------------
// TeleopApp
// ---------------------------------------------------------------------------
TeleopApp::TeleopApp(const AppConfig& config) : impl_(std::make_unique<Impl>(config)) {}

TeleopApp::~TeleopApp() { impl_->shutdown(); }

void TeleopApp::shutdown() { impl_->shutdown(); }

bool TeleopApp::start() { return impl_->start(); }

void TeleopApp::run() { impl_->run(); }

void TeleopApp::requestStop() { impl_->requestStop(); }

void TeleopApp::requestAbort() { impl_->requestAbort(); }

}  // namespace wbc::app
