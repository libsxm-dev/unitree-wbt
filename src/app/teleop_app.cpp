// 职责：遥操作主程序（TeleopApp）——把 VR 输入、重定向、运控指令、末端控制与数据采集
// 串联成 50 Hz 的主循环。
//
// 线程结构见 include/app/teleop_app.h。本文件只占用主循环线程（以及析构时的当前线程）：
//   - 每周期读取 VR 快照与真实运控状态，处理按键，重定向并下发全身遥操作指令；
//   - 阻塞调用（运控客户端、语音播报、MCAP 写盘、图像拉流）都由各模块自己的工作线程完成。
//   - HTTP 接口的处理函数运行在 HTTP 自己的线程上：GET 在 HTTP 线程上读取状态
//     （get_fsm / get_record_state 读主循环刷新的镜像，无锁；get_voltage / get_task
//     读状态订阅或统计文件，用的锁主循环从不获取）；POST 把请求放进队列，由主循环在
//     本周期实时控制之后执行（每周期最多一条，与手柄按键走同一套逻辑），HTTP 线程在
//     自己的条件变量上等结果。
//     因此 HTTP 请求不会让主循环等待，也不会与主循环争抢任何锁。
//
// 状态：
//   - 本地模式跟随真实运控状态（rt/sportmodestate）：全身遥操作、走跑运控
//     （各运控的编号由 configs/robot.config 配置）；
//   - 遥操模式（_arm_loco / _robot / _smpl_stable / _smpl_fast）由命令行或左手 grip 单击决定；
//   - "姿态输出"开关由 B 键切换：关闭时冻结并重复发布最后一帧，录制同步暂停。
//
// 安全约定：真实运控状态未知时不发送任何遥操作指令与速度。
//
// 退出（Ctrl+C / SIGTERM）时 shutdown() 依次：停止 HTTP 接口 → 清零速度 → 停止遥操作发送流 →
// 机器人处于全身遥操作（或刚请求进入）时请求切回走跑运控并等待真实状态变化（最多 3 秒）→
// 末端下发走跑运控预设 → 保存正在录制的数据集 → 停止各工作线程。
// 收尾中的等待可以被第二个 Ctrl+C（requestAbort()）立即打断；切回走跑运控的等待除外
// （退出后机器人必须回到走跑运控）。

#include "app/teleop_app.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <ctime>
#include <deque>
#include <exception>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "api/api_server.h"
#include "app/vr_stream_bridge.h"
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
#include "retarget/pose82d.h"
#include "retarget/smpl_retarget.h"
#include "retarget/yaw_anchor.h"
#include "robot/dds.h"
#include "robot/loco_command.h"
#include "robot/robot_state.h"
#include "robot/teleop_publisher.h"
#include "robot/tts_worker.h"
#include "video/h2d_stereo_receiver.h"
#include "video/h2d_stereo_source.h"
#include "video/vr_stream.h"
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
// 退出时等待真实运控状态从全身遥操作变回走跑运控的最长时间，以及轮询间隔。
constexpr auto kExitFsmSwitchTimeout = std::chrono::seconds(3);
constexpr auto kExitFsmPollInterval = std::chrono::milliseconds(10);
// 收尾结束后留出的时间：让走跑运控的末端预设等最后几条指令真正发到机器人。
constexpr auto kFinalCommandGrace = std::chrono::milliseconds(200);
// 强制收尾（第二个 Ctrl+C）检查标志的间隔。
constexpr auto kAbortPollInterval = std::chrono::milliseconds(10);

// HTTP 接口：等待主循环处理一条命令的最长时间（主循环 50 Hz，正常一个周期内完成），
// 以及等待运控线程执行完状态切换的最长时间（运控客户端超时 1 秒，还可能排在上一条请求之后）。
constexpr auto kApiCommandTimeout = std::chrono::seconds(2);
constexpr auto kApiSwitchTimeout = std::chrono::seconds(3);
constexpr auto kApiPollInterval = std::chrono::milliseconds(10);
// HTTP 命令队列上限：主循环每周期只执行一条命令，同时排队的命令超过上限时新请求返回 555。
constexpr size_t kMaxApiCommands = 32;
// get_task 的 mcap 文件计数缓存时间：录制 / 删除由主循环立即标记为需要重新统计，
// 这个时间只覆盖"其它进程直接增删数据集文件"的情况。
constexpr auto kTaskCountTtl = std::chrono::seconds(1);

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

// teleop_version = old：旧版 Pose82D 协议（reference/82d.md）的协议判别字段与数据集里的动作名。
constexpr const char* kOldStreamName = "pico_smpl";
constexpr const char* kOldRecordName = "old";

// API.md 中的"蹲起切换"（wbc::kFsmSquatToggle，706）：每次请求都会切换一次（蹲下 / 站起），
// 不是一种稳定状态，不在 configs/robot.config 里配置（配置里写了会被拒绝）；
// 程序只把它当作"每次都要下发"的切换请求。

// head_cam_source = internal：合成头部双目帧的周期、单只眼睛停流的判定时间，
// 以及停流告警的间隔（每 300 个周期一条，约 10 秒）。
constexpr auto kHeadImagePeriod = std::chrono::milliseconds(33);
constexpr auto kHeadImageStaleTimeout = std::chrono::seconds(1);
constexpr uint64_t kHeadImageStaleLogInterval = 300;
// 运控客户端等待机器人回复超时的返回码（unitree::robot::UT_ROBOT_ERR_CLIENT_API_TIMEOUT）。
constexpr int kLocoClientTimeoutCode = 3104;

// 速度指令（m/s、m/s、rad/s）。
struct Velocity {
  double vx = 0.0;
  double vy = 0.0;
  double vyaw = 0.0;
};

// "切换类"操作的来源：手柄按键或 HTTP 接口。两者共用同一套处理逻辑，
// 只有日志前缀和"上一条 episode 仍在保存"时的处理不同：
// 按键会排队等保存完成后自动补做，HTTP 则直接返回失败，让调用方稍后重试。
enum class Source { Controller, Api };

const char* sourceLabel(Source source, const char* key) {
  return source == Source::Api ? "HTTP 接口" : key;
}

// 一次"切换类"操作的结果：按键只关心日志，HTTP 接口据此返回 200 / 555。
struct ActionResult {
  bool ok = false;
  bool state = false;       // 操作后的状态：是否录制中 / 姿态输出是否开启
  uint64_t request_id = 0;  // 运控状态切换：运控线程的请求序号（0 表示没有发出请求）
  std::string error;        // ok 为 false 时给调用方的原因
};

// HTTP 接口的一条命令。HTTP 线程只负责入队并等待结果，状态变更一律在主循环里执行，
// 因此 HTTP 线程不会与主循环争抢任何状态，也不会让主循环等待自己。
struct ApiCommand {
  enum class Kind { SwitchFsm, ToggleRecord, DeleteLast, TogglePause };

  Kind kind = Kind::TogglePause;
  int fsm = 0;  // SwitchFsm：目标运控状态

  // 以下字段由主循环在执行后填写，HTTP 线程在 done_mutex / done_cv 上等待。
  // 主循环在持有 done_mutex 的情况下检查 abandoned 并执行命令：HTTP 线程要么先放弃
  // （abandoned，命令不会被执行），要么等执行完成拿到结果（done），两者不会同时发生。
  std::mutex done_mutex;
  std::condition_variable done_cv;
  bool done = false;
  bool abandoned = false;
  bool ok = false;
  bool state = false;       // 操作后的状态：是否录制中 / 姿态输出是否开启
  uint64_t request_id = 0;  // SwitchFsm：运控线程的请求序号
  std::string error;        // ok 为 false 时给调用方的原因
};

// 统计目录里所有 .mcap 文件的数量（扩展名不区分大小写）。目录不存在或不可读时返回 0。
int countMcapFiles(const std::string& dir) {
  namespace fs = std::filesystem;
  std::error_code ec;
  int count = 0;
  for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) {
    std::error_code file_ec;
    if (!it->is_regular_file(file_ec) || file_ec) {
      continue;
    }
    std::string extension = it->path().extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (extension == ".mcap") {
      ++count;
    }
  }
  return count;
}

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
        old_protocol(in_config.robot_config.teleop_version == TeleopVersion::Old),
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

  // --- 按键与 HTTP 接口共用的操作 ---
  ActionResult requestFsmSwitch(int target, const std::optional<int>& fsm, Source source);
  ActionResult toggleRecording(const std::optional<int>& fsm, Source source);
  ActionResult deleteLastEpisode(Source source);
  ActionResult togglePoseOutput(Source source);

  // --- 录制请求（不阻塞主循环）---
  void retryPendingRecorderRequests();

  // --- HTTP 接口 ---
  // startApiServer / stopApiServer 与 processApiCommands / executeApiCommand 在主循环线程
  // （或 start() / shutdown() 的调用线程）上执行；其余方法运行在 HTTP 线程上，
  // 只读原子量或把命令交给主循环，绝不直接触碰主循环的状态。
  void startApiServer();
  void stopApiServer();
  std::shared_ptr<ApiCommand> enqueueApiCommand(ApiCommand::Kind kind, int fsm = 0);
  bool waitApiCommand(const std::shared_ptr<ApiCommand>& command,
                      std::chrono::milliseconds timeout);
  std::shared_ptr<ApiCommand> runApiCommand(ApiCommand::Kind kind, std::string& error, int fsm = 0);
  void processApiCommands(const std::optional<int>& fsm);
  void executeApiCommand(ApiCommand& command, const std::optional<int>& fsm);
  void refreshApiState(const std::optional<int>& fsm);
  api::FsmResult apiSwitchFsm(int target);
  api::FsmResult apiGetFsm() const;
  api::StateResult apiToggleRecord();
  api::StateResult apiGetRecordState() const;
  api::SimpleResult apiDeleteLast();
  api::StateResult apiTogglePause();
  api::VoltageResult apiGetVoltage() const;
  api::TaskResult apiGetTask();

  // --- 全身遥操作 ---
  void computeFrame();
  void publishFrame(const vr::VrSnapshot& snapshot, bool streaming);
  void submitRecording(const Velocity& velocity);
  void updateEndEffector(const vr::VrSnapshot& snapshot, bool streaming);
  void updateHand(hand::HandRetargeter& retargeter, const vr::HandState& state,
                  hand::HandSide side);

  // --- 速度 ---
  void applyVelocity(const Velocity& velocity, bool streaming);
  void releaseVelocity();

  // --- 头部双目相机（head_cam_source = internal）---
  void startHeadCamera();
  void stopHeadCamera();
  void headImageLoop();
  bool latestHeadImage(std::shared_ptr<const record::ImageFrame>& frame) const;

  // --- 状态 ---
  AppConfig config;
  TeleopMode mode;
  const bool old_protocol;  // teleop_version = old：旧版 Pose82D 协议
  int64_t start_unix_seconds = 0;
  std::atomic<bool> stop_requested{false};
  std::atomic<bool> abort_requested{false};  // 第二个 Ctrl+C：收尾中的等待立即结束
  bool started = false;
  bool shut_down = false;
  std::atomic<bool> shutting_down{false};  // shutdown() 已开始：保存回调不再播报

  // 模块对象。析构时在 shutdown() 里按依赖顺序显式释放。
  std::unique_ptr<robot::RobotStateMonitor> robot_state;
  std::unique_ptr<eef::HandStateMonitor> hand_state;
  eef::GripperValueTracker gripper_values;  // dex1 / dex1_internal 的夹爪值（逐侧保持最近一次有效值）
  std::unique_ptr<eef::HandController> hand_controller;
  std::unique_ptr<robot::TeleopPublisher> publisher;
  std::unique_ptr<robot::LocoCommandWorker> loco;
  std::unique_ptr<robot::TtsWorker> tts;
  std::unique_ptr<vr::XrServer> xr_server;
  std::unique_ptr<record::Recorder> recorder;
  std::unique_ptr<video::VrStreamPusher> vr_pusher;  // 仅 --stream_vr
  // head_cam_source = internal：按 H2D 的方法接收头部双目，并合成 1280×480 的头部双目 JPEG
  // 交给采集器（录制与 --stream_vr 都从采集器取头部双目）。
  std::unique_ptr<video::H2dStereoReceiver> stereo;
  bool head_services_switched = false;  // 本次运行改动了机器人上的视频服务（退出时不改回）
  std::thread head_image_thread;
  std::atomic<bool> head_image_running{false};
  mutable std::mutex head_image_mutex;
  std::shared_ptr<const record::ImageFrame> latest_head_image;  // head_image_mutex 保护
  std::unique_ptr<api::ApiServer> api_server;

  // HTTP 接口。
  std::atomic<bool> api_accepting{false};  // false：正在退出，新请求直接失败、等待中的请求立即放弃
  std::mutex api_queue_mutex;              // 只保护下面的队列，临界区是一次指针拷贝
  std::deque<std::shared_ptr<ApiCommand>> api_commands;  // 待主循环执行的命令
  // HTTP 线程读取的状态镜像：主循环每周期刷新一次，HTTP 线程只做无锁读取。
  // 镜像最多比机器人的真实状态落后一个主循环周期（20 ms）。
  std::atomic<int> api_fsm{0};
  std::atomic<bool> api_fsm_known{false};
  std::atomic<bool> api_recording{false};
  // get_task：数据集目录在启动时取一次（之后不变），mcap 文件计数由 HTTP 线程统计并缓存。
  // task_count_mutex 只在 HTTP 线程之间共享，主循环从不碰它；主循环在录制 / 删除后
  // 只把 task_count_dirty 置位，下一次 get_task 立即重新统计。
  std::string api_dataset_dir;
  std::atomic<bool> task_count_dirty{true};
  std::mutex task_count_mutex;
  int task_count = 0;
  SteadyClock::time_point task_count_time{};

  // 重定向。
  retarget::BodyResampler resampler{kLoopFrequencyHz};
  retarget::GmrRetargeter gmr;
  retarget::YawAnchor robot_yaw{retarget::YawAnchor::Axis::Z};  // _robot 根姿态（Z-up）
  retarget::YawAnchor smpl_yaw{retarget::YawAnchor::Axis::Y};   // _smpl_* 骨盆全局旋转（Y-up）
  retarget::YawAnchor old_yaw{retarget::YawAnchor::Axis::Z};    // 旧版协议根四元数（Z-up）的偏航锚定
  std::unique_ptr<hand::HandRetargeter> left_hand;
  std::unique_ptr<hand::HandRetargeter> right_hand;

  // 本地模式与按键状态。
  std::optional<int> last_fsm;                    // 上一次同步到的真实运控状态
  std::optional<int> pending_fsm;                 // 已请求、尚未生效的状态切换（X 键或 HTTP 接口）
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
  retarget::Pose82d old_base_frame{};             // 旧版协议：偏航锚定后、未叠加摇杆的 82 维 frame
  bool old_base_fresh = false;                    // 旧版协议：old_base_frame 来自暂停 / 断流之后新算出的帧
  std::vector<double> publish_frame;              // 本周期实际发布（并记录）的 frame
  bool old_mode_notice_logged = false;            // 旧版协议下忽略模式切换的提示只记一次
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
    hand_state = std::make_unique<eef::HandStateMonitor>(config.eef, RobotType::Wbc);
    hand_controller = eef::createHandController(config.eef, RobotType::Wbc);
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

    // 设备发现单播的网卡：--vr_net 指定时用它的，否则用 DDS 的网卡。
    xr_server = std::make_unique<vr::XrServer>(
        vr::kTcpPort, vr::kDiscoveryPort,
        config.vr_net.empty() ? config.network_interface : config.vr_net);
    if (!xr_server->start()) {
      WBC_LOG_ERROR(kLogTag, "VR 服务启动失败（端口 TCP {} / UDP {} 可能被占用）", vr::kTcpPort,
                             vr::kDiscoveryPort);
      return false;
    }

    record::RecorderConfig recorder_config;
    recorder_config.dataset_dir = config.dataset_dir;
    recorder_config.task_name = config.task_name;
    recorder_config.task_goal = config.task_goal;
    recorder_config.eef = config.eef;
    recorder_config.frequency = kRecordFrequencyHz;
    recorder = std::make_unique<record::Recorder>(recorder_config, *robot_state, *hand_state);
    api_dataset_dir = recorder->datasetDirectory();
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

    // 头部双目相机：usb = image_server（采集器的默认来源）；internal = H2D 的方法。
    if (config.robot_config.head_cam_source == HeadCamSource::Internal) {
      startHeadCamera();
    }

    // --stream_vr：头显连上遥操链路后，把采集器当前的头部双目 JPEG（usb = image_server，
    // internal = H2D 的方法）按 image_server 的 UDP 协议单播给头显（交换红蓝后重新编码，
    // 见 video/vr_stream.h）。头显被动监听，不需要发任何请求。
    if (config.stream_vr) {
      vr_pusher = std::make_unique<video::VrStreamPusher>(
          [this, last = std::shared_ptr<const record::ImageFrame>{}](
              std::vector<uint8_t>& jpeg) mutable {
            std::shared_ptr<const record::ImageFrame> frame;
            if (!recorder->latestImage(record::ImageId::HeadStereo, frame) || !frame ||
                frame->data.empty() ||
                (frame == last && frame->receive_time_ns == last->receive_time_ns)) {
              return false;  // 没有新帧
            }
            last = frame;
            return app::swapRedBlueJpeg(frame->data, jpeg);
          });
      if (!vr_pusher->start()) {
        WBC_LOG_WARN(kLogTag, "VR 视频推流未启动");
      }
    }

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
  startApiServer();
  logStartupInfo();
  // 启动时不播报任何语音（旧版 C++ 没有启动提示）：只保留录制开始 / 保存的提示。
  return true;
}

void TeleopApp::Impl::logStartupInfo() const {
  WBC_LOG_INFO(kLogTag,
               "运控编号（configs/robot.config，型号 {}）：走跑 {}，遥操 {}",
               config.robot_config.model, config.robot_config.walk_run, config.robot_config.teleop);
  if (config.robot_config.head_cam_source == HeadCamSource::Internal) {
    WBC_LOG_INFO(kLogTag, "头部双目相机：internal（H2D 的方法：stereo_patch_pc1 以 RTP/H.264 "
                          "推到本机 {} / {} 端口）",
                 video::StereoConfig{}.left_port, video::StereoConfig{}.right_port);
  } else {
    WBC_LOG_INFO(kLogTag, "头部双目相机：usb（image_server 推流，UDP 端口 {}）",
                 record::ImageStreamReceiver::kDefaultPort);
  }
  WBC_LOG_INFO(kLogTag, "按键：X 切换 {}/{}；Y 开始/结束录制（仅 {}）；A 删除上一条 episode；"
                        "B 暂停/恢复姿态输出{}",
               config.robot_config.walk_run, config.robot_config.teleop, config.robot_config.teleop,
               old_protocol ? "；左手 grip 单击无效（旧版协议只有一种指令格式）"
                            : "；左手 grip 单击切换遥操模式");
  if (old_protocol) {
    WBC_LOG_INFO(kLogTag,
                 "遥操作协议：old（Pose82D，name={}，frame {} 维；--name 与左手 grip 单击的模式切换不生效；"
                 "遥操模式下摇杆控制左右腕、不下发速度；数据集 actions.name=\"{}\"）",
                 kOldStreamName, retarget::kPose82dDims, kOldRecordName);
  } else {
    WBC_LOG_INFO(kLogTag, "遥操作协议：new；当前遥操模式 {}（frame {} 维）", modeSuffix(mode),
                 modeFrameSize(mode));
  }
  WBC_LOG_INFO(kLogTag, "末端 {}，末端控制方式 {}", toString(config.eef), toString(config.control_mode));
  WBC_LOG_INFO(kLogTag, "DDS 网卡 {}（域号 {}）；VR 端口 TCP {} / UDP 单播发现 {}（网卡 {}）；图像端口 UDP {}",
                        config.network_interface, robot::kDdsDomain, vr::kTcpPort,
                        vr::kDiscoveryPort, config.vr_net.empty() ? config.network_interface : config.vr_net,
                        record::ImageStreamReceiver::kDefaultPort);
  if (config.stream_vr) {
    WBC_LOG_INFO(kLogTag, "头部双目视频流将在头显连上后按 image_server 的 UDP 协议单播给头显（端口 {}）",
                 video::VrStreamPusher::kDefaultPort);
  }
  WBC_LOG_INFO(kLogTag, "数据集目录 {}，任务 {}（目标：{}），目标 episode 数 {}，采集帧率 {} Hz，"
                        "主循环 {} Hz",
                        config.dataset_dir, config.task_name, config.task_goal, config.total_episodes,
                        kRecordFrequencyHz, kLoopFrequencyHz);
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
    // 先停遥操作发送流，再处理运控状态：切换期间不能再有遥操作指令发到机器人。
    if (publisher) {
      publisher->stopStream();
    }

    // 机器人仍在全身遥操作时切回走跑运控。老版本退出时既不切运控也不下发走跑预设（只收拢末端），
    // 这里按需求显式请求切回走跑运控。其它编号（含备用走跑编号 802）与未知状态都不切换，
    // 避免在不确定时改变机器人状态。
    // 刚请求进入全身遥操作（X 键或 HTTP 接口）、真实状态还没变的窗口内按 Ctrl+C：机器人在途的请求
    // 是切到全身遥操作，退出时同样要把它切回走跑运控（运控线程"最新一次请求生效"，会覆盖排队中的请求）。
    const RobotConfig& ids = config.robot_config;
    const std::optional<int> fsm = robot_state ? robot_state->fsmId() : std::nullopt;
    const bool pending_teleop = pending_fsm.has_value() && ids.isTeleop(*pending_fsm);
    const bool need_back = (fsm.has_value() && ids.isTeleop(*fsm)) || pending_teleop;
    if (need_back) {
      if (!loco || !robot_state) {
        WBC_LOG_WARN(kLogTag, "退出：运控线程或状态订阅不可用，无法请求切回走跑运控 {}", ids.walk_run);
      } else {
        WBC_LOG_INFO(kLogTag, "退出：{}，请求切回走跑运控 {}",
                      pending_teleop ? "已请求进入全身遥操作（真实状态尚未变化）"
                                     : "机器人处于全身遥操作运控",
                      ids.walk_run);
        const uint64_t request_id = loco->requestFsmSwitch(ids.walk_run);
        pending_fsm.reset();
        if (request_id == 0) {
          WBC_LOG_WARN(kLogTag, "退出：运控线程未运行，无法请求切回走跑运控 {}", ids.walk_run);
        } else {
          const auto deadline = SteadyClock::now() + kExitFsmSwitchTimeout;
          bool switched = false;
          bool rejected = false;
          int reject_code = 0;
          while (true) {
            // 只有确认"我们的走跑运控请求已被运控线程执行"之后才能接受"已是走跑运控"：
            // X 键在途的遥操作请求会先把真实状态变成遥操，再被这次请求覆盖回走跑运控。
            const std::optional<robot::FsmSwitchResult> result = loco->lastSwitchResult();
            const bool executed = result.has_value() && result->request_id == request_id;
            // 机器人明确拒绝（返回码非 0）时继续等也没有意义：立即结束等待。
            if (executed && result->code != 0) {
              rejected = true;
              reject_code = result->code;
              break;
            }
            const std::optional<int> current = robot_state->fsmId();
            switched = executed && current.has_value() && ids.isWalkRun(*current);
            // 强制收尾（第二个 Ctrl+C）不会打断这里的等待：退出后机器人必须回到走跑运控。
            if (switched || SteadyClock::now() >= deadline) {
              break;
            }
            std::this_thread::sleep_for(kExitFsmPollInterval);
          }
          if (switched) {
            WBC_LOG_INFO(kLogTag, "退出：已切回走跑运控 {}", ids.walk_run);
          } else if (rejected) {
            WBC_LOG_WARN(kLogTag, "退出：机器人拒绝切换到走跑运控 {}（返回码 {}），停止等待",
                         ids.walk_run, reject_code);
          } else {
            WBC_LOG_WARN(kLogTag, "退出：未能确认切回走跑运控 {}（{} 秒内真实运控状态未变为 {}）",
                         ids.walk_run, kExitFsmSwitchTimeout.count(), ids.walk_run);
          }
        }
      }
    } else if (!fsm.has_value()) {
      WBC_LOG_WARN(kLogTag,
                   "退出：未收到 rt/sportmodestate，无法判断是否需要切回走跑运控，不切换运控状态");
    } else if (ids.isWalkRun(*fsm)) {
      WBC_LOG_INFO(kLogTag, "退出：已在走跑运控 {}，无需切换", *fsm);
    } else {
      WBC_LOG_WARN(kLogTag, "退出：当前运控状态 {} 不是 {}（遥操）/ {}（走跑），退出时不切换运控状态",
                   *fsm, ids.teleop, ids.walk_run);
    }

    // 无论切换是否成功，末端都进入走跑运控定义的预设状态（与旧版 apply_fsm_preset(801) 一致）。
    if (hand_controller) {
      hand_controller->applyFsmPreset(eef::FsmPreset::WalkRun);
      if (eef::isGripperEef(config.eef)) {
        WBC_LOG_INFO(kLogTag, "退出：夹爪没有预设，保持当前位置（eef={}）", toString(config.eef));
      } else {
        WBC_LOG_INFO(kLogTag, "退出：末端已下发走跑运控 {} 预设（eef={}）", ids.walk_run,
                     toString(config.eef));
      }
    }
  }

  // 机器人的收尾（停止遥操作发送流、切回走跑运控、末端预设）之后再停 HTTP 接口：
  // stop() 要等在途请求结束，卡住的连接最多拖 3 秒，不能让它挡在机器人收尾之前。
  // 正在等待主循环或运控线程的请求会立即放弃并返回 555；此后的请求随接口一起关闭。
  stopApiServer();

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
  if (vr_pusher) {
    vr_pusher->stop();  // 先停推流：帧来源（Recorder 的图像接收）随后才释放
  }
  if (xr_server) {
    xr_server->stop();
  }
  stopHeadCamera();  // internal：先停合成线程与双目接收，采集器随后才释放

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
  if (vr_pusher) {
    // 头显连上遥操链路后向它的 IP 推流，断开后停止。
    vr_pusher->setTarget(xr_server->hasClient() ? xr_server->clientIp() : std::string());
  }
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

  const RobotConfig& ids = config.robot_config;
  if (fsm.has_value() && ids.isTeleop(*fsm)) {
    handleTeleop(snapshot, streaming);
  } else if (fsm.has_value() && ids.isWalkRun(*fsm)) {
    handleWalkRun(snapshot, streaming);
  } else {
    releaseVelocity();  // 其它状态（含未知）下不保留任何速度指令
  }

  updateEdges(snapshot);
  // HTTP 命令放在本周期实时控制之后执行：命令里的文件操作（开始录制、删除 episode）
  // 不会推迟本周期 505 指令的下发；每周期最多一条，突发请求排队到后续周期。
  processApiCommands(fsm);
  refreshApiState(fsm);
  logStats();
}

void TeleopApp::Impl::syncFsm(const std::optional<int>& fsm) {
  if (!fsm.has_value() || fsm == last_fsm) {
    return;
  }
  // 启动时本地模式按走跑运控处理（与旧版一致）：首次收到走跑运控不触发副作用。
  const RobotConfig& ids = config.robot_config;
  const int previous = last_fsm.value_or(ids.walk_run);
  const bool first_sync = !last_fsm.has_value();
  last_fsm = fsm;
  pending_fsm.reset();
  if (!first_sync || previous != *fsm) {
    WBC_LOG_INFO(kLogTag, "运控状态变化: {} -> {}", previous, *fsm);
  }

  if (!ids.isTeleop(previous) && ids.isTeleop(*fsm)) {
    enterTeleop();
  } else if (ids.isTeleop(previous) && !ids.isTeleop(*fsm)) {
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
  old_yaw.resetAll();
  old_base_fresh = false;
  frame_valid = false;
  compute_once_while_paused = false;
  publisher->stopStream();
  hand_controller->applyFsmPreset(eef::FsmPreset::Teleop);  // 各末端的遥操预设（夹爪没有预设）
  WBC_LOG_INFO(kLogTag, "进入全身遥操作 {}：重定向状态已重置，首帧偏航记为 0",
               config.robot_config.teleop);
}

void TeleopApp::Impl::leaveTeleop(int new_fsm) {
  publisher->stopStream();
  frame_valid = false;
  compute_once_while_paused = false;
  pending_record_start = false;  // Y 键只在全身遥操作下有效：离开时丢弃尚未开始的录制请求
  velocity_held = false;
  loco->stopVelocity();
  const RobotConfig& ids = config.robot_config;
  if (ids.isWalkRun(new_fsm) || ids.isWalkRunAlt(new_fsm)) {
    hand_controller->applyFsmPreset(eef::FsmPreset::WalkRun);
  } else {
    if (eef::isGripperEef(config.eef)) {
      hand_controller->applyGripperValues(0.0, 0.0, true, true);  // 夹爪：triggerValue 0（按到底）= 闭合
    } else {
      hand_controller->applyTriggers(1.0, 1.0);  // 闭合
    }
  }
  WBC_LOG_INFO(kLogTag, "离开全身遥操作 {}：已停止发送并清零速度", ids.teleop);
}

void TeleopApp::Impl::expirePendingSwitch(const std::optional<int>& fsm) {
  // 只能等真实状态变化（syncFsm 清除标记）或 3 秒超时后清除。
  // 运控客户端返回非 0（超时、调用失败等）时，请求可能已经送到机器人并被执行，
  // 不能据此提前清除：退出流程靠这个标记判断"是否还有一条在途的全身遥操作请求"。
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
  // 走跑运控 → 全身遥操作；其它任何状态（含备用走跑编号 802、零力矩、阻尼、蹲起切换）→ 走跑运控。
  const RobotConfig& ids = config.robot_config;
  const int next = ids.isWalkRun(fsm.value_or(ids.walk_run)) ? ids.teleop : ids.walk_run;
  requestFsmSwitch(next, fsm, Source::Controller);
}

void TeleopApp::Impl::onBPressed() { togglePoseOutput(Source::Controller); }

void TeleopApp::Impl::onYPressed(const std::optional<int>& fsm) {
  toggleRecording(fsm, Source::Controller);
}

void TeleopApp::Impl::onAPressed() { deleteLastEpisode(Source::Controller); }

// X 键与 HTTP /switch_fsm 共用：请求切换运控状态。
// 切换本身由运控线程异步执行；这里只登记"已请求、等待真实状态变化"，
// 使 X 键在真实状态变化前不会重复请求，退出时也能知道是否要切回走跑运控。
// HTTP 调用方另外在 HTTP 线程上等待运控线程的执行结果（见 apiSwitchFsm）。
ActionResult TeleopApp::Impl::requestFsmSwitch(int target, const std::optional<int>& fsm,
                                               Source source) {
  const char* who = sourceLabel(source, "X 键");
  ActionResult result;
  // 失败时：按键记日志，HTTP 接口由调用方（apiSwitchFsm）记一条带原因的 warning。
  if (!fsm.has_value()) {
    if (source == Source::Controller) {
      WBC_LOG_WARN(kLogTag, "{}：尚未收到 rt/sportmodestate，忽略状态切换", who);
    }
    result.error = "尚未收到 rt/sportmodestate，无法切换运控状态";
    return result;
  }
  if (pending_fsm.has_value()) {
    if (source == Source::Controller) {
      WBC_LOG_DEBUG(kLogTag, "{}：已请求切换到 {}，等待真实状态变化，忽略本次请求", who,
                    *pending_fsm);
    }
    result.error = "已请求切换到 " + std::to_string(*pending_fsm) + "，请等待真实状态变化后再试";
    return result;
  }
  if (*fsm == target && target != kFsmSquatToggle) {
    // 机器人已经处于目标状态：不再下发切换请求（否则真实状态不会变化，
    // 待切换标记会白白保留 3 秒，期间 X 键与后续切换都会被忽略）。
    // 706 是"蹲起切换"，每次请求都要下发，不能跳过。
    WBC_LOG_INFO(kLogTag, "{}：已处于 {} 运控状态，无需切换", who, target);
    result.ok = true;
    return result;
  }
  result.request_id = loco->requestFsmSwitch(target);
  if (result.request_id == 0) {
    if (source == Source::Controller) {
      WBC_LOG_WARN(kLogTag, "{}：运控线程未运行，无法请求切换到 {}", who, target);
    }
    result.error = "运控线程未运行，无法切换运控状态";
    return result;
  }
  pending_fsm = target;
  pending_deadline = SteadyClock::now() + kFsmSwitchTimeout;
  WBC_LOG_INFO(kLogTag, "{}：请求切换运控状态 {} -> {}", who, *fsm, target);
  result.ok = true;
  return result;
}

// B 键与 HTTP /pause 共用：暂停 / 恢复姿态输出。
ActionResult TeleopApp::Impl::togglePoseOutput(Source source) {
  const char* who = sourceLabel(source, "B 键");
  ActionResult result;
  result.ok = true;
  if (pose_output_enabled) {
    pose_output_enabled = false;
    recorder->pause();
    robot_yaw.setOutputOffset(robot_yaw.outputYaw());
    smpl_yaw.setOutputOffset(smpl_yaw.outputYaw());
    old_yaw.setOutputOffset(old_yaw.outputYaw());
    old_base_fresh = false;
    resampler.reset();
    WBC_LOG_INFO(kLogTag, "{}：姿态输出已暂停，继续重复发布最后一帧", who);
    return result;
  }
  pose_output_enabled = true;
  recorder->requestResume();
  resampler.reset();
  gmr.reset();
  robot_yaw.reset();  // 锚点清空、输出偏航基准保留，恢复后从暂停前的偏航继续
  smpl_yaw.reset();
  old_yaw.reset();
  old_base_fresh = false;
  WBC_LOG_INFO(kLogTag, "{}：姿态输出已恢复", who);
  result.state = true;
  return result;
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
      task_count_dirty.store(true);
      WBC_LOG_INFO(kLogTag, "上一条 episode 已保存完成，开始录制");
      speak(kSpeechRecording);
    } else {
      WBC_LOG_ERROR(kLogTag, "开始录制失败");
    }
  }
  if (pending_record_delete) {
    pending_record_delete = false;
    if (recorder->deleteLastEpisode()) {
      task_count_dirty.store(true);
    } else {
      WBC_LOG_DEBUG(kLogTag, "没有可删除的 episode");
    }
  }
}

// Y 键与 HTTP /record 共用：开始 / 结束录制（仅在全身遥操作状态下有效）。
ActionResult TeleopApp::Impl::toggleRecording(const std::optional<int>& fsm, Source source) {
  const char* who = sourceLabel(source, "Y 键");
  const RobotConfig& ids = config.robot_config;
  ActionResult result;
  // 失败时：按键记日志，HTTP 接口由调用方（apiToggleRecord）记一条带原因的 warning。
  if (!fsm.has_value() || !ids.isTeleop(*fsm)) {
    if (source == Source::Controller) {
      WBC_LOG_DEBUG(kLogTag, "{}：仅在 {} 遥操状态下有效，当前 {}，忽略", who, ids.teleop,
                    fsmText(fsm));
    }
    result.state = recorder->isRecording();
    result.error = "仅在 " + std::to_string(ids.teleop) + " 遥操状态下可以开始或结束录制（当前 " +
                   fsmText(fsm) + "）";
    return result;
  }
  if (recorder->isRecording()) {
    // 立即返回，不阻塞主循环（505 指令继续下发）；保存完成后由回调播报 "Saved"。
    recorder->stop();
    pending_record_start = false;
    task_count_dirty.store(true);
    WBC_LOG_INFO(kLogTag, "{}：录制已停止，正在后台保存", who);
    result.ok = true;
    return result;
  }
  if (source == Source::Api) {
    // HTTP 调用方需要明确的结果：200 表示录制状态确实已经改变。
    // 上一条 episode 仍在保存时不代为排队（也不取消按键排队的请求），直接让调用方稍后重试。
    if (pending_record_start || recorder->isFinalizing()) {
      result.error = "上一条 episode 仍在保存，请稍后重试";
      return result;
    }
  } else if (pending_record_start) {
    pending_record_start = false;  // 再按一次 Y：取消尚未开始的录制请求
    WBC_LOG_INFO(kLogTag, "{}：已取消等待中的开始录制请求", who);
    result.ok = true;
    return result;
  } else if (recorder->isFinalizing()) {
    pending_record_start = true;
    WBC_LOG_INFO(kLogTag, "{}：上一条 episode 仍在保存，收尾完成后自动开始录制", who);
    result.ok = true;
    return result;
  }
  if (recorder->start()) {
    task_count_dirty.store(true);
    WBC_LOG_INFO(kLogTag, "{}：开始录制", who);
    speak(kSpeechRecording);
    result.ok = true;
    result.state = true;
    return result;
  }
  if (source == Source::Controller) {
    WBC_LOG_ERROR(kLogTag, "{}：开始录制失败", who);
  }
  result.error = "开始录制失败";
  return result;
}

// A 键与 HTTP /delete_last 共用：删除上一条已保存的 episode。
ActionResult TeleopApp::Impl::deleteLastEpisode(Source source) {
  const char* who = sourceLabel(source, "A 键");
  ActionResult result;
  // 失败时：按键记日志，HTTP 接口由调用方（apiDeleteLast）记一条带原因的 warning。
  if (recorder->isRecording()) {
    if (source == Source::Controller) {
      WBC_LOG_DEBUG(kLogTag, "{}：正在录制，不能删除上一条 episode", who);
    }
    result.error = "正在录制，不能删除上一条 episode";
    return result;
  }
  if (source == Source::Api) {
    // 与 /record 相同：保存未完成时不代为排队，直接让调用方稍后重试。
    if (pending_record_delete || recorder->isFinalizing()) {
      result.error = "上一条 episode 仍在保存，请稍后重试";
      return result;
    }
  } else if (recorder->isFinalizing()) {
    pending_record_delete = true;
    WBC_LOG_INFO(kLogTag, "{}：上一条 episode 仍在保存，收尾完成后自动删除", who);
    result.ok = true;
    return result;
  }
  if (!recorder->deleteLastEpisode()) {
    if (source == Source::Controller) {
      WBC_LOG_DEBUG(kLogTag, "{}：没有可删除的 episode", who);
    }
    result.error = "没有可删除的 episode";
    return result;
  }
  task_count_dirty.store(true);
  result.ok = true;
  return result;
}

void TeleopApp::Impl::onGripClick() {
  if (old_protocol) {
    // 旧版协议只有一种指令格式（pico_smpl），没有模式可切换。
    if (!old_mode_notice_logged) {
      old_mode_notice_logged = true;
      WBC_LOG_INFO(kLogTag, "teleop_version=old：全身遥操作只有一种指令格式，忽略左手 grip 单击的模式切换");
    }
    return;
  }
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
// HTTP 接口
// ---------------------------------------------------------------------------
// 线程约定（详见文件头）：
//   - GET 接口只读主循环刷新的原子镜像，不加锁、不等待；
//   - POST 接口把命令放进队列，由主循环在本周期实时控制之后执行（每周期最多一条），
//     HTTP 线程在命令自己的条件变量上等待结果——等待发生在 HTTP 线程上，
//     主循环只是执行后 notify 一下。

void TeleopApp::Impl::startApiServer() {
  api::ApiHandlers handlers;
  handlers.switch_fsm = [this](int target) { return apiSwitchFsm(target); };
  handlers.get_fsm = [this] { return apiGetFsm(); };
  handlers.toggle_record = [this] { return apiToggleRecord(); };
  handlers.get_record_state = [this] { return apiGetRecordState(); };
  handlers.delete_last = [this] { return apiDeleteLast(); };
  handlers.toggle_pause = [this] { return apiTogglePause(); };
  handlers.get_voltage = [this] { return apiGetVoltage(); };
  handlers.get_task = [this] { return apiGetTask(); };

  const api::ServerConfig server_config;  // 0.0.0.0:8085（API.md）
  api_accepting.store(true);
  api_server = std::make_unique<api::ApiServer>(std::move(handlers), server_config);
  if (!api_server->start()) {
    api_accepting.store(false);
    api_server.reset();
    WBC_LOG_ERROR(kLogTag, "HTTP 接口启动失败（无法监听 {}:{}），本次运行没有 HTTP 接口",
                  server_config.host, server_config.port);
    return;
  }
  WBC_LOG_INFO(kLogTag, "HTTP 接口已启动：http://{}:{}/api/wbc/...（接口说明见 API.md）",
                server_config.host, server_config.port);
}

void TeleopApp::Impl::stopApiServer() {
  // 先置标志：正在等待主循环或运控线程的请求会立刻放弃并返回 555，
  // 这样 stop() 里等待在途请求结束不会被拖长。
  api_accepting.store(false);
  if (!api_server) {
    return;
  }
  api_server->stop();  // 关闭监听并等待在途请求结束
  api_server.reset();
  WBC_LOG_INFO(kLogTag, "HTTP 接口已停止");
}

// 入队一条命令。队列锁只在指针入队 / 出队时短暂持有，HTTP 线程等待结果时不持有任何锁。
std::shared_ptr<ApiCommand> TeleopApp::Impl::enqueueApiCommand(ApiCommand::Kind kind, int fsm) {
  auto command = std::make_shared<ApiCommand>();
  command->kind = kind;
  command->fsm = fsm;
  std::lock_guard<std::mutex> lock(api_queue_mutex);
  if (!api_accepting.load()) {
    command->done = true;
    command->error = "程序正在退出，HTTP 接口不再接受请求";
    return command;
  }
  if (api_commands.size() >= kMaxApiCommands) {
    command->done = true;
    command->error = "HTTP 请求过多，请稍后重试";
    return command;
  }
  api_commands.push_back(command);
  return command;
}

// 在 HTTP 线程上等待主循环执行完命令。返回 false 表示命令没有被执行（超时或正在退出）。
bool TeleopApp::Impl::waitApiCommand(const std::shared_ptr<ApiCommand>& command,
                                     std::chrono::milliseconds timeout) {
  std::unique_lock<std::mutex> lock(command->done_mutex);
  const auto deadline = SteadyClock::now() + timeout;
  while (!command->done) {
    if (!api_accepting.load() || SteadyClock::now() >= deadline) {
      command->abandoned = true;  // 主循环不会再执行这条命令
      return false;
    }
    // 分片等待：即使错过主循环的 notify（比如主循环已经退出），也能及时看到放弃条件。
    command->done_cv.wait_for(lock, kApiPollInterval);
  }
  return true;
}

// 入队并等待：返回空指针表示主循环没有处理这条命令，此时 error 已填好原因。
std::shared_ptr<ApiCommand> TeleopApp::Impl::runApiCommand(ApiCommand::Kind kind,
                                                          std::string& error, int fsm) {
  const auto command = enqueueApiCommand(kind, fsm);
  if (!waitApiCommand(command, kApiCommandTimeout)) {
    error = api_accepting.load() ? "主循环未在 2 秒内处理请求"
                                 : "程序正在退出，HTTP 接口不再接受请求";
    return nullptr;
  }
  return command;
}

// 主循环每周期调用：按入队顺序执行一条命令，其余留在队列里等后续周期。
// 队列锁只用于取出一条命令；执行期间持有的是这条命令自己的 done_mutex
// （HTTP 线程等待时并不持有它），因此不会妨碍其它请求，也不会与其它命令互相等待。
void TeleopApp::Impl::processApiCommands(const std::optional<int>& fsm) {
  std::shared_ptr<ApiCommand> command;
  {
    std::lock_guard<std::mutex> lock(api_queue_mutex);
    if (api_commands.empty()) {
      return;
    }
    command = api_commands.front();
    api_commands.pop_front();
  }
  std::unique_lock<std::mutex> lock(command->done_mutex);
  if (command->abandoned) {
    command->done = true;  // 调用方已放弃：不执行
    return;
  }
  executeApiCommand(*command, fsm);
  command->done = true;
  lock.unlock();
  command->done_cv.notify_all();
}

void TeleopApp::Impl::executeApiCommand(ApiCommand& command, const std::optional<int>& fsm) {
  ActionResult result;
  switch (command.kind) {
    case ApiCommand::Kind::SwitchFsm:
      result = requestFsmSwitch(command.fsm, fsm, Source::Api);
      break;
    case ApiCommand::Kind::ToggleRecord:
      result = toggleRecording(fsm, Source::Api);
      break;
    case ApiCommand::Kind::DeleteLast:
      result = deleteLastEpisode(Source::Api);
      break;
    case ApiCommand::Kind::TogglePause:
      result = togglePoseOutput(Source::Api);
      break;
  }
  // HTTP 线程只有在 done_mutex 下看到 done 之后才会读取这些字段。
  command.ok = result.ok;
  command.state = result.state;
  command.request_id = result.request_id;
  command.error = result.error;
}

// 主循环每周期刷新 HTTP 线程读取的状态镜像（放在本周期所有状态变更之后）。
void TeleopApp::Impl::refreshApiState(const std::optional<int>& fsm) {
  if (fsm.has_value()) {
    api_fsm.store(*fsm);
    api_fsm_known.store(true);
  }
  api_recording.store(recorder->isRecording());
}

// POST /api/wbc/switch_fsm：请求切换运控状态，机器人接受后返回 200。
// 运控线程执行 SetFsmId 是阻塞调用（最长约 1 秒），这里在 HTTP 线程上等它的结果。
api::FsmResult TeleopApp::Impl::apiSwitchFsm(int target) {
  std::string error;
  const auto command = runApiCommand(ApiCommand::Kind::SwitchFsm, error, target);
  if (!command) {
    WBC_LOG_WARN(kLogTag, "HTTP 接口：切换到 {} 失败：{}", target, error);
    return {false, target, error};
  }
  if (!command->ok) {
    WBC_LOG_WARN(kLogTag, "HTTP 接口：切换到 {} 失败：{}", target, command->error);
    return {false, target, command->error};
  }
  if (command->request_id == 0) {
    return {true, target, {}};  // 机器人已经处于目标状态，没有下发切换请求
  }

  const auto deadline = SteadyClock::now() + kApiSwitchTimeout;
  while (api_accepting.load()) {
    const std::optional<robot::FsmSwitchResult> result = loco->lastSwitchResult();
    if (result.has_value() && result->request_id >= command->request_id) {
      if (result->request_id != command->request_id) {
        // 运控线程只执行最新一次请求：本次请求还没执行就被更新的请求覆盖了。
        error = "切换请求被更新的请求覆盖";
      } else if (!result->called) {
        error = "运控客户端调用失败";
      } else if (result->code == kLocoClientTimeoutCode) {
        // 请求已发出但没有在客户端超时内收到回复：机器人仍可能执行这次切换。
        error = "等待机器人响应超时（返回码 " + std::to_string(result->code) +
                "），机器人可能仍会执行切换，请以 get_fsm 为准";
      } else if (result->code != 0) {
        error = "机器人拒绝切换到 " + std::to_string(target) + "（返回码 " +
                std::to_string(result->code) + "）";
      } else {
        WBC_LOG_INFO(kLogTag, "HTTP 接口：运控状态已切换到 {}", target);
        return {true, target, {}};
      }
      WBC_LOG_WARN(kLogTag, "HTTP 接口：切换到 {} 失败：{}", target, error);
      return {false, target, error};
    }
    if (SteadyClock::now() >= deadline) {
      break;
    }
    std::this_thread::sleep_for(kApiPollInterval);
  }
  error = api_accepting.load() ? "等待运控线程执行切换超时" : "程序正在退出，HTTP 接口不再接受请求";
  WBC_LOG_WARN(kLogTag, "HTTP 接口：切换到 {} 失败：{}", target, error);
  return {false, target, error};
}

// GET /api/wbc/get_fsm：当前运控状态（rt/sportmodestate）。
api::FsmResult TeleopApp::Impl::apiGetFsm() const {
  if (!api_fsm_known.load()) {
    return {false, 0, "尚未收到 rt/sportmodestate"};
  }
  return {true, api_fsm.load(), {}};
}

// POST /api/wbc/record：开始 / 结束录制（等同于手柄 Y 键）。
api::StateResult TeleopApp::Impl::apiToggleRecord() {
  std::string error;
  const auto command = runApiCommand(ApiCommand::Kind::ToggleRecord, error);
  if (!command) {
    WBC_LOG_WARN(kLogTag, "HTTP 接口：开始 / 结束录制失败：{}", error);
    return {false, false, error};
  }
  if (!command->ok) {
    WBC_LOG_WARN(kLogTag, "HTTP 接口：开始 / 结束录制失败：{}", command->error);
    return {false, command->state, command->error};
  }
  return {true, command->state, {}};
}

// GET /api/wbc/get_record_state：是否正在录制。
api::StateResult TeleopApp::Impl::apiGetRecordState() const {
  return {true, api_recording.load(), {}};
}

// POST /api/wbc/delete_last：删除上一条已保存的 episode（等同于手柄 A 键）。
api::SimpleResult TeleopApp::Impl::apiDeleteLast() {
  std::string error;
  const auto command = runApiCommand(ApiCommand::Kind::DeleteLast, error);
  if (!command) {
    WBC_LOG_WARN(kLogTag, "HTTP 接口：删除上一条数据失败：{}", error);
    return {false, error};
  }
  if (!command->ok) {
    WBC_LOG_WARN(kLogTag, "HTTP 接口：删除上一条数据失败：{}", command->error);
    return {false, command->error};
  }
  return {true, {}};
}

// POST /api/wbc/pause：暂停 / 恢复姿态输出（等同于手柄 B 键）。
// 返回的 state：true 表示姿态输出已恢复，false 表示已暂停。
api::StateResult TeleopApp::Impl::apiTogglePause() {
  std::string error;
  const auto command = runApiCommand(ApiCommand::Kind::TogglePause, error);
  if (!command) {
    WBC_LOG_WARN(kLogTag, "HTTP 接口：暂停 / 恢复操作失败：{}", error);
    return {false, false, error};
  }
  if (!command->ok) {
    WBC_LOG_WARN(kLogTag, "HTTP 接口：暂停 / 恢复操作失败：{}", command->error);
    return {false, command->state, command->error};
  }
  return {true, command->state, {}};
}

// GET /api/wbc/get_voltage：电池电量百分比（rt/lf/bmsstate 的 soc）。
// 直接读状态订阅的最新值：这把锁只有电池话题的订阅回调线程会争用，主循环不读电量。
api::VoltageResult TeleopApp::Impl::apiGetVoltage() const {
  const std::optional<int> level = robot_state->batteryLevel();
  if (!level.has_value()) {
    return {false, 0, "尚未收到 rt/lf/bmsstate"};
  }
  if (*level < 0 || *level > 100) {
    // soc 是 uint8：正常是 0~100 的百分比，收到其它值时按数据异常处理，不伪造百分比。
    return {false, 0, "电池电量数据异常（soc=" + std::to_string(*level) + "）"};
  }
  return {true, *level, {}};
}

// GET /api/wbc/get_task：任务名、已采集的 episode 数量、目标数量。
// current 是数据集目录里所有 .mcap 文件的数量：目录扫描在 HTTP 线程上进行并缓存，
// 主循环不做任何文件操作（见 task_count_dirty 的说明）。
api::TaskResult TeleopApp::Impl::apiGetTask() {
  std::lock_guard<std::mutex> lock(task_count_mutex);
  const auto now = SteadyClock::now();
  if (task_count_dirty.exchange(false) || now - task_count_time >= kTaskCountTtl) {
    task_count = countMcapFiles(api_dataset_dir);
    task_count_time = now;
  }
  return {true, config.task_name, std::to_string(task_count),
          std::to_string(config.total_episodes), {}};
}

// ---------------------------------------------------------------------------
// 头部双目相机（head_cam_source = internal）
// ---------------------------------------------------------------------------
// 按 H2D 的方法接收头部双目（服务开关 + RTP/H.264），并把左右眼合成 image_server 头部双目那样
// 的一幅 1280×480 JPEG 交给采集器。合成时颜色保持原样（不做推给头显时的红蓝预交换），
// --stream_vr 仍由采集器取头部双目，再按头显 APP 的需要交换红蓝。
void TeleopApp::Impl::startHeadCamera() {
  // 服务开关（关闭 video_hub、设置接收端 IP、打开 stereo_patch_pc1）会改动机器人上的服务；
  // 没有机器人的离线测试跳过这一步，只在 5004 / 5006 端口接收。
#ifndef WBC_OFFLINE_TEST
  const bool switch_services = true;
#else
  const bool switch_services = false;
#endif
  // 无论接收是否启动都把采集器的头部双目来源切到本类：head_cam_source = internal 时头部双目
  // 只来自 H2D 的方法，接收失败就记为缺图，而不是悄悄退回 image_server 的头部双目。
  recorder->setHeadImageSource([this](std::shared_ptr<const record::ImageFrame>& frame) {
    return latestHeadImage(frame);
  });
  stereo = video::startH2dStereo(config.network_interface, switch_services);
  if (!stereo) {
    WBC_LOG_WARN(kLogTag, "头部双目相机（internal）未就绪，头部图像将缺失");
    return;
  }
  head_services_switched = switch_services;
  head_image_running.store(true);
  head_image_thread = std::thread([this] {
    // 线程里任何异常都不能冒出去（那会让整个进程 abort，机器人停在遥操状态）。
    try {
      headImageLoop();
    } catch (const std::exception& e) {
      WBC_LOG_ERROR(kLogTag, "头部双目合成线程异常退出: {}", e.what());
    } catch (...) {
      WBC_LOG_ERROR(kLogTag, "头部双目合成线程异常退出: 未知异常");
    }
  });
}

void TeleopApp::Impl::stopHeadCamera() {
  if (head_image_running.exchange(false) && head_image_thread.joinable()) {
    head_image_thread.join();
  }
  if (stereo) {
    stereo->stop();
    stereo.reset();
  }
  if (head_services_switched) {
    head_services_switched = false;
    WBC_LOG_WARN(kLogTag, "头部双目相机（internal）：机器人上的视频服务没有恢复——video_hub 仍为关闭，"
                          "stereo_patch_pc1 仍开启并把画面推到本机（与 h2d 模式相同，退出时不改回）");
  }
}

// 接收器不记录帧时间：用"解码帧数是否还在增长"判断每只眼睛是否存活，
// 停流后不再把最后一帧反复写进数据集（与 image_server 拉流的 1 秒超时一致）。
void TeleopApp::Impl::headImageLoop() {
  auto next = SteadyClock::now();
  auto last_left_change = next;
  auto last_right_change = next;
  uint64_t last_left_frames = 0;
  uint64_t last_right_frames = 0;
  uint64_t composed_left = 0;
  uint64_t composed_right = 0;
  uint64_t stale_logs = 0;
  while (head_image_running.load()) {
    next += kHeadImagePeriod;
    const auto now = SteadyClock::now();
    if (next < now) {
      next = now;
    }

    const video::StereoStats left = stereo->leftStats();
    const video::StereoStats right = stereo->rightStats();
    if (left.frames_decoded != last_left_frames) {
      last_left_frames = left.frames_decoded;
      last_left_change = now;
    }
    if (right.frames_decoded != last_right_frames) {
      last_right_frames = right.frames_decoded;
      last_right_change = now;
    }
    const bool left_alive = now - last_left_change <= kHeadImageStaleTimeout;
    const bool right_alive = now - last_right_change <= kHeadImageStaleTimeout;

    // 两只眼睛都存活且都出了新帧时才合成：一只眼睛停流后，另一只的新帧不再与冻结的旧帧拼在一起。
    if (left_alive && right_alive && left.frames_decoded != composed_left &&
        right.frames_decoded != composed_right) {
      auto frame = std::make_shared<record::ImageFrame>();
      if (app::composeHeadStereoJpeg(stereo->latestLeft(), stereo->latestRight(), frame->data,
                                     false)) {
        frame->receive_time_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
        std::lock_guard<std::mutex> lock(head_image_mutex);
        latest_head_image = std::move(frame);
        composed_left = left.frames_decoded;
        composed_right = right.frames_decoded;
      }
    } else if (!left_alive || !right_alive) {
      // 任一只眼睛停流：立即作废已合成的帧，采集器随之为黑图（不再把最后一帧再多保留 1 秒）。
      std::lock_guard<std::mutex> lock(head_image_mutex);
      latest_head_image.reset();
    }
    if ((!left_alive || !right_alive) && stale_logs++ % kHeadImageStaleLogInterval == 0) {
      WBC_LOG_WARN(kLogTag, "头部双目视频流（internal）超过 {} 秒没有新帧：左目 {}，右目 {}",
                   kHeadImageStaleTimeout.count(), left_alive ? "正常" : "停流",
                   right_alive ? "正常" : "停流");
    }
    std::this_thread::sleep_until(next);
  }
}

// 采集器取头部双目的入口：没有合成过帧，或最近一帧已超过 1 秒时返回 false。
bool TeleopApp::Impl::latestHeadImage(std::shared_ptr<const record::ImageFrame>& frame) const {
  std::lock_guard<std::mutex> lock(head_image_mutex);
  if (!latest_head_image) {
    return false;
  }
  const int64_t now_ns =
      std::chrono::duration_cast<std::chrono::nanoseconds>(SteadyClock::now().time_since_epoch())
          .count();
  if (now_ns - latest_head_image->receive_time_ns > record::ImageStreamReceiver::kStaleTimeoutNs) {
    return false;
  }
  frame = latest_head_image;
  return true;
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
// 走跑运控
// ---------------------------------------------------------------------------
void TeleopApp::Impl::handleWalkRun(const vr::VrSnapshot& snapshot, bool streaming) {
  applyVelocity(velocityFromSticks(snapshot), streaming);
}

// ---------------------------------------------------------------------------
// 全身遥操作
// ---------------------------------------------------------------------------
void TeleopApp::Impl::handleTeleop(const vr::VrSnapshot& snapshot, bool streaming) {
  // _arm_loco 可同时用摇杆行走：速度与姿态输出开关无关，每周期都下发。
  // 其余模式不保留速度指令，否则运控线程会按最后一次速度一直下发。
  // 旧版协议：遥操模式下摇杆控制左右腕（见 publishFrame），与旧版程序一致，不下发速度。
  Velocity velocity;
  if (old_protocol) {
    releaseVelocity();
  } else if (mode == TeleopMode::ArmLoco) {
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
    // 旧版协议：只用头显正在发送的数据计算新帧（刚进入遥操而头显没在发送、或中途断流时，
    // 不用残留在快照里的旧姿态生成一帧并拿它做偏航锚点，与旧版"等待新姿态"一致）。
    if (!old_protocol || streaming) {
      if (resampler.update(snapshot.body, body) && body.present) {
        computeFrame();
      }
    } else {
      old_base_fresh = false;
    }
  } else if (compute_once_while_paused) {
    // 暂停期间切换了遥操模式：按新模式补算一帧（用当前最新的人体数据，不经过重采样）。
    compute_once_while_paused = false;
    if (snapshot.body.present) {
      body = snapshot.body;
      computeFrame();
    }
  }

  publishFrame(snapshot, streaming);
  if (pose_output_enabled && frame_valid && publisher->active() && recorder->isRecording()) {
    submitRecording(velocity);
  }
  updateEndEffector(snapshot, streaming);
}

void TeleopApp::Impl::computeFrame() {
  bool ok = false;
  if (old_protocol) {
    // 旧版 Pose82D：24 个关节点在根坐标系中的位置 + 根四元数 + 左右腕 6 维。
    // 根四元数做偏航锚定（进入遥操后的首帧偏航记为 0），与旧版 processTeleopPose 一致。
    retarget::Pose82d pose = retarget::computePose82d(body);
    const Quat root = old_yaw.apply({pose[72], pose[73], pose[74], pose[75]});
    pose[72] = root.w;
    pose[73] = root.x;
    pose[74] = root.y;
    pose[75] = root.z;
    old_base_frame = pose;
    old_base_fresh = true;
    frame.assign(pose.begin(), pose.end());
    ok = true;
  } else switch (mode) {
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

void TeleopApp::Impl::publishFrame(const vr::VrSnapshot& snapshot, bool streaming) {
  if (!frame_valid) {
    return;
  }
  if (!publisher->active()) {
    // 旧版协议的 name 固定为 pico_smpl、frame 固定 82 维；新版协议的 name 带模式后缀。
    std::string name = kOldStreamName;
    bool started = false;
    if (old_protocol) {
      started = publisher->startStream(kOldStreamName, static_cast<size_t>(retarget::kPose82dDims));
    } else {
      name = std::string(kStreamPrefix) + std::to_string(start_unix_seconds) + "_" +
             std::to_string(++stream_seq) + modeSuffix(mode);
      started = publisher->startStream(name);
    }
    if (!started) {
      if (stream_failure_log.allow()) {
        WBC_LOG_ERROR(kLogTag, "开始发送 {} 失败（期间另有 {} 次失败未记录）", name,
                               stream_failure_log.takeSuppressed());
      }
      return;
    }
  }
  if (old_protocol) {
    // 摇杆偏置只在"姿态输出开启、头显正在发送、且这一帧是新算出来的"时按当前摇杆叠加；
    // 暂停（B 键 / /pause）或头显断流期间连同摇杆偏置一起冻结，原样重发上一拍的 frame
    // （旧版 processTeleopPose：stream_enabled 为 false 时直接返回 last_publish_pose_）。
    if (pose_output_enabled && streaming && old_base_fresh) {
      const double left_x = snapshot.left.present ? snapshot.left.axis_x : 0.0;
      const double left_y = snapshot.left.present ? snapshot.left.axis_y : 0.0;
      const double right_x = snapshot.right.present ? snapshot.right.axis_x : 0.0;
      const double right_y = snapshot.right.present ? snapshot.right.axis_y : 0.0;
      const retarget::Pose82d out = retarget::applyWristJoystick(old_base_frame, left_x, left_y,
                                                                  right_x, right_y);
      publish_frame.assign(out.begin(), out.end());
    }
  } else {
    publish_frame = frame;
  }
  // 暂停时同样走到这里：重复发布最后一帧，帧号照常递增。
  publisher->publish(publish_frame);
}

void TeleopApp::Impl::submitRecording(const Velocity& velocity) {
  if (old_protocol) {
    // 旧版协议：数据集里的动作名固定为 "old"，actions.frame 就是发布的 82 维 frame。
    recorder->submitFrame(kOldRecordName, publish_frame);
    return;
  }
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

void TeleopApp::Impl::updateEndEffector(const vr::VrSnapshot& snapshot, bool streaming) {
  if (eef::isGripperEef(config.eef)) {
    // dex1 / dex1_internal：夹爪按 xr_teleoperate 的控制律，由夹爪值连续控制。
    gripper_values.update(snapshot, config.control_mode, streaming);
    hand_controller->applyGripperValues(gripper_values.left(), gripper_values.right(),
                                        gripper_values.leftReady(), gripper_values.rightReady());
    return;
  }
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
                         hz, old_protocol ? kOldStreamName : modeSuffix(mode), fsmText(last_fsm), frame_id,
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
