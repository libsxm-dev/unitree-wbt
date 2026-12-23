// 职责：G1D / H2D 遥操作主程序（MobileTeleopApp）——手臂与头部关节（H2D）的 GMR 重定向、
// lowcmd 下发、底盘 / 升降立柱 / 腰部俯仰、末端控制与 unitree 格式数据采集，串成 50 Hz 的主循环。
//
// 线程结构见 include/app/mobile_teleop_app.h。本文件只占用主循环线程（以及 start() /
// shutdown() 的调用线程）：每周期读取 VR 快照，调用 GMR 重定向与摇杆映射，把目标交给各模块
// 自己的工作线程；HTTP 请求由 HTTP 线程入队，主循环每周期执行一条（见 api_command_queue.h）。
//
// G1D / H2D 没有运控，只有调试模式：程序直接下发 lowcmd，不切换任何运控模式。
//
// 安全约定：
//   - VR 未在发送数据时不更新手臂目标（保持上一条指令），底盘与立柱指令归零；
//   - 手臂与头部只由全身动捕数据驱动（GMR），与手柄 / 手部位姿无关；没有有效动捕时保持
//     上一条指令；
//   - 手臂开始跟随（首次收到动捕、动捕丢失后恢复、VR 恢复发送、暂停后恢复）时，指令在 3 秒内
//     从当前姿态平滑过渡到 GMR 的解，避免姿态突变时手臂猛甩；
//   - H2D 头部指令每周期最多变化 4 rad/s，头部电机另有 20 rad/s 的速度上限；
//   - 主循环超过 300 ms 没有更新目标时，底盘与立柱按零指令下发、腰部俯仰停止；
//   - lowstate 过期时手臂控制线程自行停止下发（见 ArmController）。

#include "app/mobile_teleop_app.h"

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <netinet/in.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

#include "api/api_server.h"
#include "app/api_command_queue.h"
#include "app/vr_stream_bridge.h"
#include "common/logging.h"
#include "common/rgb_image.h"
#include "eef/dex1_gripper_law.h"
#include "eef/hand_controller.h"
#include "eef/hand_state_monitor.h"
#include "hand/hand_retarget.h"
#include "manip/arm_controller.h"
#include "manip/arm_model.h"
#include "manip/arm_model_data.h"
#include "mobile/mobile_controller.h"
#include "mobile/stick_mapper.h"
#include "record/image_codec.h"
#include "record/image_stream.h"
#include "record/unitree_recorder.h"
#include "retarget/gmr_retarget.h"
#include "retarget/h2_gmr_retarget.h"
#include "robot/dds.h"
#include "robot/robot_state.h"
#include "robot/tts_worker.h"
#include "video/h2d_stereo_receiver.h"
#include "video/vr_stream.h"
#include "video/video_service_switcher.h"
#include "vr/vr_state.h"
#include "vr/xr_server.h"

namespace wbc::app {
namespace {

using SteadyClock = std::chrono::steady_clock;
using OrderedJson = nlohmann::ordered_json;

constexpr const char* kLogTag = "app";

// 主循环周期：50 Hz。
constexpr auto kLoopPeriod = std::chrono::milliseconds(20);
constexpr double kLoopPeriodSeconds = 0.02;
constexpr int kLoopFrequencyHz = 50;
constexpr int kRecordFrequencyHz = 30;
constexpr auto kStatsInterval = std::chrono::seconds(1);

// 手臂电机（lowstate / lowcmd 15..28）；头部电机仅 H2D 有（29 俯仰、30 偏航）。
constexpr int kFirstArmMotor = 15;
constexpr int kHeadPitchMotor = 29;
constexpr int kHeadYawMotor = 30;
// dex1 / dex1_internal 夹爪在 rt/lowcmd 中的电机（与 xr_teleoperate 的 G1_29_Internal_Dex1_JointIndex 一致）。
constexpr int kGripperLeftMotor = 31;
constexpr int kGripperRightMotor = 33;

// 手臂速度上限（rad/s）：与参考实现一致。
constexpr double kArmVelocityLimit = 30.0;
// 头部速度上限（rad/s）：控制器按"指令最多领先实测 速度上限 × 控制周期"限幅，它同时决定了头部电机
// 能给出的最大力矩 = kp × 领先量（kp = 40，控制周期 1/250 s）。
//   10 rad/s（领先 0.04 rad）只有 1.6 N·m，抬不起低头 23° 的头部，真机实测；
//   20 rad/s（领先 0.08 rad）只有 3.2 N·m，而头部低头到 0.81 rad 时重力矩实测约 3.2 N·m，
//   低头深了再抬头就抬不起来（要等手臂动起来把头带上去）。
//   50 rad/s（领先 0.20 rad）对应 8 N·m，留出两倍多的余量；头部电机额定力矩 50 N·m。
constexpr double kHeadVelocityLimit = 50.0;
// 开始跟随时的过渡时间：指令从当前姿态平滑过渡到 GMR 的解。
constexpr auto kEntryDuration = std::chrono::seconds(3);
// 全身动捕连续这么多帧（0.5 秒）无效才判定为丢失：单帧抖动只保持上一条指令，不触发重新过渡。
constexpr int kBodyLostFrames = 25;
// 全身动捕数据超过这么久没有到达（VR 端退出遥操）：下发一次全零 lowcmd，释放所有关节。
constexpr auto kMocapLostTimeout = std::chrono::seconds(3);
// H2D 头部指令的斜坡限速（rad/s）：GMR 的头部目标不做滤波，动捕重新捕获时可能跳变。
constexpr double kHeadSlewRate = 4.0;
// 腰部俯仰的最大角度（rad）：G1D 取参考实现的 2.3562；H2D 取 robotree 里 h2_d_flagship 模型的
// waist_pitch_joint 行程（-2..0 rad，关节轴为 -y，即俯身方向共 2 rad）。原先按 H2.urdf（另一个 H2 型号）
// 的 0.5236 限制，俯身到不了底。
constexpr double kG1DWaistPitchMax = 2.3562;
constexpr double kH2DWaistPitchMax = 2.0;
// 腰部俯仰指令最多领先实测角度的量（rad）：控制器能给出的最大力矩是 kp × 该值（kp = 1000）。
// 腰部俯仰不做重力补偿（用户指定），躯干要靠位置误差产生的力矩撑住：H2D 俯身到 2 rad 时重力矩约
// 78 N·m、1.5 rad 附近最大约 91 N·m（robotree 的 h2_d_flagship 模型），G1D 最大约 64 N·m。
// 两种机型都取 0.10，对应最大 100 N·m。（kp 500 时 0.10 只有 50 N·m，H2D 在约 0.47 rad 就撑不住了。）
constexpr double kG1DWaistPitchLead = 0.10;
constexpr double kH2DWaistPitchLead = 0.10;
// H2D 头部视频流超过这么久没有新帧，就不再把旧帧写进数据集。
constexpr auto kStereoStaleTimeout = std::chrono::seconds(1);
// 退出时回到启动姿态：目标以这个速度（最快关节，rad/s）匀速移向启动姿态，最长等待这么久。
constexpr double kHomingSpeed = 1.0;
constexpr auto kHomingTimeout = std::chrono::seconds(5);
constexpr auto kHomingPeriod = std::chrono::milliseconds(20);
constexpr double kHomingTolerance = 0.05;
// 目标到位、实测也进入容差后，再保持下发启动姿态这么久才停止下发：
// 关节跟随匀速轨迹有滞后，指令一停机器人会停在滞后的位置上。
constexpr auto kHomingSettle = std::chrono::milliseconds(300);

// 退出时留给语音线程播完 "Saved" 的最长时间、等待 episode 保存完成的最长时间。
constexpr auto kTtsDrainTimeout = std::chrono::seconds(2);
constexpr auto kEpisodeSaveTimeout = std::chrono::seconds(5);
constexpr auto kEpisodeSavePollInterval = std::chrono::milliseconds(10);
constexpr auto kAbortPollInterval = std::chrono::milliseconds(10);
// 收尾结束后留出的时间：让末端 801 预设等最后几条指令真正发到机器人。
constexpr auto kFinalCommandGrace = std::chrono::milliseconds(200);
// 图像转换线程的周期（与采集帧率一致）。
constexpr auto kImagePeriod = std::chrono::milliseconds(33);

// get_task 的 episode 计数缓存时间。
constexpr auto kTaskCountTtl = std::chrono::seconds(1);

// 语音提示（speaker_id 与全身遥操作一致）。
constexpr int kSpeakerId = 1;
constexpr const char* kSpeechRecording = "Recording";
constexpr const char* kSpeechSaved = "Saved";

// "切换类"操作的来源：手柄按键或 HTTP 接口。
enum class Source { Controller, Api };

const char* sourceLabel(Source source, const char* key) {
  return source == Source::Api ? "HTTP 接口" : key;
}

// 一次"切换类"操作的结果：按键只关心日志，HTTP 接口据此返回 200 / 555。
struct ActionResult {
  bool ok = false;
  bool state = false;  // 操作后的状态：是否录制中 / 手臂是否在跟随
  std::string error;   // ok 为 false 时给调用方的原因
};

// HTTP 命令种类。
constexpr int kApiToggleRecord = 1;
constexpr int kApiDeleteLast = 2;
constexpr int kApiTogglePause = 3;

// lowcmd 手臂控制配置：增益与参考实现一致（G1_29_ArmController / H2_ArmController）。
// 头部电机（仅 H2D）的增益取 40 / 1.5（用户指定）。
manip::ArmControllerConfig makeArmControllerConfig(RobotType robot, EefType eef) {
  manip::ArmControllerConfig config;
  for (int i = 0; i < manip::kArmDof; ++i) {
    config.arm_motors.push_back(kFirstArmMotor + i);
  }
  const bool g1d = (robot == RobotType::G1D);
  const double kp_arm = g1d ? 80.0 : 140.0;
  const double kd_arm = 3.0;
  const double kp_wrist = g1d ? 40.0 : 50.0;
  const double kd_wrist = g1d ? 1.5 : 2.0;
  for (int i = 0; i < manip::kArmDof; ++i) {
    const bool wrist = (i % 7) >= 4;  // 每条手臂的后三个关节是腕关节
    const size_t motor = static_cast<size_t>(kFirstArmMotor + i);
    config.kp[motor] = wrist ? kp_wrist : kp_arm;
    config.kd[motor] = wrist ? kd_wrist : kd_arm;
  }
  if (robot == RobotType::H2D) {
    config.head_motors = {kHeadPitchMotor, kHeadYawMotor};
    config.kp[static_cast<size_t>(kHeadPitchMotor)] = 40.0;
    config.kd[static_cast<size_t>(kHeadPitchMotor)] = 1.5;
    config.kp[static_cast<size_t>(kHeadYawMotor)] = 40.0;
    config.kd[static_cast<size_t>(kHeadYawMotor)] = 1.5;
  }
  if (eef == EefType::Dex1Internal) {
    // dex1_internal（内走线）：夹爪电机随 lowcmd 下发，增益与 xr_teleoperate 一致。
    // dex1（外走线）走 rt/dex1/{left,right}/cmd，不占用 lowcmd。
    config.gripper_motors = {kGripperLeftMotor, kGripperRightMotor};
    config.kp[static_cast<size_t>(kGripperLeftMotor)] = eef::Dex1GripperLaw::kKp;
    config.kp[static_cast<size_t>(kGripperRightMotor)] = eef::Dex1GripperLaw::kKp;
    config.kd[static_cast<size_t>(kGripperLeftMotor)] = eef::Dex1GripperLaw::kKd;
    config.kd[static_cast<size_t>(kGripperRightMotor)] = eef::Dex1GripperLaw::kKd;
  }
  config.control_dt = 1.0 / 250.0;
  config.velocity_limit = kArmVelocityLimit;
  config.head_velocity_limit = kHeadVelocityLimit;
  return config;
}

#ifndef WBC_OFFLINE_TEST
// 网卡名对应的 IPv4 地址；找不到时返回空串。
std::string interfaceIpv4(const std::string& name) {
  ifaddrs* list = nullptr;
  std::string ip;
  if (::getifaddrs(&list) == 0) {
    for (const ifaddrs* it = list; it != nullptr; it = it->ifa_next) {
      if (it->ifa_addr == nullptr || it->ifa_addr->sa_family != AF_INET || name != it->ifa_name) {
        continue;
      }
      char buffer[INET_ADDRSTRLEN] = {};
      const auto* address = reinterpret_cast<const sockaddr_in*>(it->ifa_addr);
      if (::inet_ntop(AF_INET, &address->sin_addr, buffer, sizeof(buffer)) != nullptr) {
        ip = buffer;
      }
      break;
    }
    ::freeifaddrs(list);
  }
  return ip;
}
#endif

// 解码一幅 JPEG 为 RGB 图像；失败返回空指针。
wbc::RgbImagePtr decodeRgb(const std::vector<uint8_t>& jpeg) {
  auto image = std::make_shared<wbc::RgbImage>();
  if (!record::decodeJpeg(jpeg.data(), jpeg.size(), image->width, image->height, image->rgb)) {
    return nullptr;
  }
  return image;
}

// 把头部双目并排的一幅 JPEG 按宽度拆成左右两幅；失败时两幅都保持为空。
void splitHeadStereo(const std::vector<uint8_t>& jpeg, wbc::RgbImagePtr& left, wbc::RgbImagePtr& right) {
  int width = 0;
  int height = 0;
  std::vector<uint8_t> rgb;
  if (!record::decodeJpeg(jpeg.data(), jpeg.size(), width, height, rgb) || width <= 0 ||
      width % 2 != 0 || height <= 0) {
    return;
  }
  const int half = width / 2;
  const size_t row_bytes = static_cast<size_t>(width) * 3;
  const size_t half_row_bytes = static_cast<size_t>(half) * 3;
  auto left_image = std::make_shared<wbc::RgbImage>();
  auto right_image = std::make_shared<wbc::RgbImage>();
  left_image->width = half;
  left_image->height = height;
  right_image->width = half;
  right_image->height = height;
  left_image->rgb.resize(half_row_bytes * static_cast<size_t>(height));
  right_image->rgb.resize(half_row_bytes * static_cast<size_t>(height));
  for (int y = 0; y < height; ++y) {
    const uint8_t* row = rgb.data() + static_cast<size_t>(y) * row_bytes;
    std::memcpy(left_image->rgb.data() + static_cast<size_t>(y) * half_row_bytes, row, half_row_bytes);
    std::memcpy(right_image->rgb.data() + static_cast<size_t>(y) * half_row_bytes, row + half_row_bytes,
                half_row_bytes);
  }
  left = left_image;
  right = right_image;
}

// 统计目录里名字包含 "episode_" 的子目录数量（即已采集的 episode 数）。
int countEpisodes(const std::string& dir) {
  namespace fs = std::filesystem;
  std::error_code ec;
  int count = 0;
  for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) {
    std::error_code entry_ec;
    if (it->is_directory(entry_ec) && !entry_ec &&
        it->path().filename().string().find("episode_") != std::string::npos) {
      ++count;
    }
  }
  return count;
}

// 数据集里一个关节块：qpos 有值，qvel / torque 为空数组。
OrderedJson jointBlock(const double* values, size_t count) {
  return OrderedJson{{"qpos", std::vector<double>(values, values + count)},
                     {"qvel", OrderedJson::array()},
                     {"torque", OrderedJson::array()}};
}

OrderedJson jointBlock(const std::vector<double>& values) {
  return jointBlock(values.data(), values.size());
}

template <size_t N>
OrderedJson jointBlock(const std::array<double, N>& values) {
  return jointBlock(values.data(), N);
}

}  // namespace

// ---------------------------------------------------------------------------
// MobileTeleopApp::Impl
// ---------------------------------------------------------------------------
struct MobileTeleopApp::Impl {
  explicit Impl(const AppConfig& in_config) : config(in_config) {}

  bool start();
  void run();
  void requestStop() { stop_requested.store(true); }
  void requestAbort() {
    abort_requested.store(true);
    if (mobile) {
      mobile->requestAbort();  // 腰部俯仰回零的等待立即结束
    }
  }
  void shutdown();

 private:
  // --- 生命周期 ---
  void startVideo();
  void stopVideo();
  void startApiServer();
  void stopApiServer();
  void logStartupInfo() const;
  void speak(const char* text) const;
  bool waitUnlessAborted(std::chrono::milliseconds total) const;
  bool homeToStartupPose();

  // --- 主循环各阶段 ---
  void step();
  void handleButtons(const vr::VrSnapshot& snapshot);
  void updateEdges(const vr::VrSnapshot& snapshot);
  void updateArms(const vr::VrSnapshot& snapshot, bool streaming);
  void updateMobileBase(const vr::VrSnapshot& snapshot, bool streaming);
  void updateEndEffector(const vr::VrSnapshot& snapshot, bool streaming);
  void updateHand(hand::HandRetargeter& retargeter, const vr::HandState& state, hand::HandSide side);
  void holdCurrentPose();
  void headToZeroWhenIdle();
  void beginEntryRamp(const std::array<double, manip::kArmDof>& measured);
  // 过渡期内把 target 平滑成 out；过渡结束时返回 true。
  bool applyEntryRamp(const std::array<double, manip::kArmDof>& target,
                      std::array<double, manip::kArmDof>& out);
  bool applyHeadEntryRamp(double pitch, double yaw, double& out_pitch, double& out_yaw);
  void retryPendingRecorderRequests();
  void submitRecording();
  void processApiCommands();
  void refreshApiState();
  void logStats();

  // --- 按键与 HTTP 接口共用的操作 ---
  ActionResult toggleRecording(Source source);
  ActionResult deleteLastEpisode(Source source);
  ActionResult togglePoseOutput();

  // --- HTTP 接口（运行在 HTTP 线程上）---
  api::StateResult apiToggleRecord();
  api::SimpleResult apiDeleteLast();
  api::StateResult apiTogglePause();
  api::StateResult apiGetRecordState() const;
  api::VoltageResult apiGetVoltage() const;
  api::TaskResult apiGetTask();

  // --- 图像转换线程 ---
  void imageLoop();
  void storeColors(const std::array<wbc::RgbImagePtr, 4>& colors);
  std::array<wbc::RgbImagePtr, 4> latestColors() const;

  // --- 状态 ---
  AppConfig config;
  std::atomic<bool> stop_requested{false};
  std::atomic<bool> abort_requested{false};
  std::atomic<bool> shutting_down{false};
  bool started = false;
  bool shut_down = false;

  // 模块对象。
  std::unique_ptr<robot::RobotStateMonitor> robot_state;
  std::unique_ptr<eef::HandStateMonitor> hand_state;
  eef::GripperValueTracker gripper_values;  // dex1 / dex1_internal 的夹爪值（逐侧保持最近一次有效值）
  std::unique_ptr<eef::HandController> hand_controller;
  std::unique_ptr<robot::TtsWorker> tts;
  std::unique_ptr<vr::XrServer> xr_server;
  std::unique_ptr<manip::ArmModel> arm_model;  // 重力补偿与腕部正运动学（连杆表由 URDF 生成）
  std::unique_ptr<manip::ArmController> arm_controller;
  std::unique_ptr<retarget::GmrRetargeter> g1_retargeter;    // 仅 G1D
  std::unique_ptr<retarget::H2GmrRetargeter> h2_retargeter;  // 仅 H2D
  std::unique_ptr<mobile::MobileController> mobile;
  std::unique_ptr<record::UnitreeRecorder> recorder;
  std::unique_ptr<record::ImageStreamReceiver> image_receiver;
  std::unique_ptr<video::H2dStereoReceiver> stereo;  // 仅 H2D
  std::unique_ptr<video::VrStreamPusher> vr_pusher;  // 仅 --stream_vr
  std::unique_ptr<api::ApiServer> api_server;
  std::unique_ptr<hand::HandRetargeter> left_hand;
  std::unique_ptr<hand::HandRetargeter> right_hand;

  // 图像转换线程与最新 RGB 帧（color_0..color_3）。
  std::thread image_thread;
  std::atomic<bool> image_running{false};
  mutable std::mutex colors_mutex;
  std::array<wbc::RgbImagePtr, 4> latest_colors{};
  // 头部双目流的存活判断（只在图像转换线程里读写）：解码帧数多久没有变化。
  uint64_t last_left_frames = 0;
  uint64_t last_right_frames = 0;
  SteadyClock::time_point last_left_change{};
  SteadyClock::time_point last_right_change{};
  uint64_t stereo_stale_logs = 0;

  // 手臂跟随。
  bool pose_output_enabled = true;  // B 键：暂停 / 恢复手臂跟随（录制同步暂停）
  bool body_lost = true;            // 全身动捕当前无效（启动时视为无效，首次收到后清除）
  bool mocap_seen = false;          // 是否收到过全身动捕数据
  bool released = false;            // 已因动捕数据超时下发过全零 lowcmd，等待数据恢复
  bool rehold = false;              // 数据刚恢复：这一周期若不能跟随，就改为保持当前姿态
  SteadyClock::time_point last_mocap_time{};  // 最近一次收到全身动捕数据的时刻
  int body_invalid_frames = 0;      // 连续无效的帧数（未丢失时计数）
  // 开始跟随时的一次性平滑过渡：从 entry_*_from（当时的实测姿态）过渡到 GMR 的解。
  bool entry_armed = true;          // 下一次开始跟随时需要重新过渡
  bool entry_active = false;
  bool head_entry_armed = true;
  bool head_entry_active = false;
  SteadyClock::time_point entry_start{};       // 手臂过渡的开始时刻
  SteadyClock::time_point head_entry_start{};  // 头部过渡的开始时刻（与手臂各自计时）
  std::array<double, manip::kArmDof> entry_from{};
  std::array<double, 2> head_entry_from{};
  std::array<double, 2> latest_head_command{};  // 最近一次下发的头部指令（斜坡限速用）
  bool head_command_valid = false;  // latest_head_command 是否已用实测姿态初始化过
  std::array<double, manip::kArmDof> latest_arm_action{};
  bool have_arm_action = false;
  std::array<double, 2> latest_head_action{};
  bool have_head_action = false;

  // 摇杆。
  mobile::StickMapper stick_mapper;
  mobile::StickInput latest_stick_input{};
  mobile::StickOutput latest_stick{};

  // 按键边沿与录制请求。
  bool y_down = false;
  bool a_down = false;
  bool b_down = false;
  bool pending_record_start = false;
  bool pending_record_delete = false;

  // HTTP 接口。
  ApiCommandQueue api_commands;
  std::atomic<bool> api_recording{false};
  std::string api_dataset_dir;
  std::atomic<bool> task_count_dirty{true};
  std::mutex task_count_mutex;  // 只在 HTTP 线程之间共享
  int task_count = 0;
  SteadyClock::time_point task_count_time{};

  // 诊断。
  int64_t cycle_count = 0;
  SteadyClock::time_point stats_start{};
  int64_t stats_cycles = 0;
};

// ---------------------------------------------------------------------------
// 生命周期
// ---------------------------------------------------------------------------
bool MobileTeleopApp::Impl::start() {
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
    hand_state = std::make_unique<eef::HandStateMonitor>(config.eef, config.robot);
    // dex1 / dex1_internal：夹爪值交给 lowcmd 手臂控制线程，由它按夹爪控制律写夹爪电机 31 / 33。
    hand_controller = eef::createHandController(
        config.eef, config.robot, [this](double left, double right, bool left_ready, bool right_ready) {
          arm_controller->setGripperValues(left, right, left_ready, right_ready);
        });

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

    // 视频服务切换可能要等 PC1 响应（HTTP 3 秒、DDS 10 秒超时），放在创建手臂控制之前完成。
    startVideo();

    // --stream_vr：头显连上遥操链路后，按 image_server 的 UDP 协议把头部双目视频流单播给头显
    // （见 video/vr_stream.h）。G1D 直接转发 image_server 推来的头部双目 JPEG；
    // H2D 把双目接收的两只眼睛拼成 1280×480 的 JPEG。头显被动监听，不需要发任何请求。
    if (config.stream_vr) {
      const bool h2d = config.robot == RobotType::H2D;
      vr_pusher = std::make_unique<video::VrStreamPusher>(
          [this, h2d, last = std::shared_ptr<const record::ImageFrame>{},
           last_left = wbc::RgbImagePtr{}, last_right = wbc::RgbImagePtr{}, seen_left = uint64_t{0},
           seen_right = uint64_t{0}, left_change = SteadyClock::time_point{},
           right_change = SteadyClock::time_point{}](std::vector<uint8_t>& jpeg) mutable {
            if (h2d) {
              if (!stereo) {
                return false;
              }
              // 某一只眼睛停流（超过 kStereoStaleTimeout 没有新解码帧）时不合成：
              // 否则头显会一直收到"一只眼睛静止、一只眼睛在动"的画面。
              const auto now = SteadyClock::now();
              const auto left_stats = stereo->leftStats();
              const auto right_stats = stereo->rightStats();
              if (left_change == SteadyClock::time_point{} ||
                  left_stats.frames_decoded != seen_left) {
                seen_left = left_stats.frames_decoded;
                left_change = now;
              }
              if (right_change == SteadyClock::time_point{} ||
                  right_stats.frames_decoded != seen_right) {
                seen_right = right_stats.frames_decoded;
                right_change = now;
              }
              if (now - left_change > kStereoStaleTimeout || now - right_change > kStereoStaleTimeout) {
                return false;
              }
              const wbc::RgbImagePtr left = stereo->latestLeft();
              const wbc::RgbImagePtr right = stereo->latestRight();
              if (!left || !right || (left == last_left && right == last_right)) {
                return false;  // 没有新帧
              }
              if (!app::composeHeadStereoJpeg(left, right, jpeg)) {
                return false;
              }
              last_left = left;
              last_right = right;
              return true;
            }
            std::shared_ptr<const record::ImageFrame> frame;
            if (!image_receiver ||
                !image_receiver->latestShared(record::ImageId::HeadStereo, frame) || !frame ||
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

    // 手臂模型：G1D 用 G1 的 URDF，H2D 用 H2 的 URDF（连杆表由 scripts/gen_arm_model.py 生成）。
    arm_model = std::make_unique<manip::ArmModel>(config.robot == RobotType::G1D
                                                      ? manip::arm_model_data::kG1
                                                      : manip::arm_model_data::kH2);
    if (config.robot == RobotType::G1D) {
      g1_retargeter = std::make_unique<retarget::GmrRetargeter>();
    } else {
      h2_retargeter = std::make_unique<retarget::H2GmrRetargeter>();
    }

    arm_controller = std::make_unique<manip::ArmController>(
        makeArmControllerConfig(config.robot, config.eef), *robot_state);
    if (!arm_controller->start()) {
      return false;
    }

    mobile::MobileConfig mobile_config;
    mobile_config.waist_pitch = config.use_waist;
    mobile_config.return_waist_pitch_on_stop = config.use_waist;
    mobile_config.waist_pitch_max =
        (config.robot == RobotType::H2D) ? kH2DWaistPitchMax : kG1DWaistPitchMax;
    mobile_config.waist_pitch_lead =
        (config.robot == RobotType::H2D) ? kH2DWaistPitchLead : kG1DWaistPitchLead;
    mobile = std::make_unique<mobile::MobileController>(mobile_config);
    if (!mobile->start()) {
      return false;
    }

    record::UnitreeRecorderConfig recorder_config;
    recorder_config.dataset_dir = config.dataset_dir;
    recorder_config.task_name = config.task_name;
    recorder_config.task_goal = config.task_goal;
    recorder_config.frequency = kRecordFrequencyHz;
    recorder = std::make_unique<record::UnitreeRecorder>(recorder_config);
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
    api_dataset_dir = recorder->datasetDirectory();

    if (config.control_mode == ControlMode::Hand) {
      hand::HandKind kind = hand::HandKind::Dex3;
      if (eef::handKindFor(config.eef, kind)) {
        left_hand = std::make_unique<hand::HandRetargeter>(kind, hand::HandSide::Left);
        right_hand = std::make_unique<hand::HandRetargeter>(kind, hand::HandSide::Right);
      } else {
        WBC_LOG_WARN(kLogTag, "末端 {} 不支持手势重映射，手势控制不会下发任何指令",
                     toString(config.eef));
      }
    }
  } catch (const std::exception& e) {
    WBC_LOG_ERROR(kLogTag, "创建模块对象失败: {}", e.what());
    return false;
  }

  started = true;
  startApiServer();
  logStartupInfo();
  return true;
}

// 启动图像接收：腕部（与全身遥操作相同的 image_server 推流）与 H2D 头部双目流。
void MobileTeleopApp::Impl::startVideo() {
  image_receiver = std::make_unique<record::ImageStreamReceiver>();
  if (!image_receiver->start()) {
    WBC_LOG_WARN(kLogTag, "图像服务拉流未启动，腕部图像将缺失");
    image_receiver.reset();
  }

  if (config.robot == RobotType::H2D) {
    // 头部双目推流：关闭 video_hub → 把接收端 IP 设为本机 → 打开（必要时重启）stereo_patch_pc1。
    #ifndef WBC_OFFLINE_TEST
    video::VideoServiceSwitcher switcher;
    if (!switcher.disableVideoHub()) {
      WBC_LOG_WARN(kLogTag, "关闭 video_hub 服务失败，头部双目推流可能受影响");
    }
    const std::string ip = interfaceIpv4(config.network_interface);
    bool changed = false;
    if (ip.empty()) {
      WBC_LOG_WARN(kLogTag, "找不到网卡 {} 的 IPv4 地址，跳过推流接收端 IP 的配置",
                   config.network_interface);
    } else if (!switcher.setReceiverIp(ip, &changed)) {
      WBC_LOG_WARN(kLogTag, "把推流接收端 IP 设为 {} 失败", ip);
    }
    if (changed && !switcher.disableStereoPatch()) {
      WBC_LOG_WARN(kLogTag, "重启 stereo_patch_pc1 前关闭服务失败");
    }
    if (!switcher.enableStereoPatch()) {
      WBC_LOG_WARN(kLogTag, "打开 stereo_patch_pc1 服务失败，头部双目图像将缺失");
    }
    #endif
    stereo = std::make_unique<video::H2dStereoReceiver>(video::StereoConfig{});
    if (!stereo->start()) {
      WBC_LOG_WARN(kLogTag, "H2D 头部双目视频流接收未启动，头部图像将缺失");
      stereo.reset();
    }
  }

  image_running.store(true);
  image_thread = std::thread([this] { imageLoop(); });
}

void MobileTeleopApp::Impl::stopVideo() {
  if (image_running.exchange(false) && image_thread.joinable()) {
    image_thread.join();
  }
  if (stereo) {
    stereo->stop();
  }
  if (image_receiver) {
    image_receiver->stop();
  }
}

void MobileTeleopApp::Impl::startApiServer() {
  api::ApiHandlers handlers;
  handlers.toggle_record = [this] { return apiToggleRecord(); };
  handlers.get_record_state = [this] { return apiGetRecordState(); };
  handlers.delete_last = [this] { return apiDeleteLast(); };
  handlers.toggle_pause = [this] { return apiTogglePause(); };
  handlers.get_voltage = [this] { return apiGetVoltage(); };
  handlers.get_task = [this] { return apiGetTask(); };
  // switch_fsm / get_fsm 不注册：G1D / H2D 没有运控，这两个接口返回 555"接口不可用"。

  const api::ServerConfig server_config;  // 0.0.0.0:8085（API.md）
  api_commands.setAccepting(true);
  api_server = std::make_unique<api::ApiServer>(std::move(handlers), server_config);
  if (!api_server->start()) {
    api_commands.setAccepting(false);
    api_server.reset();
    WBC_LOG_ERROR(kLogTag, "HTTP 接口启动失败（无法监听 {}:{}），本次运行没有 HTTP 接口",
                  server_config.host, server_config.port);
    return;
  }
  WBC_LOG_INFO(kLogTag, "HTTP 接口已启动：http://{}:{}/api/wbc/...（接口说明见 API.md）",
               server_config.host, server_config.port);
}

void MobileTeleopApp::Impl::stopApiServer() {
  api_commands.setAccepting(false);
  if (!api_server) {
    return;
  }
  api_server->stop();
  api_server.reset();
  WBC_LOG_INFO(kLogTag, "HTTP 接口已停止");
}

void MobileTeleopApp::Impl::logStartupInfo() const {
  WBC_LOG_INFO(kLogTag, "遥操模式 {}：手臂{}由全身动捕经 GMR 解算后以 lowcmd 下发；没有运控（无 FSM）",
               toString(config.robot),
               config.robot == RobotType::H2D ? (config.use_head ? "与头部关节" : "关节（头部保持 0 位）")
                                              : "关节");
  WBC_LOG_INFO(kLogTag, "按键：Y 开始/结束录制；A 删除上一条 episode；B 暂停/恢复手臂跟随与录制");
  WBC_LOG_INFO(kLogTag, "摇杆：左摇杆前后 = 底盘前进/后退，左摇杆左右 = 底盘旋转；"
                        "右摇杆前后 = 立柱升降，右摇杆左右 = 腰部俯仰（{}）",
               config.use_waist ? "已启用" : "未启用（--use_waist）");
  WBC_LOG_INFO(kLogTag, "末端 {}，末端控制方式 {}；DDS 网卡 {}；VR 端口 TCP {} / UDP 单播发现 {}",
               toString(config.eef), toString(config.control_mode), config.network_interface,
               vr::kTcpPort, vr::kDiscoveryPort);
  if (config.stream_vr) {
    WBC_LOG_INFO(kLogTag, "头部双目视频流将在头显连上后按 image_server 的 UDP 协议单播给头显（端口 {}）",
                 video::VrStreamPusher::kDefaultPort);
  }
  WBC_LOG_INFO(kLogTag, "数据集目录 {}，任务 {}（目标：{}），目标 episode 数 {}，采集帧率 {} Hz，"
                        "主循环 {} Hz",
               config.dataset_dir, config.task_name, config.task_goal, config.total_episodes,
               kRecordFrequencyHz, kLoopFrequencyHz);
}

void MobileTeleopApp::Impl::speak(const char* text) const {
  if (tts) {
    tts->speak(text, kSpeakerId);
  }
}

// 手臂（与头部）回到启动姿态：目标从当前实测姿态出发，以 kHomingSpeed 匀速移向启动姿态。
// 目标是按时间积分的轨迹（不依赖关节跟随的快慢）；目标走完、实测关节角进入容差后再保持一小段时间才算到位。
bool MobileTeleopApp::Impl::homeToStartupPose() {
  std::array<double, manip::kArmDof> target{};
  if (!arm_controller->currentArmQ(target)) {
    return false;
  }
  const bool has_head = config.robot == RobotType::H2D;
  std::array<double, 2> head{};
  if (has_head) {
    arm_controller->currentMotorQ(kHeadPitchMotor, head[0]);
    arm_controller->currentMotorQ(kHeadYawMotor, head[1]);
  }
  const std::array<double, manip::kArmDof>& goal = arm_controller->startupArmQ();
  // 没有 --use-head 时头部始终去 0 位（启动回位与退出回位也一样），不回到启动时的实测姿态。
  const std::array<double, 2> head_goal =
      config.use_head ? arm_controller->startupHeadQ() : std::array<double, 2>{0.0, 0.0};
  const double step = kHomingSpeed * std::chrono::duration<double>(kHomingPeriod).count();
  const auto deadline = SteadyClock::now() + kHomingTimeout;
  bool arrived = false;
  SteadyClock::time_point arrived_at{};

  while (!abort_requested.load() && SteadyClock::now() < deadline) {
    double max_delta = 0.0;
    for (int i = 0; i < manip::kArmDof; ++i) {
      max_delta = std::max(max_delta, std::fabs(goal[static_cast<size_t>(i)] - target[static_cast<size_t>(i)]));
    }
    if (has_head) {
      for (size_t i = 0; i < 2; ++i) {
        max_delta = std::max(max_delta, std::fabs(head_goal[i] - head[i]));
      }
    }
    if (max_delta > 1e-9) {
      const double scale = std::min(1.0, step / max_delta);
      for (int i = 0; i < manip::kArmDof; ++i) {
        const size_t index = static_cast<size_t>(i);
        target[index] += (goal[index] - target[index]) * scale;
      }
      for (size_t i = 0; i < 2; ++i) {
        head[i] += (head_goal[i] - head[i]) * scale;
      }
    }
    std::array<double, manip::kArmDof> tau{};
    arm_model->gravityTorque(target, tau, mobile->waistPitchQ());  // 前馈按回位轨迹上的姿态计算，否则到位会有偏差
    arm_controller->setArmTarget(target, tau);
    if (has_head) {
      arm_controller->setHeadTarget(head[0], head[1]);
    }

    // 目标轨迹已走完（max_delta 不超过一步）且实测进入容差，才算到位；到位后保持 kHomingSettle 再返回。
    const bool target_reached = max_delta <= step;
    std::array<double, manip::kArmDof> measured{};
    if (arm_controller->currentArmQ(measured)) {
      arrived = target_reached;
      for (int i = 0; i < manip::kArmDof; ++i) {
        arrived = arrived && std::fabs(measured[static_cast<size_t>(i)] -
                                       goal[static_cast<size_t>(i)]) < kHomingTolerance;
      }
      if (has_head && arrived) {
        for (size_t i = 0; i < 2; ++i) {
          double q = 0.0;
          arm_controller->currentMotorQ(i == 0 ? kHeadPitchMotor : kHeadYawMotor, q);
          arrived = arrived && std::fabs(q - head_goal[i]) < kHomingTolerance;
        }
      }
      if (arrived) {
        if (arrived_at == SteadyClock::time_point{}) {
          arrived_at = SteadyClock::now();
        } else if (SteadyClock::now() - arrived_at >= kHomingSettle) {
          return true;
        }
      } else {
        arrived_at = SteadyClock::time_point{};
      }
    }
    std::this_thread::sleep_for(kHomingPeriod);
  }
  return false;
}

bool MobileTeleopApp::Impl::waitUnlessAborted(std::chrono::milliseconds total) const {
  const auto deadline = SteadyClock::now() + total;
  while (!abort_requested.load()) {
    const auto now = SteadyClock::now();
    if (now >= deadline) {
      return true;
    }
    std::this_thread::sleep_for(std::min<std::chrono::nanoseconds>(
        deadline - now, std::chrono::duration_cast<std::chrono::nanoseconds>(kAbortPollInterval)));
  }
  return false;
}

void MobileTeleopApp::Impl::run() {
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
  WBC_LOG_INFO(kLogTag, "主循环已退出，共运行 {} 个周期", cycle_count);
}

void MobileTeleopApp::Impl::shutdown() {
  if (shut_down) {
    return;
  }
  shut_down = true;
  shutting_down.store(true);
  stop_requested.store(true);

  // 第一件事：底盘与立柱立即归零、腰部俯仰停止。主循环可能已经不再运行，
  // 而下半身控制线程会继续按最后的指令下发。
  if (mobile) {
    mobile->setChassisVelocity(0.0, 0.0);
    mobile->setLiftSpeed(0.0);
    mobile->setWaistPitchDirection(0.0);
  }

  // 机器人的收尾不能被 HTTP 接口拖住：stop() 要等在途请求结束，卡住的连接最多拖 3 秒。
  // 正在等待主循环的请求会立即放弃并返回 555。
  stopApiServer();

  // 手臂（与头部）回到启动姿态；强制收尾（第二个 Ctrl+C）时放弃等待。
  // 启动中途失败（手臂控制线程已启动）时只停线程。
  if (arm_controller) {
    if (started) {
      if (homeToStartupPose()) {
        WBC_LOG_INFO(kLogTag, "退出：手臂已回到启动姿态");
      } else if (abort_requested.load()) {
        WBC_LOG_WARN(kLogTag, "收到强制收尾请求，放弃等待手臂回到启动姿态");
      } else {
        WBC_LOG_WARN(kLogTag, "手臂未在 {} 秒内回到启动姿态", kHomingTimeout.count());
      }
    }
    arm_controller->stop();
    if (started) {
      WBC_LOG_INFO(kLogTag, "已停止下发 lowcmd");
    }
  }

  // 腰部俯仰（若启用）抬回 0，然后停止下半身线程；强制收尾时回零的等待立即结束。
  if (mobile) {
    mobile->stop();
  }

  // 启动失败（未进入主循环）时不对末端做任何动作。
  if (started) {
    // 末端回到全身遥操作中 801 运控定义的末端状态。
    if (hand_controller) {
      hand_controller->applyFsmPreset(robot::kFsmWalkRun);
      if (eef::isGripperEef(config.eef)) {
        WBC_LOG_INFO(kLogTag, "退出：夹爪没有预设，保持当前位置（eef={}）", toString(config.eef));
      } else {
        WBC_LOG_INFO(kLogTag, "退出：末端已下发 801 预设（eef={}）", toString(config.eef));
      }
    }

    if (recorder && recorder->isRecording()) {
      WBC_LOG_INFO(kLogTag, "退出时仍在录制，保存当前 episode");
      recorder->stop();
      const auto deadline = SteadyClock::now() + kEpisodeSaveTimeout;
      while (!recorder->episodeSaved() && !abort_requested.load() && SteadyClock::now() < deadline) {
        std::this_thread::sleep_for(kEpisodeSavePollInterval);
      }
      if (recorder->episodeSaved()) {
        speak(kSpeechSaved);
        waitUnlessAborted(kTtsDrainTimeout);
      } else if (abort_requested.load()) {
        WBC_LOG_WARN(kLogTag, "收到强制收尾请求，放弃等待 episode 保存完成");
      } else {
        WBC_LOG_WARN(kLogTag, "episode 未在 {} 秒内保存完成", kEpisodeSaveTimeout.count());
      }
    }
  }

  if (tts) {
    tts->stop();
  }
  if (vr_pusher) {
    vr_pusher->stop();  // 先停推流：帧来源随后才释放
  }
  if (xr_server) {
    xr_server->stop();
  }
  stopVideo();
  recorder.reset();

  // DDS 实体（状态订阅、指令发布、运控与语音客户端）故意不关闭、不析构：
  // 与全身遥操作相同，CycloneDDS 在"关闭实体时回调仍在执行"时会断言并 abort。
  if (started) {
    std::this_thread::sleep_for(kFinalCommandGrace);
  }
  WBC_LOG_INFO(kLogTag, "各工作线程与 VR 服务已停止");
}

// ---------------------------------------------------------------------------
// 主循环
// ---------------------------------------------------------------------------
void MobileTeleopApp::Impl::step() {
  const vr::VrSnapshot snapshot = xr_server->snapshot();
  const bool streaming = xr_server->isStreaming();
  if (vr_pusher) {
    // 头显连上遥操链路后向它的 IP 推流，断开后停止。
    vr_pusher->setTarget(xr_server->hasClient() ? xr_server->clientIp() : std::string());
  }
  ++cycle_count;

  retryPendingRecorderRequests();
  if (streaming) {
    handleButtons(snapshot);
  }
  updateArms(snapshot, streaming);
  updateMobileBase(snapshot, streaming);
  updateEndEffector(snapshot, streaming);
  updateEdges(snapshot);
  submitRecording();
  processApiCommands();
  refreshApiState();
  logStats();
}

// ---------------------------------------------------------------------------
// 按键（Y / A / B 与全身遥操作一致；X 与左手 grip 没有作用）
// ---------------------------------------------------------------------------
void MobileTeleopApp::Impl::handleButtons(const vr::VrSnapshot& snapshot) {
  const bool y = snapshot.left.present && snapshot.left.secondary_button;
  const bool a = snapshot.right.present && snapshot.right.primary_button;
  const bool b = snapshot.right.present && snapshot.right.secondary_button;
  if (y && !y_down) {
    toggleRecording(Source::Controller);
  }
  if (a && !a_down) {
    deleteLastEpisode(Source::Controller);
  }
  if (b && !b_down) {
    togglePoseOutput();
  }
}

void MobileTeleopApp::Impl::updateEdges(const vr::VrSnapshot& snapshot) {
  y_down = snapshot.left.present && snapshot.left.secondary_button;
  a_down = snapshot.right.present && snapshot.right.primary_button;
  b_down = snapshot.right.present && snapshot.right.secondary_button;
}

// Y 键与 HTTP /record 共用：开始 / 结束录制。
ActionResult MobileTeleopApp::Impl::toggleRecording(Source source) {
  const char* who = sourceLabel(source, "Y 键");
  ActionResult result;
  if (recorder->isRecording()) {
    recorder->stop();  // 立即返回，写盘线程在后台收尾
    pending_record_start = false;
    task_count_dirty.store(true);
    WBC_LOG_INFO(kLogTag, "{}：录制已停止，正在后台保存", who);
    result.ok = true;
    return result;
  }
  // 失败时：按键记日志，HTTP 接口由调用方记一条带原因的 warning。
  if (source == Source::Api) {
    // HTTP 调用方需要明确的结果：200 表示录制状态确实已经改变。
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
ActionResult MobileTeleopApp::Impl::deleteLastEpisode(Source source) {
  const char* who = sourceLabel(source, "A 键");
  ActionResult result;
  if (recorder->isRecording()) {
    if (source == Source::Controller) {
      WBC_LOG_DEBUG(kLogTag, "{}：正在录制，不能删除上一条 episode", who);
    }
    result.error = "正在录制，不能删除上一条 episode";
    return result;
  }
  if (source == Source::Api) {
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

// B 键与 HTTP /pause 共用：暂停 / 恢复手臂跟随（录制同步暂停）。
ActionResult MobileTeleopApp::Impl::togglePoseOutput() {
  ActionResult result;
  result.ok = true;
  if (pose_output_enabled) {
    pose_output_enabled = false;
    recorder->pause();
    WBC_LOG_INFO(kLogTag, "B 键：手臂跟随与录制已暂停，手臂保持当前姿态");
    return result;
  }
  pose_output_enabled = true;
  recorder->requestResume();
  if (g1_retargeter) {
    g1_retargeter->reset();
  }
  if (h2_retargeter) {
    h2_retargeter->reset();
  }
  WBC_LOG_INFO(kLogTag, "B 键：手臂跟随与录制已恢复");
  result.state = true;
  return result;
}

// 上一条 episode 仍在保存时按下的 Y / A 请求：等写盘线程收尾完成后补做。
void MobileTeleopApp::Impl::retryPendingRecorderRequests() {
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

// ---------------------------------------------------------------------------
// 手臂
// ---------------------------------------------------------------------------
// 过渡进度 0→1 的平滑系数（smoothstep）；走完时返回 true。
bool entryProgress(const SteadyClock::time_point& start, double& smooth) {
  const double elapsed = std::chrono::duration<double>(SteadyClock::now() - start).count();
  const double total = std::chrono::duration<double>(kEntryDuration).count();
  const double t = std::clamp(elapsed / total, 0.0, 1.0);
  smooth = t * t * (3.0 - 2.0 * t);
  return t >= 1.0;
}

// 让手臂（与头部）保持在当前实测姿态：用于数据恢复后暂停跟随、或重定向失败的情形，
// 使控制线程重新下发（从全零指令恢复为保持）。
void MobileTeleopApp::Impl::holdCurrentPose() {
  std::array<double, manip::kArmDof> measured{};
  if (!arm_controller->currentArmQ(measured)) {
    return;
  }
  std::array<double, manip::kArmDof> tau{};
  arm_model->gravityTorque(measured, tau, mobile->waistPitchQ());
  arm_controller->setArmTarget(measured, tau);
  if (config.robot == RobotType::H2D) {
    if (config.use_head) {
      double pitch = 0.0;
      double yaw = 0.0;
      arm_controller->currentMotorQ(kHeadPitchMotor, pitch);
      arm_controller->currentMotorQ(kHeadYawMotor, yaw);
      arm_controller->setHeadTarget(pitch, yaw);
      latest_head_command = {pitch, yaw};
      head_command_valid = true;
    } else {
      headToZeroWhenIdle();
    }
  }
}

// 没有 --use-head 时，在不跟随的路径上（启动后、暂停中、重定向失败）把头部指令按限速步长逼近 0 并下发，
// 头部因此平滑回到并保持在 0 位。全零 lowcmd 释放期间不调用：setHeadTarget 会让控制器恢复下发。
void MobileTeleopApp::Impl::headToZeroWhenIdle() {
  if (config.robot != RobotType::H2D || config.use_head || released) {
    return;
  }
  if (!head_command_valid) {
    // 第一次下发：用实测姿态作为斜坡起点，头部不会猛甩。
    arm_controller->currentMotorQ(kHeadPitchMotor, latest_head_command[0]);
    arm_controller->currentMotorQ(kHeadYawMotor, latest_head_command[1]);
    head_command_valid = true;
  }
  const double max_step = kHeadSlewRate * kLoopPeriodSeconds;
  for (size_t i = 0; i < 2; ++i) {
    latest_head_command[i] += std::clamp(0.0 - latest_head_command[i], -max_step, max_step);
  }
  arm_controller->setHeadTarget(latest_head_command[0], latest_head_command[1]);
  latest_head_action = latest_head_command;
  have_head_action = true;
}

void MobileTeleopApp::Impl::beginEntryRamp(const std::array<double, manip::kArmDof>& measured) {
  entry_active = true;
  entry_start = SteadyClock::now();
  entry_from = measured;
}

bool MobileTeleopApp::Impl::applyEntryRamp(const std::array<double, manip::kArmDof>& target,
                                           std::array<double, manip::kArmDof>& out) {
  double smooth = 1.0;
  const bool finished = entryProgress(entry_start, smooth);
  for (int i = 0; i < manip::kArmDof; ++i) {
    const size_t index = static_cast<size_t>(i);
    out[index] = entry_from[index] + smooth * (target[index] - entry_from[index]);
  }
  if (finished) {
    entry_active = false;
    WBC_LOG_INFO(kLogTag, "手臂已进入遥操（过渡 {} 秒完成）", kEntryDuration.count());
  }
  return finished;
}

bool MobileTeleopApp::Impl::applyHeadEntryRamp(double pitch, double yaw, double& out_pitch,
                                               double& out_yaw) {
  double smooth = 1.0;
  const bool finished = entryProgress(head_entry_start, smooth);
  out_pitch = head_entry_from[0] + smooth * (pitch - head_entry_from[0]);
  out_yaw = head_entry_from[1] + smooth * (yaw - head_entry_from[1]);
  if (finished) {
    head_entry_active = false;
  }
  return finished;
}

// 手臂（H2D 还有头部）：用 GMR 把全身动捕重定向成关节角，经 lowcmd 下发。
// 手臂只由全身动捕数据驱动，与手柄 / 手部位姿无关；没有有效动捕时保持上一条指令。
void MobileTeleopApp::Impl::updateArms(const vr::VrSnapshot& snapshot, bool streaming) {
  // VR 端退出遥操：超过 kMocapLostTimeout 没有全身动捕数据到达，下发一次全零 lowcmd（暂停跟随时同样适用）。
  // 启动后从未收到过数据时不触发（那时还没有进入遥操）。
  // （VR 服务断开后保留的是最后一帧快照，所以必须同时要求 VR 仍在发送数据。）
  const auto now = SteadyClock::now();
  const bool data_arriving = streaming && snapshot.body.present;
  if (data_arriving) {
    last_mocap_time = now;
    mocap_seen = true;
  }
  if (mocap_seen && !released && now - last_mocap_time > kMocapLostTimeout) {
    released = true;
    arm_controller->release();
    WBC_LOG_WARN(kLogTag, "超过 {} 秒没有收到全身动捕数据：已下发一次全零 lowcmd，关节不再保持",
                 kMocapLostTimeout.count());
  }
  if (released && data_arriving) {
    // 数据恢复：解除释放。跟随路径会重新下发目标；暂停或重定向失败时改为保持当前姿态。
    released = false;
    rehold = true;
  }
  if (!streaming || !pose_output_enabled) {
    // 不跟随：保持上一条指令；恢复跟随时重新做一次平滑过渡。
    entry_armed = true;
    head_entry_armed = true;
    if (rehold) {
      rehold = false;
      holdCurrentPose();
    }
    headToZeroWhenIdle();
    return;
  }
  const bool h2d = h2_retargeter != nullptr;
  std::array<double, manip::kArmDof> q{};
  std::array<double, 2> head{};
  const bool ok = h2d ? h2_retargeter->retargetUpperBody(snapshot.body, snapshot.head, q, head)
                      : (g1_retargeter && g1_retargeter->retargetArms(snapshot.body, q));
  if (!ok) {
    // 没有有效的全身动捕：保持上一条指令。连续 kBodyLostFrames 帧无效才判定为丢失，
    // 重新捕获后从当前姿态平滑过渡。
    if (rehold) {
      rehold = false;
      holdCurrentPose();
    }
    if (!body_lost && ++body_invalid_frames >= kBodyLostFrames) {
      body_lost = true;
      WBC_LOG_WARN(kLogTag, "全身动捕数据无效，手臂保持当前姿态{}",
                   h2d && config.use_head ? "，头部保持当前姿态" : "");
    }
    headToZeroWhenIdle();
    return;
  }
  body_invalid_frames = 0;
  rehold = false;  // 跟随路径会重新下发目标
  if (body_lost) {
    body_lost = false;
    entry_armed = true;
    head_entry_armed = true;
    WBC_LOG_INFO(kLogTag, "已收到全身动捕数据，手臂开始跟随{}",
                 h2d ? (config.use_head ? "，头部开始跟随" : "（头部保持 0 位）") : "");
  }
  std::array<double, manip::kArmDof> measured{};
  if (!arm_controller->currentArmQ(measured)) {
    headToZeroWhenIdle();
    return;
  }
  if (entry_armed) {
    entry_armed = false;
    beginEntryRamp(measured);
  }
  if (entry_active) {
    applyEntryRamp(q, q);
  }
  std::array<double, manip::kArmDof> tau{};
  // 前馈按实际下发的姿态计算（过渡期间下发的不是 GMR 的解本身）；腰部俯仰角取实测值，
  // 躯干前俯时手臂的重力矩方向跟着变。
  arm_model->gravityTorque(q, tau, mobile->waistPitchQ());
  arm_controller->setArmTarget(q, tau);
  latest_arm_action = q;
  have_arm_action = true;

  if (!h2d) {
    return;
  }
  if (cycle_count % kLoopFrequencyHz == 0) {
    // 诊断：头显与动捕头部关节各自相对躯干（spine3）的旋转向量
    // （动捕系：x 为俯仰轴、y 为偏航轴、z 为滚转轴），以及 GMR 的头部目标。
    const Quat torso = snapshot.body.orientations[vr::kSpine3];
    const Vec3 body_head = rotVecFromQuat(normalized(conjugate(torso) * snapshot.body.orientations[vr::kHead]));
    const Quat& hmd = snapshot.head.orientation;
    const double norm2 = hmd.w * hmd.w + hmd.x * hmd.x + hmd.y * hmd.y + hmd.z * hmd.z;
    const Vec3 hmd_head = (snapshot.head.present && std::isfinite(norm2) && norm2 > 1e-12)
                              ? rotVecFromQuat(normalized(conjugate(torso) * hmd))
                              : Vec3{0.0, 0.0, 0.0};
    WBC_LOG_DEBUG(kLogTag, "H2D 头部：相对躯干 动捕头部 ({:.3f}, {:.3f}, {:.3f})，头显 ({:.3f}, {:.3f}, {:.3f})；"
                           "GMR 目标 pitch {:.3f} yaw {:.3f}",
                  body_head.x, body_head.y, body_head.z, hmd_head.x, hmd_head.y, hmd_head.z, head[0], head[1]);
  }
  if (!config.use_head) {
    // 没有 --use-head：头部电机不跟随，指令保持在 0 位（仍走下面的过渡与限速，从当前姿态平滑回到 0）。
    head = {0.0, 0.0};
  }
  if (head_entry_armed) {
    head_entry_armed = false;
    head_entry_active = true;
    head_entry_start = SteadyClock::now();
    arm_controller->currentMotorQ(kHeadPitchMotor, head_entry_from[0]);
    arm_controller->currentMotorQ(kHeadYawMotor, head_entry_from[1]);
    latest_head_command = head_entry_from;
    head_command_valid = true;
  }
  if (head_entry_active) {
    applyHeadEntryRamp(head[0], head[1], head[0], head[1]);
  }
  // 斜坡限速：每周期指令最多变化 kHeadSlewRate × 周期，目标跳变时头部不会猛甩。
  const double max_step = kHeadSlewRate * kLoopPeriodSeconds;
  for (size_t i = 0; i < 2; ++i) {
    latest_head_command[i] += std::clamp(head[i] - latest_head_command[i], -max_step, max_step);
  }
  arm_controller->setHeadTarget(latest_head_command[0], latest_head_command[1]);
  latest_head_action = latest_head_command;
  have_head_action = true;
}

// ---------------------------------------------------------------------------
// 底盘 / 升降立柱 / 腰部俯仰
// ---------------------------------------------------------------------------
void MobileTeleopApp::Impl::updateMobileBase(const vr::VrSnapshot& snapshot, bool streaming) {
  mobile::StickInput input;
  if (streaming && snapshot.left.present && snapshot.right.present) {
    // 手柄摇杆：axis_y 前推为正，axis_x 右推为正。
    input.lx = snapshot.left.axis_y;
    input.ly = -snapshot.left.axis_x;
    input.rx = -snapshot.right.axis_x;
    input.ry = snapshot.right.axis_y;
    if (!std::isfinite(input.lx) || !std::isfinite(input.ly) || !std::isfinite(input.rx) ||
        !std::isfinite(input.ry)) {
      input = {};
    }
  }
  mobile::StickOutput output;
  stick_mapper.update(input, kLoopPeriodSeconds, output);
  latest_stick_input = input;
  latest_stick = output;
  mobile->setChassisVelocity(output.chassis_vx, output.chassis_vyaw);
  mobile->setLiftSpeed(output.lift_speed);
  mobile->setWaistPitchDirection(output.waist_pitch_direction);
  if (std::fabs(input.rx) > 0.05 && cycle_count % kLoopFrequencyHz == 0) {
    WBC_LOG_DEBUG(kLogTag, "右摇杆左右 {:.2f} → 腰部俯仰方向 {:.0f}", input.rx,
                  output.waist_pitch_direction);
  }
}

// ---------------------------------------------------------------------------
// 末端（与全身遥操作完全相同）
// ---------------------------------------------------------------------------
void MobileTeleopApp::Impl::updateEndEffector(const vr::VrSnapshot& snapshot, bool streaming) {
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

void MobileTeleopApp::Impl::updateHand(hand::HandRetargeter& retargeter, const vr::HandState& state,
                                       hand::HandSide side) {
  if (!state.present || !state.active) {
    return;  // 该手不在场或追踪质量低：保持上一帧指令
  }
  hand::HandCommand command;
  if (!retargeter.retarget(state.positions, command)) {
    return;
  }
  hand_controller->applyRetargeted(side, command);
}

// ---------------------------------------------------------------------------
// 录制
// ---------------------------------------------------------------------------
void MobileTeleopApp::Impl::submitRecording() {
  if (!recorder->isRecording()) {
    return;
  }
  record::UnitreeFrame frame;
  frame.colors = latestColors();

  // 手臂：状态取实测关节角，动作取 GMR 解（尚无解时与状态相同）。
  std::array<double, manip::kArmDof> arm_state{};
  if (!arm_controller->currentArmQ(arm_state)) {
    arm_state.fill(0.0);
  }
  const std::array<double, manip::kArmDof> arm_action = have_arm_action ? latest_arm_action : arm_state;
  std::array<double, 6> pose_left{};
  std::array<double, 6> pose_right{};
  std::array<double, 6> action_pose_left{};
  std::array<double, 6> action_pose_right{};
  arm_model->wristPose(arm_state, pose_left, pose_right);
  arm_model->wristPose(arm_action, action_pose_left, action_pose_right);

  OrderedJson states;
  OrderedJson actions;
  states["left_arm"] = jointBlock(arm_state.data(), 7);
  states["right_arm"] = jointBlock(arm_state.data() + 7, 7);
  states["left_arm_pose"] = jointBlock(pose_left);
  states["right_arm_pose"] = jointBlock(pose_right);
  actions["left_arm"] = jointBlock(arm_action.data(), 7);
  actions["right_arm"] = jointBlock(arm_action.data() + 7, 7);
  actions["left_arm_pose"] = jointBlock(action_pose_left);
  actions["right_arm_pose"] = jointBlock(action_pose_right);

  // 末端：状态取实测关节角，动作取下发的指令。
  const std::vector<double> ee_state = hand_state->state();
  const std::vector<double> ee_command = hand_state->command();
  const size_t per_hand = ee_state.size() / 2;
  states["left_ee"] = jointBlock(std::vector<double>(ee_state.begin(), ee_state.begin() + per_hand));
  states["right_ee"] = jointBlock(std::vector<double>(ee_state.begin() + per_hand, ee_state.end()));
  actions["left_ee"] =
      jointBlock(std::vector<double>(ee_command.begin(), ee_command.begin() + per_hand));
  actions["right_ee"] =
      jointBlock(std::vector<double>(ee_command.begin() + per_hand, ee_command.end()));

  // 全身：手柄模式下记录全部电机角与三个摇杆量；手势模式下为空（与参考实现一致）。
  if (config.control_mode == ControlMode::Controller) {
    robot::LowStateSnapshot low;
    std::vector<double> all(robot::kMotorCount, 0.0);
    if (robot_state->lowStateSnapshot(low)) {
      all.assign(low.q.begin(), low.q.end());
    }
    states["body"] = OrderedJson{{"qpos", all}};
    actions["body"] =
        OrderedJson{{"qpos", std::vector<double>{latest_stick_input.lx * 0.3, latest_stick_input.ly * 0.3,
                                                latest_stick_input.rx * 0.3}}};
  } else {
    states["body"] = OrderedJson{{"qpos", OrderedJson::array()}};
    actions["body"] = OrderedJson{{"qpos", OrderedJson::array()}};
  }

  // 立柱、底盘、腰部俯仰。
  states["torso"] = OrderedJson{{"height", mobile->liftHeight()}, {"qvel", mobile->liftVelocity()}};
  actions["torso"] = OrderedJson{{"qvel", latest_stick.lift_speed}};
  states["chassis"] = OrderedJson{{"qvel", mobile->chassisVelocity()}};
  actions["chassis"] =
      OrderedJson{{"qvel", std::vector<double>{latest_stick.chassis_vx, latest_stick.chassis_vyaw}}};
  if (config.use_waist) {
    states["waist_pitch"] = OrderedJson{{"qpos", std::vector<double>{mobile->waistPitchQ()}}};
    actions["waist_pitch"] = OrderedJson{{"qpos", std::vector<double>{mobile->waistPitchCommand()}}};
  }

  // H2D 头部关节：状态取实测角度，动作取 GMR 下发的角度（与手臂同一套逻辑）。
  if (config.robot == RobotType::H2D) {
    double pitch = 0.0;
    double yaw = 0.0;
    arm_controller->currentMotorQ(kHeadPitchMotor, pitch);
    arm_controller->currentMotorQ(kHeadYawMotor, yaw);
    states["head"] = jointBlock(std::vector<double>{pitch, yaw});
    actions["head"] = jointBlock(have_head_action ? latest_head_action : std::array<double, 2>{pitch, yaw});
  }

  frame.states = std::move(states);
  frame.actions = std::move(actions);
  recorder->submitFrame(frame);
}

// ---------------------------------------------------------------------------
// HTTP 接口
// ---------------------------------------------------------------------------
void MobileTeleopApp::Impl::processApiCommands() {
  api_commands.processOne([this](ApiCommand& command) {
    ActionResult result;
    switch (command.kind) {
      case kApiToggleRecord:
        result = toggleRecording(Source::Api);
        break;
      case kApiDeleteLast:
        result = deleteLastEpisode(Source::Api);
        break;
      case kApiTogglePause:
        result = togglePoseOutput();
        break;
      default:
        result.error = "未知的命令";
        break;
    }
    command.ok = result.ok;
    command.state = result.state;
    command.error = result.error;
  });
}

void MobileTeleopApp::Impl::refreshApiState() {
  api_recording.store(recorder->isRecording());
}

// POST /api/wbc/record：开始 / 结束录制（等同于手柄 Y 键）。
api::StateResult MobileTeleopApp::Impl::apiToggleRecord() {
  std::string error;
  ApiCommand command;
  if (!api_commands.run(kApiToggleRecord, 0, command, error)) {
    WBC_LOG_WARN(kLogTag, "HTTP 接口：开始 / 结束录制失败：{}", error);
    return {false, false, error};
  }
  if (!command.ok) {
    WBC_LOG_WARN(kLogTag, "HTTP 接口：开始 / 结束录制失败：{}", command.error);
    return {false, command.state, command.error};
  }
  return {true, command.state, {}};
}

// POST /api/wbc/delete_last：删除上一条已保存的 episode（等同于手柄 A 键）。
api::SimpleResult MobileTeleopApp::Impl::apiDeleteLast() {
  std::string error;
  ApiCommand command;
  if (!api_commands.run(kApiDeleteLast, 0, command, error)) {
    WBC_LOG_WARN(kLogTag, "HTTP 接口：删除上一条数据失败：{}", error);
    return {false, error};
  }
  if (!command.ok) {
    WBC_LOG_WARN(kLogTag, "HTTP 接口：删除上一条数据失败：{}", command.error);
    return {false, command.error};
  }
  return {true, {}};
}

// POST /api/wbc/pause：暂停 / 恢复手臂跟随与录制（等同于手柄 B 键）。
// 返回的 state：true 表示已恢复，false 表示已暂停。
api::StateResult MobileTeleopApp::Impl::apiTogglePause() {
  std::string error;
  ApiCommand command;
  if (!api_commands.run(kApiTogglePause, 0, command, error)) {
    WBC_LOG_WARN(kLogTag, "HTTP 接口：暂停 / 恢复操作失败：{}", error);
    return {false, false, error};
  }
  if (!command.ok) {
    WBC_LOG_WARN(kLogTag, "HTTP 接口：暂停 / 恢复操作失败：{}", command.error);
    return {false, command.state, command.error};
  }
  return {true, command.state, {}};
}

// GET /api/wbc/get_record_state：是否正在录制。
api::StateResult MobileTeleopApp::Impl::apiGetRecordState() const {
  return {true, api_recording.load(), {}};
}

// GET /api/wbc/get_voltage：电池电量百分比（rt/lf/bmsstate 的 soc）。
api::VoltageResult MobileTeleopApp::Impl::apiGetVoltage() const {
  const std::optional<int> level = robot_state->batteryLevel();
  if (!level.has_value()) {
    return {false, 0, "尚未收到 rt/lf/bmsstate"};
  }
  if (*level < 0 || *level > 100) {
    return {false, 0, "电池电量数据异常（soc=" + std::to_string(*level) + "）"};
  }
  return {true, *level, {}};
}

// GET /api/wbc/get_task：任务名、已采集的 episode 数量、目标数量。
// current 是数据集目录里 episode_* 子目录的数量：目录扫描在 HTTP 线程上进行并缓存，
// 主循环不做任何文件操作（录制 / 删除后由主循环标记为需要重新统计）。
api::TaskResult MobileTeleopApp::Impl::apiGetTask() {
  std::lock_guard<std::mutex> lock(task_count_mutex);
  const auto now = SteadyClock::now();
  if (task_count_dirty.exchange(false) || now - task_count_time >= kTaskCountTtl) {
    task_count = countEpisodes(api_dataset_dir);
    task_count_time = now;
  }
  return {true, config.task_name, std::to_string(task_count),
          std::to_string(config.total_episodes), {}};
}

// ---------------------------------------------------------------------------
// 图像转换线程
// ---------------------------------------------------------------------------
void MobileTeleopApp::Impl::imageLoop() {
  auto next = SteadyClock::now();
  last_left_change = next;
  last_right_change = next;
  while (image_running.load()) {
    next += kImagePeriod;
    const auto now = SteadyClock::now();
    if (next < now) {
      next = now;
    }

    std::array<wbc::RgbImagePtr, 4> colors;
    std::shared_ptr<const record::ImageFrame> frame;
    if (stereo) {
      // 接收器不记录帧时间：用"解码帧数是否还在增长"判断流是否存活，
      // 停流后不再把最后一帧反复写进数据集（腕部图像的 latestShared 自带 1 秒超时）。
      const auto left = stereo->leftStats();
      const auto right = stereo->rightStats();
      if (left.frames_decoded != last_left_frames) {
        last_left_frames = left.frames_decoded;
        last_left_change = now;
      }
      if (right.frames_decoded != last_right_frames) {
        last_right_frames = right.frames_decoded;
        last_right_change = now;
      }
      const bool left_alive = now - last_left_change <= kStereoStaleTimeout;
      const bool right_alive = now - last_right_change <= kStereoStaleTimeout;
      if (left_alive) {
        colors[0] = stereo->latestLeft();
      }
      if (right_alive) {
        colors[1] = stereo->latestRight();
      }
      if ((!left_alive || !right_alive) && stereo_stale_logs++ % 300 == 0) {
        WBC_LOG_WARN(kLogTag, "H2D 头部双目视频流超过 {} 秒没有新帧：左目 {}，右目 {}",
                     kStereoStaleTimeout.count(), left_alive ? "正常" : "停流",
                     right_alive ? "正常" : "停流");
      }
    } else if (image_receiver && image_receiver->latestShared(record::ImageId::HeadStereo, frame)) {
      splitHeadStereo(frame->data, colors[0], colors[1]);
    }
    if (image_receiver) {
      if (image_receiver->latestShared(record::ImageId::LeftRgb, frame)) {
        colors[2] = decodeRgb(frame->data);
      }
      if (image_receiver->latestShared(record::ImageId::RightRgb, frame)) {
        colors[3] = decodeRgb(frame->data);
      }
    }
    storeColors(colors);
    std::this_thread::sleep_until(next);
  }
}

void MobileTeleopApp::Impl::storeColors(const std::array<wbc::RgbImagePtr, 4>& colors) {
  std::lock_guard<std::mutex> lock(colors_mutex);
  latest_colors = colors;
}

std::array<wbc::RgbImagePtr, 4> MobileTeleopApp::Impl::latestColors() const {
  std::lock_guard<std::mutex> lock(colors_mutex);
  return latest_colors;
}

// ---------------------------------------------------------------------------
// 诊断
// ---------------------------------------------------------------------------
void MobileTeleopApp::Impl::logStats() {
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
  const double hz = static_cast<double>(stats_cycles) / std::chrono::duration<double>(elapsed).count();
  std::array<double, manip::kArmDof> arm_q{};
  arm_controller->currentArmQ(arm_q);
  double error = 0.0;
  if (have_arm_action) {
    for (int i = 0; i < manip::kArmDof; ++i) {
      error = std::max(error, std::fabs(arm_q[static_cast<size_t>(i)] -
                                        latest_arm_action[static_cast<size_t>(i)]));
    }
  }
  WBC_LOG_DEBUG(kLogTag, "周期统计：实际频率 {:.1f} Hz，VR {}，手臂跟随 {}，手臂目标误差 {:.3f} rad，"
                         "录制 {}",
                hz, xr_server->isStreaming() ? "发送中" : "未发送",
                pose_output_enabled ? "开" : "关", error, recorder->isRecording() ? "录制中" : "未录制");
  stats_start = now;
  stats_cycles = 0;
}

// ---------------------------------------------------------------------------
// MobileTeleopApp
// ---------------------------------------------------------------------------
MobileTeleopApp::MobileTeleopApp(const AppConfig& config) : impl_(std::make_unique<Impl>(config)) {}

MobileTeleopApp::~MobileTeleopApp() { impl_->shutdown(); }

bool MobileTeleopApp::start() { return impl_->start(); }

void MobileTeleopApp::run() { impl_->run(); }

void MobileTeleopApp::requestStop() { impl_->requestStop(); }

void MobileTeleopApp::requestAbort() { impl_->requestAbort(); }

void MobileTeleopApp::shutdown() { impl_->shutdown(); }

}  // namespace wbc::app
