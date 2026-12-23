// 职责：数据采集器。把图像、机器人状态与控制指令封装成 JSON 帧写入 MCAP 数据集。
//
// 线程模型：
//   - 主循环线程调用 submitFrame() / start() / stop()：submitFrame() 不做节流，只加锁保存
//     最近一次提交（name、action_frame、递增序号）后立即返回；
//   - 采样线程：录制中且未暂停时按固定网格（1e9 / frequency 纳秒）等间隔采样。每个采样时刻
//     取最近一次提交（序号大于上次已采样的序号时），连同此刻的机器人状态、末端状态与图像快照
//     组成一帧，sample_time_ns 取名义网格时刻，推入写盘队列；落后超过一个周期时沿原网格
//     跳过整数个周期，不重新锚定到系统时钟；
//   - 写盘线程：从队列取帧，做头部双目切分、深度 base64 与 JSON 序列化，
//     再写入 MCAP；stop() 之后还要在队列排空后写汇总、关闭文件。编码与写盘都不占用主循环。
// stop() 立即返回（不等待写盘），收尾全部由写盘线程完成；start() / deleteLastEpisode()
// 在上一条 episode 仍在收尾时立即返回 false（绝不阻塞 50 Hz 主循环），由调用方稍后重试；
// 只有析构函数会等收尾完成（带超时，写盘线程卡死时放弃等待）。
// 图像服务不可用时（未启动、某一路缺失或超时），对应图像用黑屏代替，录制照常进行。
// 深度按 image_server 发来的格式自动选择流程：zstd 帧原样保存，未压缩的 Z16 编码为 16 位 PNG，
// 格式约定见 record/depth_format.h。

#include "record/recorder.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>
#include <exception>
#include <filesystem>
#include <functional>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>
#include <turbojpeg.h>

#include "common/logging.h"
#include "record/camera_info.h"
#include "record/depth_format.h"
#include "record/image_codec.h"
#include "record/image_stream.h"
#include "record/mcap_writer.h"

namespace wbc::record {
namespace {

// 本模块日志的模块标签（WBC_LOG_* 的第一个参数）。
constexpr const char* kLogTag = "record";

using json = nlohmann::json;
namespace fs = std::filesystem;

// 彩色图像约定：每路 640x480，头部双目为左右并排的一幅 1280x480。
constexpr int kColorWidth = 640;
constexpr int kColorHeight = 480;
constexpr int kColorChannels = 3;
constexpr int kHeadWidth = 2 * kColorWidth;
constexpr int kHeadHeight = kColorHeight;
constexpr int kSplitJpegQuality = 95;

// robot_q_current：里程计 7 维 + 29 个关节。
constexpr size_t kOdomDims = 7;
constexpr size_t kJointCount = 29;
constexpr size_t kRobotQDims = kOdomDims + kJointCount;

// 写盘队列上限：写盘跟不上时丢弃最旧的帧，保证采样线程不被阻塞。
constexpr size_t kMaxPendingFrames = 8;

// 丢帧 / 深度尺寸不符等高频告警的最小间隔。
constexpr auto kWarnInterval = std::chrono::seconds(5);

// 相机管理接口的刷新间隔（秒）。
constexpr int64_t kCameraRefreshIntervalNs = 1'000'000'000;

// 采样线程晚到超过该时间时记一条限频 debug 日志（名义时间戳不变）。
constexpr auto kSampleLateThreshold = std::chrono::milliseconds(5);

// 析构时等待写盘线程收尾上一条 episode 的最长时间；超时后放弃等待（进程即将退出）。
constexpr auto kFinalizeWaitTimeout = std::chrono::seconds(10);

constexpr const char* kRobotId = "8730";
constexpr const char* kAuthor = "unitree";
constexpr const char* kEpisodePrefix = "episode_";
constexpr const char* kEpisodeSuffix = ".mcap";
// 旧版 4 槽环形缓冲的槽位数（episode_0000..0003），旧 remote 的四个方向键固定回放它们。
constexpr int kMaxSavedEpisodes = 4;

int64_t systemNowNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

std::string formatLocalDate(const char* format) {
  const std::time_t now = std::time(nullptr);
  std::tm local{};
  localtime_r(&now, &local);
  char buffer[32] = {};
  std::strftime(buffer, sizeof(buffer), format, &local);
  return buffer;
}

std::string episodeFileName(int id) {
  std::ostringstream name;
  name << kEpisodePrefix << std::setfill('0') << std::setw(4) << id << kEpisodeSuffix;
  return name.str();
}

// 限频告警：第一次立即放行，之后两次放行之间至少间隔 interval。
// 只在单个线程内使用（丢帧、采样晚到、网格跳过告警在采样线程，深度尺寸告警在写盘线程）。
class WarnLimiter {
 public:
  explicit WarnLimiter(std::chrono::nanoseconds interval) : interval_(interval) {}

  bool allow() {
    const auto now = std::chrono::steady_clock::now();
    if (last_ != std::chrono::steady_clock::time_point{} && now - last_ < interval_) {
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
  std::chrono::nanoseconds interval_;
  std::chrono::steady_clock::time_point last_{};
  int64_t suppressed_ = 0;
};

// 扫描目录里已有的 episode 编号，返回最大者；没有或目录不存在时返回 -1。
int scanLastEpisodeId(const fs::path& dir) {
  std::error_code ec;
  if (!fs::is_directory(dir, ec)) {
    return -1;
  }
  const size_t prefix_size = std::char_traits<char>::length(kEpisodePrefix);
  const size_t suffix_size = std::char_traits<char>::length(kEpisodeSuffix);
  int last_id = -1;
  for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) {
    if (!it->is_regular_file(ec)) {
      continue;
    }
    const std::string name = it->path().filename().string();
    if (name.size() <= prefix_size + suffix_size ||
        name.compare(0, prefix_size, kEpisodePrefix) != 0 ||
        name.compare(name.size() - suffix_size, suffix_size, kEpisodeSuffix) != 0) {
      continue;
    }
    const std::string digits = name.substr(prefix_size, name.size() - prefix_size - suffix_size);
    if (digits.find_first_not_of("0123456789") != std::string::npos || digits.size() > 9) {
      continue;
    }
    last_id = std::max(last_id, std::stoi(digits));
  }
  return last_id;
}

// 旧版环形槽位：返回最近写入的槽位编号（按文件修改时间），只认 0..kMaxSavedEpisodes-1。
// 没有文件时返回 -1。下一次录制从它的下一个槽位开始循环覆盖。
int scanLatestEpisodeSlot(const fs::path& dir) {
  std::error_code ec;
  if (!fs::is_directory(dir, ec)) {
    return -1;
  }
  int latest_id = -1;
  fs::file_time_type latest_time{};
  for (int id = 0; id < kMaxSavedEpisodes; ++id) {
    const fs::path path = dir / episodeFileName(id);
    std::error_code call_ec;
    if (!fs::is_regular_file(path, call_ec) || call_ec) {
      continue;
    }
    const fs::file_time_type write_time = fs::last_write_time(path, call_ec);
    if (call_ec) {
      continue;
    }
    if (latest_id < 0 || write_time > latest_time) {
      latest_id = id;
      latest_time = write_time;
    }
  }
  return latest_id;
}

// 只读取 JPEG 头部的宽高，不解码像素。失败返回 false。
bool readJpegSize(const std::vector<uint8_t>& jpeg, int& width, int& height) {
  width = 0;
  height = 0;
  tjhandle handle = tj3Init(TJINIT_DECOMPRESS);
  if (handle == nullptr) {
    return false;
  }
  const bool ok = !jpeg.empty() &&
                  tj3DecompressHeader(handle, jpeg.data(), jpeg.size()) == 0;
  if (ok) {
    width = tj3Get(handle, TJPARAM_JPEGWIDTH);
    height = tj3Get(handle, TJPARAM_JPEGHEIGHT);
  }
  tj3Destroy(handle);
  return ok && width > 0 && height > 0;
}

// 图像/深度条目的公共结构。frame 非空时附带该帧的发送帧号与本机接收时间；
// depth_scale > 0 时附带相机每深度单位对应的米数（image_server 的 depth_scale）。
json imageEntry(const char* encoding, int width, int height, int channels,
                const std::string& base64_data, const ImageFrame* frame = nullptr,
                double depth_scale = 0.0) {
  json entry = {
      {"encoding", encoding},
      {"height", height},
      {"width", width},
      {"channels", channels},
      {"data", base64_data},
  };
  if (frame != nullptr) {
    entry["frame_id"] = frame->frame_id;
    entry["receive_time_ns"] = frame->receive_time_ns;
  }
  if (depth_scale > 0.0) {
    entry["depth_scale"] = depth_scale;
  }
  return entry;
}

// 数据是否以 zstd 帧标识开头（长度不足 4 字节时为 false，不会越界比较）。
bool startsWithZstdMagic(const std::vector<uint8_t>& data) {
  return data.size() >= sizeof(kZstdMagic) &&
         std::memcmp(data.data(), kZstdMagic, sizeof(kZstdMagic)) == 0;
}

// 等待写盘的一帧：采样线程封装（只含原始数据），写盘线程序列化并落盘。
struct PendingFrame {
  uint64_t sample_time_ns = 0;
  std::string name;
  std::vector<double> action_frame;
  std::vector<double> robot_q_current;
  std::vector<double> hand_state;
  std::vector<double> hand_cmd;
  // 图像快照（只读引用，不拷贝像素）；缺图或超时的路为空。
  std::shared_ptr<const ImageFrame> head;         // 头部双目 JPEG（1280x480）
  std::shared_ptr<const ImageFrame> left_rgb;     // 左腕 JPEG
  std::shared_ptr<const ImageFrame> right_rgb;    // 右腕 JPEG
  std::shared_ptr<const ImageFrame> left_depth;   // 左腕深度（服务端原始字节）
  std::shared_ptr<const ImageFrame> right_depth;  // 右腕深度（服务端原始字节）
  // image_server 0x06/0x07：头部 D435i 的 RGB 与深度（可选）。
  std::shared_ptr<const ImageFrame> head_rgb;
  std::shared_ptr<const ImageFrame> head_depth;
  bool head_stereo_seen = false;  // 头部双目流（0x01）是否曾经收到过数据
  bool head_rgb_seen = false;     // 头部 D435i RGB（0x06）是否曾经收到过数据
  bool head_depth_seen = false;   // 头部 D435i 深度（0x07）是否曾经收到过数据
  bool left_depth_seen = false;      // 该路深度流是否曾经收到过数据
  bool right_depth_seen = false;
  // 该路深度流是否出现过 zstd 帧（粘性：置位后不再清除），决定占位帧用哪种形式。
  bool left_depth_zstd_seen = false;
  bool right_depth_zstd_seen = false;
  bool head_depth_zstd_seen = false;
  // 相机管理接口给出的深度单位（1 个深度单位对应的米数），0 表示未知。
  double head_depth_scale = 0.0;
  double left_depth_scale = 0.0;
  double right_depth_scale = 0.0;
};

// 图像快照为空（缺图 / 超时）时返回的空数据。
const std::vector<uint8_t>& imageData(const std::shared_ptr<const ImageFrame>& image) {
  static const std::vector<uint8_t> kEmpty;
  return image ? image->data : kEmpty;
}

}  // namespace

struct Recorder::Impl {
  RecorderConfig config;
  const robot::RobotStateMonitor& robot_state;
  const eef::HandStateMonitor& hand_state;

  ImageStreamReceiver image_receiver;
  CameraInfoClient camera_info;
  McapJsonWriter writer;

  // 录制状态与写盘队列共用一把锁。
  mutable std::mutex mutex;
  std::condition_variable queue_cv;     // 有新帧入队、停止录制，或写盘线程需要退出
  std::condition_variable sampler_cv;   // 录制 / 暂停状态变化，或采样线程需要退出
  std::condition_variable finalize_cv;  // 上一条 episode 的收尾已完成
  std::deque<PendingFrame> queue;
  bool stop_writer = false;
  bool stop_sampler = false;

  bool recording = false;
  bool paused = false;
  bool resume_pending = false;
  // 写盘线程正在收尾上一条 episode：排空队列、写汇总、关闭文件。
  // 收尾期间文件只由写盘线程访问，start() / deleteLastEpisode() / 析构都要先等它结束。
  bool finalizing = false;
  bool saved = false;
  // 每条 episode 收尾完成时由写盘线程调用（saved 表示文件是否成功保存）。
  std::function<void(bool)> save_callback;
  size_t written_frames = 0;  // 已成功写入文件的帧数
  size_t dropped_frames = 0;  // 本条 episode 因写盘队列已满而丢弃的帧数
  int episode_id = -1;
  fs::path task_dir;
  std::string episode_path;

  // 最近一次提交（submitFrame 写入，采样线程读取）与采样网格，全部由 mutex 保护。
  uint64_t submit_seq = 0;   // 每次有效提交递增
  uint64_t sampled_seq = 0;  // 已采样的提交序号
  std::string latest_name;
  std::vector<double> latest_action;
  // 采样网格：下一个采样时刻（单调时钟，用于等待）与其名义时间戳（Unix 纳秒）。
  // 正常情况下相邻采样点两者都前进一个周期；采样线程落后超过一个周期时两者一起跳过
  // 整数个周期（不重新锚定到系统时钟），所以 sample_time_ns 始终落在同一条等间隔网格上。
  std::chrono::steady_clock::time_point next_sample_at;
  uint64_t next_sample_time_ns = 0;

  std::atomic<bool> warned_odometry{false};
  std::atomic<bool> warned_joints{false};

  // 高频告警的限频器（采样线程 / 写盘线程各一个）。
  WarnLimiter drop_warn{kWarnInterval};
  WarnLimiter late_warn{kWarnInterval};
  WarnLimiter grid_skip_warn{kWarnInterval};
  WarnLimiter depth_size_warn{kWarnInterval};
  WarnLimiter depth_png_error{kWarnInterval};

  // 某一路深度流是否出现过 zstd 帧（粘性标志）。只在采样线程里读写（snapshotImages），
  // 所以不需要加锁：置位后随 PendingFrame 传给写盘线程，写盘线程不修改它。
  bool left_depth_zstd = false;
  bool right_depth_zstd = false;
  bool head_depth_zstd = false;
  // 相机管理接口的刷新节流（采样线程独占）。
  int64_t last_camera_refresh_ns = 0;

  std::thread writer_thread;
  std::thread sampler_thread;
  // 析构时写盘线程卡死（超时未收尾）：线程已 detach，本对象必须泄漏，不能再析构。
  bool writer_abandoned = false;

  // 写盘线程独占的缓存：黑图、全 0 的 PNG 深度占位帧只在首次使用时生成。
  std::string black_color_data;
  std::string zero_depth_png_data;

  // 相机管理接口最近一次成功读取的 /api/camera/status（JSON 文本）与从其中解析出的
  // 各相机 depth_scale。由采样线程更新，episode 开始时由 makeInfo() 读取后写入元数据。
  mutable std::mutex camera_mutex;
  std::string camera_status_json;
  double camera_head_depth_scale = 0.0;
  double camera_left_depth_scale = 0.0;
  double camera_right_depth_scale = 0.0;

  Impl(const RecorderConfig& in_config, const robot::RobotStateMonitor& in_robot_state,
       const eef::HandStateMonitor& in_hand_state)
      : config(in_config),
        robot_state(in_robot_state),
        hand_state(in_hand_state),
        image_receiver(in_config.image_port),
        camera_info(in_config.camera_api_enabled, in_config.camera_api_host,
                    in_config.camera_api_port) {
    config.frequency = std::max(1, config.frequency);
    task_dir = in_config.legacy_ring
                   ? fs::path(config.dataset_dir) / config.task_name
                   : fs::path(config.dataset_dir) / config.task_name / formatLocalDate("%Y_%m_%d");
    std::error_code ec;
    fs::create_directories(task_dir, ec);
    if (ec) {
      WBC_LOG_WARN(kLogTag, "创建数据集目录 {} 失败: {}", task_dir.string(), ec.message());
    } else {
      // 启动时就把 episode_id 设为目录内已有的最新 episode：A 键可以删除上一次运行留下的 episode。
      // 旧版环形布局按文件修改时间判断"最新"（槽位编号不递增），新版按最大编号。
      episode_id = config.legacy_ring ? scanLatestEpisodeSlot(task_dir) : scanLastEpisodeId(task_dir);
      WBC_LOG_INFO(kLogTag, "数据集目录: {}，已有 episode 编号: {}", task_dir.string(),
                   episode_id);
    }
    // 图像服务不可用不影响录制：拉流失败时所有图像用黑屏代替。
    if (config.record_images) {
      if (!image_receiver.start()) {
        WBC_LOG_WARN(kLogTag, "图像拉流未启动，录制将使用黑屏图像");
      }
    }
    camera_info.start();
    writer_thread = std::thread(&Impl::writerLoop, this);
    sampler_thread = std::thread(&Impl::samplerLoop, this);
  }

  // 停止采样线程与写盘线程。返回 false 表示写盘线程卡死（等待收尾超时），线程已 detach，
  // 调用方必须放弃析构本对象（泄漏），否则写盘线程会访问已释放的内存。
  bool shutdownWriter() {
    stop();
    {
      // 采样线程先退出：它只往写盘队列里放帧，不会再触碰本对象。
      std::lock_guard<std::mutex> lock(mutex);
      stop_sampler = true;
    }
    sampler_cv.notify_all();
    if (sampler_thread.joinable()) {
      sampler_thread.join();
    }
    bool timed_out = false;
    {
      // 上一条 episode 可能还在收尾：等写盘线程写完汇总并关闭文件后再让线程退出。
      std::unique_lock<std::mutex> lock(mutex);
      if (!finalize_cv.wait_for(lock, kFinalizeWaitTimeout, [this] { return !finalizing; })) {
        timed_out = true;
      }
      stop_writer = true;
    }
    queue_cv.notify_all();
    if (writer_thread.joinable()) {
      if (timed_out) {
        // 写盘线程仍卡在磁盘 I/O 上：不再等待它，让进程能正常退出。
        WBC_LOG_ERROR(kLogTag, "写盘线程 {} 秒内未完成收尾，放弃等待并直接退出",
                      kFinalizeWaitTimeout.count());
        writer_thread.detach();
        writer_abandoned = true;
      } else {
        writer_thread.join();
      }
    }
    camera_info.stop();
    if (!writer_abandoned) {
      image_receiver.stop();
    }
    return !writer_abandoned;
  }

  json cameraStatusJson() const {
    json cameras = nullptr;
    {
      std::lock_guard<std::mutex> lock(camera_mutex);
      if (!camera_status_json.empty()) {
        try {
          cameras = json::parse(camera_status_json);
        } catch (const std::exception&) {
          cameras = nullptr;
        }
      }
    }
    return cameras;
  }

  json makeInfo() const {
    json cameras = cameraStatusJson();
    return {
        {"version", "1.0.0"},
        {"robot", std::string(kRobotId) + " " + toString(config.eef)},
        {"date", formatLocalDate("%Y-%m-%d")},
        {"author", kAuthor},
        {"image", {{"width", kColorWidth}, {"height", kColorHeight}, {"fps", config.frequency}}},
        {"depth", {{"width", kDepthWidth}, {"height", kDepthHeight}, {"fps", config.frequency}}},
        {"audio",
         {{"sample_rate", 16000}, {"channels", 1}, {"format", "PCM"}, {"bits", 16}}},
        {"joint_names",
         {
             {"left_arm",
              {"kLeftShoulderPitch", "kLeftShoulderRoll", "kLeftShoulderYaw", "kLeftElbow",
               "kLeftWristRoll", "kLeftWristPitch", "kLeftWristyaw"}},
             {"left_ee", json::array()},
             {"right_arm", json::array()},
             {"right_ee", json::array()},
             {"body", json::array()},
         }},
        {"tactile_names", {{"left_ee", json::array()}, {"right_ee", json::array()}}},
        {"sim_state", ""},
        // image_server /api/camera/status 的快照：相机组合、型号/序列号、彩色与深度内参、
        // depth_scale、最近一帧的采集时间/设备时间戳/设备帧号。接口不可用时为 null。
        {"cameras", cameras},
    };
  }

  json makeText() const {
    return {
        {"goal", config.task_goal},
        {"desc", "task description"},
        {"steps", "step1: do this; step2: do that; ..."},
    };
  }

  bool start() {
    std::unique_lock<std::mutex> lock(mutex);
    if (recording) {
      WBC_LOG_WARN(kLogTag, "已在录制中，忽略重复的 start()");
      return true;
    }
    // 上一条 episode 可能还在收尾：绝不阻塞主循环线程，立即返回 false，由调用方稍后重试。
    if (finalizing) {
      WBC_LOG_INFO(kLogTag, "上一条 episode 仍在保存，暂时不能开始新的录制");
      return false;
    }
    std::error_code ec;
    fs::create_directories(task_dir, ec);
    if (ec) {
      WBC_LOG_ERROR(kLogTag, "创建数据集目录 {} 失败: {}", task_dir.string(), ec.message());
      return false;
    }
    const int next_id = config.legacy_ring
                            ? (episode_id < 0 ? 0 : (episode_id + 1) % kMaxSavedEpisodes)
                            : scanLastEpisodeId(task_dir) + 1;
    const fs::path path = task_dir / episodeFileName(next_id);
    if (config.legacy_ring && fs::exists(path, ec)) {
      WBC_LOG_INFO(kLogTag, "旧版环形布局：覆盖槽位 {}", next_id);
    }
    try {
      writer.open(path.string());
      const json meta = {{"info", makeInfo()}, {"text", makeText()}};
      writer.writeMeta(meta.dump(), static_cast<uint64_t>(systemNowNs()));
    } catch (const std::exception& e) {
      WBC_LOG_ERROR(kLogTag, "开始录制失败（{}）: {}", path.string(), e.what());
      closeQuietly();
      std::error_code remove_ec;
      fs::remove(path, remove_ec);
      return false;
    }

    episode_id = next_id;
    episode_path = path.string();
    written_frames = 0;
    dropped_frames = 0;
    saved = false;
    paused = false;
    resume_pending = false;
    warned_odometry.store(false);
    warned_joints.store(false);
    // 采样网格从当前时刻开始；start() 之前的提交不算新提交，不产生帧。
    sampled_seq = submit_seq;
    restartSampleGrid(std::chrono::steady_clock::now());
    recording = true;
    sampler_cv.notify_all();
    WBC_LOG_INFO(kLogTag, "开始录制: {}", episode_path);
    return true;
  }

  // 采样周期（纳秒）：固定网格，1e9 / frequency。
  std::chrono::nanoseconds samplePeriod() const {
    return std::chrono::nanoseconds(1000000000LL / config.frequency);
  }

  // 把采样网格重新锚定到 now：下一个采样时刻就是 now，名义时间戳取此刻的系统时钟。
  // 调用时必须持有 mutex。
  void restartSampleGrid(std::chrono::steady_clock::time_point now) {
    next_sample_at = now;
    next_sample_time_ns = static_cast<uint64_t>(systemNowNs());
  }

  // 立即返回，不等待写盘：停止接收新帧后交给写盘线程收尾
  // （队列排空 → 写汇总 → 关闭文件 → 置 saved → 调用保存回调）。
  void stop() {
    std::lock_guard<std::mutex> lock(mutex);
    if (!recording) {
      return;
    }
    recording = false;
    paused = false;
    resume_pending = false;
    finalizing = true;
    queue_cv.notify_one();    // 队列为空时写盘线程正阻塞在等待上
    sampler_cv.notify_all();  // 采样线程停止采样
  }

  void setSaveCallback(std::function<void(bool)> callback) {
    std::lock_guard<std::mutex> lock(mutex);
    save_callback = std::move(callback);
  }

  // 写盘线程：队列已排空且已停止录制，写汇总并关闭文件。调用前不持有锁。
  void finalizeEpisode() {
    size_t frames = 0;
    size_t dropped = 0;
    std::string path;
    double duration_s = 0.0;
    {
      std::lock_guard<std::mutex> lock(mutex);
      frames = written_frames;
      dropped = dropped_frames;
      path = episode_path;
      duration_s = static_cast<double>(frames) / config.frequency;
    }
    bool ok = true;
    try {
      // 收尾汇总：与旧版一样同时带上 info/text，旧回放读到这条汇总消息时仍能解析；
      // 再带一次相机信息：录制开始时接口若不可用、中途恢复，这里能补上。
      json cameras = cameraStatusJson();
      const json summary = {{"info", makeInfo()},
                            {"text", makeText()},
                            {"total_frames", frames},
                            {"duration_s", duration_s},
                            {"dropped_frames", dropped},
                            {"cameras", cameras}};
      writer.writeMeta(summary.dump(), static_cast<uint64_t>(systemNowNs()));
      writer.finish();
    } catch (const std::exception& e) {
      WBC_LOG_ERROR(kLogTag, "保存 {} 失败: {}", path, e.what());
      closeQuietly();
      ok = false;
    }

    std::function<void(bool)> callback;
    {
      std::lock_guard<std::mutex> lock(mutex);
      saved = ok;
      finalizing = false;
      callback = save_callback;
    }
    finalize_cv.notify_all();
    if (ok) {
      WBC_LOG_INFO(kLogTag, "已保存 | 帧数: {} | 时长: {:.2f} s | {}", frames, duration_s, path);
    }
    if (!callback) {
      return;
    }
    try {
      callback(ok);
    } catch (const std::exception& e) {
      WBC_LOG_ERROR(kLogTag, "保存回调异常: {}", e.what());
    }
  }

  void pause() {
    std::lock_guard<std::mutex> lock(mutex);
    if (!recording || paused) {
      return;
    }
    paused = true;
    resume_pending = false;
    sampler_cv.notify_all();  // 采样线程停止采样
    WBC_LOG_INFO(kLogTag, "录制已暂停");
  }

  void requestResume() {
    std::lock_guard<std::mutex> lock(mutex);
    if (!recording || !paused) {
      return;
    }
    resume_pending = true;  // 在下一帧提交时正式恢复
  }

  bool deleteLastEpisode() {
    std::unique_lock<std::mutex> lock(mutex);
    if (recording) {
      return false;
    }
    // 上一条 episode 可能还在收尾：绝不阻塞主循环线程，立即返回 false，由调用方稍后重试。
    if (finalizing) {
      WBC_LOG_INFO(kLogTag, "上一条 episode 仍在保存，暂时不能删除");
      return false;
    }
    if (episode_id < 0) {
      return false;
    }
    const fs::path path = task_dir / episodeFileName(episode_id);
    std::error_code ec;
    if (!fs::remove(path, ec) || ec) {
      WBC_LOG_WARN(kLogTag, "删除 {} 失败: {}", path.string(), ec.message());
      return false;
    }
    if (config.legacy_ring) {
      // 旧版：槽位编号不递增，删除后按修改时间重新确定"最新"。
      episode_id = scanLatestEpisodeSlot(task_dir);
    } else {
      --episode_id;
      while (episode_id >= 0 && !fs::exists(task_dir / episodeFileName(episode_id), ec)) {
        --episode_id;
      }
    }
    saved = false;
    episode_path.clear();
    WBC_LOG_INFO(kLogTag, "已删除上一条 episode: {}", path.string());
    return true;
  }

  // 不做节流：只保存最近一次提交，由采样线程在下一个采样时刻采用。
  // 录制中且未暂停的提交才算数；恢复请求在这里生效（网格从此刻重新开始）。
  void submitFrame(const std::string& name, const std::vector<double>& action_frame) {
    std::lock_guard<std::mutex> lock(mutex);
    if (!recording) {
      return;
    }
    if (resume_pending) {
      paused = false;
      resume_pending = false;
      restartSampleGrid(std::chrono::steady_clock::now());
      sampler_cv.notify_all();
      WBC_LOG_INFO(kLogTag, "录制已恢复");
    }
    if (paused) {
      return;
    }
    latest_name = name;
    latest_action = action_frame;
    ++submit_seq;
  }

  // 采样线程：录制中且未暂停时按固定网格等间隔采样。
  //   - 每个采样时刻：最近一次提交的序号大于上次已采样的序号时取它，连同此刻的机器人状态、
  //     末端状态、图像快照组成一帧，sample_time_ns 取名义网格时刻，推入写盘队列；
  //   - 没有新的提交（主循环停顿等）时不产生帧；
  //   - 落后超过一个周期时沿原网格跳过整数个周期（下一个采样点落在"当前时刻之后一个周期内"），
  //     既不突发补采，也不把名义时间轴重新锚定到系统时钟——相邻帧的间隔因此始终是周期的整数倍；
  //   - 快照在锁外采集，锁内只做拷贝与入队；日志一律在锁外打印（spdlog 同步写 + 刷盘，
  //     占着 mutex 会阻塞 50 Hz 主循环的 submitFrame / isRecording）。
  void samplerLoop() {
    std::unique_lock<std::mutex> lock(mutex);
    while (!stop_sampler) {
      sampler_cv.wait(lock, [this] { return stop_sampler || (recording && !paused); });
      while (!stop_sampler && recording && !paused) {
        const auto now = std::chrono::steady_clock::now();
        if (now < next_sample_at) {
          sampler_cv.wait_until(lock, next_sample_at);
          continue;  // 唤醒后重新检查录制 / 暂停状态与是否已到采样时刻
        }
        const std::chrono::nanoseconds period = samplePeriod();
        const auto late = now - next_sample_at;
        if (late > period) {
          // skip 取"落后量 / 周期 + 1"：跳过之后下一个采样点在 (now, now + period] 内。
          const int64_t skip = late.count() / period.count() + 1;
          next_sample_at += skip * period;
          next_sample_time_ns += static_cast<uint64_t>(skip * period.count());
          logGridSkip(lock, late, skip);
          continue;
        }
        if (late > kSampleLateThreshold) {
          logSampleLate(lock, late);
        }
        const uint64_t nominal_time_ns = next_sample_time_ns;
        next_sample_at += period;
        next_sample_time_ns += static_cast<uint64_t>(period.count());
        if (submit_seq <= sampled_seq) {
          continue;  // 没有新的提交
        }
        PendingFrame frame;
        frame.sample_time_ns = nominal_time_ns;
        frame.name = latest_name;
        frame.action_frame = latest_action;
        sampled_seq = submit_seq;

        // 快照在锁外采集：拷贝图像引用与状态可能需要几百微秒，不阻塞状态查询与主循环。
        lock.unlock();
        frame.robot_q_current = snapshotRobotQ();
        frame.hand_state = hand_state.state();
        frame.hand_cmd = hand_state.command();
        snapshotImages(frame, static_cast<int64_t>(
                                  std::chrono::duration_cast<std::chrono::nanoseconds>(
                                      std::chrono::steady_clock::now().time_since_epoch())
                                      .count()));
        lock.lock();

        // 采集快照期间已停止录制或已暂停：这一帧作废（pause() / stop() 返回后不再有新帧入队）。
        if (!recording || paused) {
          continue;
        }
        bool warn_dropped = false;
        size_t dropped_total = 0;
        int64_t drop_suppressed = 0;
        if (queue.size() >= kMaxPendingFrames) {
          queue.pop_front();
          ++dropped_frames;
          warn_dropped = drop_warn.allow();
          dropped_total = dropped_frames;
          drop_suppressed = drop_warn.takeSuppressed();
        }
        queue.push_back(std::move(frame));
        queue_cv.notify_one();
        if (warn_dropped) {
          // 锁内只做计数与入队，告警在放锁之后打印。
          lock.unlock();
          WBC_LOG_WARN(kLogTag,
                       "写盘队列已满（{} 帧），丢弃最旧的一帧（本条 episode 累计丢弃 {} 帧，"
                       "期间另有 {} 次未记录）",
                       kMaxPendingFrames, dropped_total, drop_suppressed);
          lock.lock();
        }
      }
    }
  }

  // 采样线程轻微晚到（未超过一个周期）的限频 debug 日志：名义时刻不受影响。
  // 调用时持有 lock；日志在放锁之后打印，返回前重新加锁。
  void logSampleLate(std::unique_lock<std::mutex>& lock, std::chrono::nanoseconds late) {
    if (!late_warn.allow()) {
      return;
    }
    const int64_t suppressed = late_warn.takeSuppressed();
    const int64_t late_us =
        std::chrono::duration_cast<std::chrono::microseconds>(late).count();
    lock.unlock();
    WBC_LOG_DEBUG(kLogTag, "采样线程晚到 {} us（期间另有 {} 次未记录）", late_us, suppressed);
    lock.lock();
  }

  // 采样线程落后超过一个周期、网格跳过 skip 个周期的限频 WARN 日志（单独限频，不被轻微晚到的
  // debug 日志挤掉）：数据集里这一段的间隔是多个周期。调用时持有 lock；
  // 放锁之后打印，返回前重新加锁。
  void logGridSkip(std::unique_lock<std::mutex>& lock, std::chrono::nanoseconds late,
                   int64_t skip) {
    if (!grid_skip_warn.allow()) {
      return;
    }
    const int64_t suppressed = grid_skip_warn.takeSuppressed();
    const int64_t late_us =
        std::chrono::duration_cast<std::chrono::microseconds>(late).count();
    lock.unlock();
    WBC_LOG_WARN(kLogTag,
                 "采样线程落后 {} us（超过一个周期），网格沿原网格跳过 {} 个周期，"
                 "名义时刻比系统时钟落后这段时间（期间另有 {} 次未记录）",
                 late_us, skip, suppressed);
    lock.lock();
  }

  // robot_q_current（36 维）：前 7 维取里程计（位置 3 + 四元数 4），
  // 后 29 维取关节位置。未收到数据时对应部分填 0（四元数填 (1,0,0,0)），并只告警一次。
  std::vector<double> snapshotRobotQ() {
    std::vector<double> q(kRobotQDims, 0.0);
    q[3] = 1.0;

    std::array<double, kOdomDims> odometry{};
    if (robot_state.odometry(odometry)) {
      std::copy(odometry.begin(), odometry.end(), q.begin());
    } else if (!warned_odometry.exchange(true)) {
      WBC_LOG_WARN(kLogTag, "尚未收到 rt/odommodestate，里程计部分暂填 0");
    }

    std::array<double, kJointCount> joints{};
    if (robot_state.jointPositions(joints)) {
      std::copy(joints.begin(), joints.end(), q.begin() + static_cast<std::ptrdiff_t>(kOdomDims));
    } else if (!warned_joints.exchange(true)) {
      WBC_LOG_WARN(kLogTag, "尚未收到 rt/lowstate，关节位置暂填 0");
    }
    return q;
  }

  // 刷新相机管理接口缓存（每秒一次）。解析 realsense 数组里的 name/depth_scale，
  // 供帧里的深度条目和 episode 元数据使用。接口不可用时保持上一次值（或 0）。
  void refreshCameraInfo(int64_t now_ns) {
    if (!config.camera_api_enabled) {
      return;
    }
    if (last_camera_refresh_ns != 0 && now_ns - last_camera_refresh_ns < kCameraRefreshIntervalNs) {
      return;
    }
    last_camera_refresh_ns = now_ns;
    const std::string status = camera_info.statusJson();
    if (status.empty()) {
      return;
    }
    try {
      const json parsed = json::parse(status);
      double head_scale = 0.0;
      double left_scale = 0.0;
      double right_scale = 0.0;
      const auto cameras_it = parsed.find("realsense");
      if (cameras_it != parsed.end() && cameras_it->is_array()) {
        for (const json& camera : *cameras_it) {
          const auto name_it = camera.find("name");
          const auto scale_it = camera.find("depth_scale");
          if (name_it == camera.end() || !name_it->is_string() || scale_it == camera.end() ||
              !scale_it->is_number()) {
            continue;
          }
          const std::string name = name_it->get<std::string>();
          const double scale = scale_it->get<double>();
          if (name == "head") {
            head_scale = scale;
          } else if (name == "left") {
            left_scale = scale;
          } else if (name == "right") {
            right_scale = scale;
          }
        }
      }
      std::lock_guard<std::mutex> lock(camera_mutex);
      camera_status_json = status;
      camera_head_depth_scale = head_scale;
      camera_left_depth_scale = left_scale;
      camera_right_depth_scale = right_scale;
    } catch (const std::exception&) {
      // 非法 JSON：丢弃本次结果，下一轮再试。
    }
  }

  // 图像快照只取引用（latestShared），不在采样线程上拷贝整帧像素。
  void snapshotImages(PendingFrame& frame, int64_t now_ns) {
    refreshCameraInfo(now_ns);
    image_receiver.latestShared(ImageId::HeadStereo, frame.head);
    image_receiver.latestShared(ImageId::HeadRgb, frame.head_rgb);
    image_receiver.latestShared(ImageId::HeadDepth, frame.head_depth);
    image_receiver.latestShared(ImageId::LeftRgb, frame.left_rgb);
    image_receiver.latestShared(ImageId::RightRgb, frame.right_rgb);
    image_receiver.latestShared(ImageId::LeftDepth, frame.left_depth);
    image_receiver.latestShared(ImageId::RightDepth, frame.right_depth);
    frame.head_stereo_seen = image_receiver.stats(ImageId::HeadStereo).complete_frames > 0;
    frame.head_rgb_seen = image_receiver.stats(ImageId::HeadRgb).complete_frames > 0;
    frame.head_depth_seen = image_receiver.stats(ImageId::HeadDepth).complete_frames > 0;
    frame.left_depth_seen = image_receiver.stats(ImageId::LeftDepth).complete_frames > 0;
    frame.right_depth_seen = image_receiver.stats(ImageId::RightDepth).complete_frames > 0;
    // 粘性标志在这里更新：快照到的这一帧以 zstd 标识开头就置位，之后不再清除。
    // 快照过期 / 缺失时没有数据可看，标志保持原值。
    if (startsWithZstdMagic(imageData(frame.head_depth))) {
      head_depth_zstd = true;
    }
    if (startsWithZstdMagic(imageData(frame.left_depth))) {
      left_depth_zstd = true;
    }
    if (startsWithZstdMagic(imageData(frame.right_depth))) {
      right_depth_zstd = true;
    }
    frame.head_depth_zstd_seen = head_depth_zstd;
    frame.left_depth_zstd_seen = left_depth_zstd;
    frame.right_depth_zstd_seen = right_depth_zstd;
    {
      std::lock_guard<std::mutex> lock(camera_mutex);
      frame.head_depth_scale = camera_head_depth_scale;
      frame.left_depth_scale = camera_left_depth_scale;
      frame.right_depth_scale = camera_right_depth_scale;
    }
  }

  void writerLoop() {
    while (true) {
      PendingFrame pending;
      {
        std::unique_lock<std::mutex> lock(mutex);
        queue_cv.wait(lock, [this] { return stop_writer || !queue.empty() || finalizing; });
        if (queue.empty()) {
          // 队列已排空：先收尾（即使析构已请求退出，也要把文件写完），再考虑退出。
          if (finalizing) {
            lock.unlock();
            finalizeEpisode();
            continue;
          }
          if (stop_writer) {
            return;
          }
          continue;  // 虚假唤醒
        }
        pending = std::move(queue.front());
        queue.pop_front();
      }

      try {
        // idx 在落盘时编号：即使队列溢出丢过帧，文件里的 idx 仍从 0 连续递增。
        writeFrame(pending, written_frames);
        std::lock_guard<std::mutex> lock(mutex);
        ++written_frames;
      } catch (const std::exception& e) {
        WBC_LOG_ERROR(kLogTag, "写入帧失败: {}", e.what());
      }
    }
  }

  void writeFrame(const PendingFrame& frame, size_t idx) {
    const json frame_json = {
        {"idx", idx},
        {"sample_time_ns", frame.sample_time_ns},
        {"colors", buildColors(frame)},
        {"depths", buildDepths(frame)},
        {"states",
         {
             {"robot_q_current", frame.robot_q_current},
             {"hand_state", frame.hand_state},
         }},
        {"actions",
         {
             {"name", frame.name},
             {"frame", frame.action_frame},
             {"hand_cmd", frame.hand_cmd},
         }},
        {"tactiles", nullptr},
        {"audios", nullptr},
        {"sim_state", nullptr},
    };
    writer.writeFrame(frame_json.dump(), frame.sample_time_ns);
  }

  // colors：color_0 头左目、color_1 头右目、color_2 左腕、color_3 右腕。
  json buildColors(const PendingFrame& frame) {
    json colors = json::object();
    std::string left;
    std::string right;
    if (splitHeadStereo(imageData(frame.head), left, right)) {
      colors["color_0"] = imageEntry("jpeg", kColorWidth, kColorHeight, kColorChannels, left);
      colors["color_1"] = imageEntry("jpeg", kColorWidth, kColorHeight, kColorChannels, right);
    } else {
      const std::string& black = blackColorData();
      colors["color_0"] = imageEntry("jpeg", kColorWidth, kColorHeight, kColorChannels, black);
      colors["color_1"] = imageEntry("jpeg", kColorWidth, kColorHeight, kColorChannels, black);
    }
    colors["color_2"] = wristEntry(frame.left_rgb);
    colors["color_3"] = wristEntry(frame.right_rgb);
    // D435i 头部 RGB（image_server 0x06）：键名 head_rgb，独立于双目切分出来的 color_0/1。
    // 该流曾经出现过就写这个键，之后的帧缺失时用黑图占位。
    if (frame.head_rgb_seen) {
      colors["head_rgb"] = wristEntry(frame.head_rgb);
    }
    return colors;
  }

  // 手腕 / 头部 D435i RGB：直接保存原始 JPEG 字节，宽高取自 JPEG 头部。缺图或头部解析失败时用黑图。
  json wristEntry(const std::shared_ptr<const ImageFrame>& image) {
    const std::vector<uint8_t>& jpeg = imageData(image);
    int width = 0;
    int height = 0;
    if (!jpeg.empty() && readJpegSize(jpeg, width, height)) {
      return imageEntry("jpeg", width, height, kColorChannels,
                        base64Encode(jpeg.data(), jpeg.size()), image.get());
    }
    return imageEntry("jpeg", kColorWidth, kColorHeight, kColorChannels, blackColorData());
  }

  // 把头部双目 JPEG（1280x480）解码后左右切分，再分别编码为 JPEG。
  // 数据缺失或尺寸不符时返回 false，由调用方用黑图代替。
  bool splitHeadStereo(const std::vector<uint8_t>& head, std::string& left, std::string& right) {
    if (head.empty()) {
      return false;
    }
    int width = 0;
    int height = 0;
    std::vector<uint8_t> rgb;
    if (!decodeJpeg(head.data(), head.size(), width, height, rgb)) {
      WBC_LOG_DEBUG(kLogTag, "头部双目图解码失败，使用黑图");
      return false;
    }
    if (width != kHeadWidth || height != kHeadHeight) {
      WBC_LOG_DEBUG(kLogTag, "头部双目图尺寸不符（{}x{}），使用黑图", width, height);
      return false;
    }
    const size_t half_pixels = static_cast<size_t>(kColorWidth) * kColorHeight;
    std::vector<uint8_t> left_rgb(half_pixels * kColorChannels);
    std::vector<uint8_t> right_rgb(half_pixels * kColorChannels);
    for (int y = 0; y < height; ++y) {
      const uint8_t* row = rgb.data() + static_cast<size_t>(y) * kColorWidth * 2 * kColorChannels;
      std::memcpy(left_rgb.data() + static_cast<size_t>(y) * kColorWidth * kColorChannels, row,
                  static_cast<size_t>(kColorWidth) * kColorChannels);
      std::memcpy(right_rgb.data() + static_cast<size_t>(y) * kColorWidth * kColorChannels,
                  row + static_cast<size_t>(kColorWidth) * kColorChannels,
                  static_cast<size_t>(kColorWidth) * kColorChannels);
    }
    std::vector<uint8_t> left_jpeg;
    std::vector<uint8_t> right_jpeg;
    if (!encodeJpeg(left_rgb.data(), kColorWidth, kColorHeight, kSplitJpegQuality, left_jpeg) ||
        !encodeJpeg(right_rgb.data(), kColorWidth, kColorHeight, kSplitJpegQuality, right_jpeg)) {
      WBC_LOG_DEBUG(kLogTag, "头部双目图重编码失败，使用黑图");
      return false;
    }
    left = base64Encode(left_jpeg.data(), left_jpeg.size());
    right = base64Encode(right_jpeg.data(), right_jpeg.size());
    return true;
  }

  // depths：depth_0 左腕、depth_1 右腕。某一路深度流自采集器构造以来从未收到过完整帧时不写
  // 对应的键（两路都没有时为空对象）；否则该路缺失、过期或无效时写全 0 的占位帧。
  // 深度按 image_server 发来的格式自动选择流程（见 record/depth_format.h）：
  // zstd 帧原样保存（不解压、不重编码），未压缩的 Z16 编码为 16 位 PNG。
  // 判定按接收器的累计统计逐帧进行（不随 episode 重置）：某一路的深度流中途才出现时，
  // 该键从出现的那一帧起才有；键一旦出现就不会再消失（之后的帧写占位帧）。
  json buildDepths(const PendingFrame& frame) {
    json depths = json::object();
    if (!frame.left_depth_seen && !frame.right_depth_seen && !frame.head_depth_seen) {
      return depths;
    }
    if (frame.left_depth_seen) {
      appendDepth(depths, "depth_0", frame.left_depth, frame.left_depth_zstd_seen,
                  frame.left_depth_scale);
    }
    if (frame.right_depth_seen) {
      appendDepth(depths, "depth_1", frame.right_depth, frame.right_depth_zstd_seen,
                  frame.right_depth_scale);
    }
    // D435i 头部深度（image_server 0x07）：键名 head_depth。该流曾经出现过就写这个键。
    if (frame.head_depth_seen) {
      appendDepth(depths, "head_depth", frame.head_depth, frame.head_depth_zstd_seen,
                  frame.head_depth_scale);
    }
    return depths;
  }

  // 一路深度：
  //   - 帧过期或缺失（没有数据）→ 占位帧；
  //   - 以 zstd 标识开头（长度 >= 4 且前 4 字节匹配）→ 原样保存字节，encoding "zstd"；
  //   - 否则长度恰为 kRawDepthBytes → 编码为 16 位 PNG，encoding "png"；编码失败时限频记 ERROR
  //     并写占位帧；
  //   - 其余长度 → 限频 WARN 并写占位帧。
  // zstd_seen 是该路流的粘性标志（采样线程更新），决定占位帧用哪种形式。
  void appendDepth(json& depths, const char* key, const std::shared_ptr<const ImageFrame>& image,
                   bool zstd_seen, double depth_scale) {
    const std::vector<uint8_t>& raw = imageData(image);
    if (raw.empty()) {
      depths[key] = zeroDepthEntry(zstd_seen, depth_scale);  // 帧过期或缺失
      return;
    }
    if (startsWithZstdMagic(raw)) {
      depths[key] = imageEntry("zstd", kDepthWidth, kDepthHeight, kDepthChannels,
                               base64Encode(raw.data(), raw.size()), image.get(), depth_scale);
      return;
    }
    if (raw.size() == kRawDepthBytes) {
      std::string png_data;
      if (encodeRawDepthPng(raw, png_data)) {
        depths[key] = imageEntry("png", kDepthWidth, kDepthHeight, kDepthChannels, png_data,
                                 image.get(), depth_scale);
        return;
      }
      if (depth_png_error.allow()) {
        WBC_LOG_ERROR(kLogTag, "{} 深度编码为 16 位 PNG 失败，改用全 0 深度占位帧"
                               "（期间另有 {} 次未记录）",
                      key, depth_png_error.takeSuppressed());
      }
      depths[key] = zeroDepthEntry(zstd_seen, depth_scale);
      return;
    }
    // 尺寸不符（服务端分辨率变化或数据异常）：与缺图一样写全 0 深度占位帧。
    // 这一路自采集器构造以来收到过完整帧，键已经出现过，写占位帧保证它之后的帧不会缺这个键。
    if (depth_size_warn.allow()) {
      WBC_LOG_WARN(kLogTag,
                   "{} 尺寸不符（{} 字节，期望 {} 字节原始 Z16 或 zstd 帧），改用全 0 深度占位帧"
                   "（期间另有 {} 次未记录）",
                   key, raw.size(), kRawDepthBytes, depth_size_warn.takeSuppressed());
    }
    depths[key] = zeroDepthEntry(zstd_seen, depth_scale);
  }

  // 把一帧未压缩的 Z16 字节（614400 字节，640x480 个 uint16 小端）编码成 16 位 PNG（base64）。
  // 失败返回 false。
  static bool encodeRawDepthPng(const std::vector<uint8_t>& raw, std::string& base64_data) {
    const size_t count = raw.size() / 2;
    std::vector<uint16_t> depth(count);
    for (size_t i = 0; i < count; ++i) {
      depth[i] = static_cast<uint16_t>(raw[2 * i] | (raw[2 * i + 1] << 8));
    }
    std::vector<uint8_t> png;
    if (!encodePng16(depth.data(), kDepthWidth, kDepthHeight, png)) {
      return false;
    }
    base64_data = base64Encode(png.data(), png.size());
    return true;
  }

  // 全 0 深度占位帧，按该路流的形式选择：
  //   - 出现过 zstd 帧 → 全 0 的 zstd 帧（base64 常量）；
  //   - 否则（未压缩流，或只收到过长度不符的帧）→ 全 0 的 16 位 PNG（首次使用时编码并缓存）。
  json zeroDepthEntry(bool zstd_seen, double depth_scale) {
    if (zstd_seen) {
      return imageEntry("zstd", kDepthWidth, kDepthHeight, kDepthChannels, kZeroDepthZstdBase64,
                        nullptr, depth_scale);
    }
    return imageEntry("png", kDepthWidth, kDepthHeight, kDepthChannels, zeroDepthPngData(),
                      nullptr, depth_scale);
  }

  // 640x480 全 0 深度的 16 位 PNG（base64），首次使用时生成并缓存（写盘线程独占）。
  // 编码失败时返回空串并限频记 ERROR（调用方照常写一个 "png" 条目，data 为空）。
  const std::string& zeroDepthPngData() {
    if (zero_depth_png_data.empty()) {
      const std::vector<uint16_t> zero(static_cast<size_t>(kDepthWidth) * kDepthHeight, 0);
      std::vector<uint8_t> png;
      if (!encodePng16(zero.data(), kDepthWidth, kDepthHeight, png)) {
        if (depth_png_error.allow()) {
          WBC_LOG_ERROR(kLogTag, "全 0 深度 PNG 占位帧编码失败（期间另有 {} 次未记录）",
                        depth_png_error.takeSuppressed());
        }
        return zero_depth_png_data;
      }
      zero_depth_png_data = base64Encode(png.data(), png.size());
    }
    return zero_depth_png_data;
  }

  // 640x480 黑图 JPEG（base64），首次使用时生成并缓存。
  const std::string& blackColorData() {
    if (black_color_data.empty()) {
      const std::vector<uint8_t> black(static_cast<size_t>(kColorWidth) * kColorHeight *
                                           kColorChannels,
                                       0);
      std::vector<uint8_t> jpeg;
      if (!encodeJpeg(black.data(), kColorWidth, kColorHeight, kSplitJpegQuality, jpeg)) {
        WBC_LOG_ERROR(kLogTag, "黑图编码失败");
        return black_color_data;
      }
      black_color_data = base64Encode(jpeg.data(), jpeg.size());
    }
    return black_color_data;
  }

  // 出错路径上关闭文件：尽力写完文件尾，异常一律吞掉（错误已由调用方记录）。
  void closeQuietly() {
    try {
      writer.finish();
    } catch (const std::exception&) {
    }
  }
};

Recorder::Recorder(const RecorderConfig& config, const robot::RobotStateMonitor& robot_state,
                   const eef::HandStateMonitor& hand_state)
    : impl_(std::make_unique<Impl>(config, robot_state, hand_state)) {}

Recorder::~Recorder() {
  if (!impl_->shutdownWriter()) {
    // 写盘线程卡死并已 detach：泄漏 Impl，避免线程访问已释放的内存（进程即将退出）。
    impl_.release();
  }
}

bool Recorder::start() { return impl_->start(); }

void Recorder::stop() { impl_->stop(); }

void Recorder::setSaveCallback(std::function<void(bool saved)> callback) {
  impl_->setSaveCallback(std::move(callback));
}

void Recorder::pause() { impl_->pause(); }

void Recorder::requestResume() { impl_->requestResume(); }

bool Recorder::deleteLastEpisode() { return impl_->deleteLastEpisode(); }

bool Recorder::isRecording() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->recording;
}

bool Recorder::isPaused() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->paused;
}

bool Recorder::isFinalizing() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->finalizing;
}

bool Recorder::episodeSaved() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->saved;
}

std::string Recorder::currentEpisodePath() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->episode_path;
}

bool Recorder::latestImage(ImageId id, std::shared_ptr<const ImageFrame>& frame) const {
  return impl_->image_receiver.latestShared(id, frame);
}

std::string Recorder::datasetDirectory() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->task_dir.string();
}

void Recorder::submitFrame(const std::string& name, const std::vector<double>& action_frame) {
  impl_->submitFrame(name, action_frame);
}

}  // namespace wbc::record
