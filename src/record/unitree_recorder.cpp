// 职责：unitree 格式数据采集器的实现。磁盘格式与
// reference/xr_teleoperate/teleop/utils/episode_writer.py 完全一致：
//   - data.json 以文本方式流式写出："{\n"、'"info": <json>,\n'、'"text": <json>,\n'、'"data": [\n'，
//     之后每帧追加 json.dumps(item, ensure_ascii=False, indent=4) 的等价文本（项与项之间 ",\n"），
//     保存时补上 "\n]\n}"；
//   - 每帧的各路彩色图编码为 JPEG（质量 95、4:2:0）写入 colors/%06d_color_N.jpg，
//     colors 里对应的值换成相对路径；本帧缺失的相机不写占位图，colors 里也不出现该键；
//   - info 里的图像 / 深度尺寸固定写 640x480，与实际帧尺寸无关。
//
// 线程模型：
//   - 主循环线程调用 submitFrame() / start() / stop() / pause() / requestResume() /
//     deleteLastEpisode() 与各状态查询：只做短暂加锁。start() / deleteLastEpisode() 的磁盘
//     操作在状态锁（mutex）之外进行，由 control_mutex 串行化；
//   - 采样线程：录制中且未暂停时按固定网格（1e9 / frequency 纳秒）等间隔采样，
//     只在上一采样时刻之后有新提交时取最近一次提交，推入写盘队列；落后超过一个周期时
//     沿原网格跳过整数个周期，不突发补采；
//   - 写盘线程：从队列取帧，编码 JPEG、追加 JSON 文本；stop() 之后在队列排空后补文件尾、
//     关闭文件、置 saved 并调用保存回调。单帧异常只记日志（与参考实现一致）。
// stop() 立即返回；start() / deleteLastEpisode() 在上一条 episode 仍在收尾时立即返回 false；
// 只有析构函数会等收尾完成（带超时，写盘线程卡死时放弃等待）。

#include "record/unitree_recorder.h"

#include <algorithm>
#include <charconv>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <ctime>
#include <deque>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "common/logging.h"
#include "record/image_codec.h"

namespace wbc::record {
namespace {

// 本模块日志的模块标签（WBC_LOG_* 的第一个参数）。
constexpr const char* kLogTag = "record";

// 待清理目录的前缀（deleteLastEpisode 改名后的目录；不含 "episode_"，不参与编号与计数）。
constexpr const char* kTrashPrefix = ".trash_";

using ordered_json = nlohmann::ordered_json;
namespace fs = std::filesystem;

// 彩色图 JPEG 质量：OpenCV cv2.imwrite 的默认值。
constexpr int kJpegQuality = 95;

// info 里图像 / 深度的尺寸：参考实现写死的默认值，与实际帧尺寸无关。
constexpr int kInfoImageWidth = 640;
constexpr int kInfoImageHeight = 480;

// 写盘队列上限：写盘跟不上时丢弃最旧的帧，保证采样线程不被阻塞。
constexpr size_t kMaxPendingFrames = 8;

// 丢帧、采样网格跳过等高频告警的最小间隔。
constexpr auto kWarnInterval = std::chrono::seconds(5);

// 析构时等待写盘线程收尾上一条 episode 的最长时间；超时后放弃等待（进程即将退出）。
constexpr auto kFinalizeWaitTimeout = std::chrono::seconds(10);

constexpr const char* kEpisodePrefix = "episode_";
constexpr const char* kZipSuffix = ".zip";
constexpr const char* kColorsDir = "colors";
constexpr const char* kDepthsDir = "depths";
constexpr const char* kAudiosDir = "audios";
constexpr const char* kDataJson = "data.json";

std::string formatLocalDate(const char* format) {
  const std::time_t now = std::time(nullptr);
  std::tm local{};
  localtime_r(&now, &local);
  char buffer[32] = {};
  std::strftime(buffer, sizeof(buffer), format, &local);
  return buffer;
}

// episode 目录名：episode_ + 编号零填充到 4 位（超过 4 位时原样输出）。
std::string episodeDirName(int id) {
  std::ostringstream name;
  name << kEpisodePrefix << std::setfill('0') << std::setw(4) << id;
  return name.str();
}

// 解析目录名里最后一个 '_' 之后的数字。不是纯数字或超出 int 范围时返回 false。
bool parseEpisodeId(const std::string& name, int& id) {
  const size_t pos = name.rfind('_');
  if (pos == std::string::npos || pos + 1 >= name.size()) {
    return false;
  }
  const std::string digits = name.substr(pos + 1);
  if (digits.size() > 9) {
    return false;  // 超过 int 范围
  }
  int value = 0;
  const char* begin = digits.data();
  const char* end = digits.data() + digits.size();
  const std::from_chars_result result = std::from_chars(begin, end, value);
  if (result.ec != std::errc() || result.ptr != end) {
    return false;
  }
  id = value;
  return true;
}

bool endsWith(const std::string& name, const std::string& suffix) {
  return name.size() >= suffix.size() &&
         name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0;
}

// 扫描任务目录，返回已有 episode 的编号（下一条 episode 的编号为它加 1）：
// 与参考实现一致，取名字含 "episode_" 且不以 ".zip" 结尾的条目里字典序最大者，
// 解析其最后一个 '_' 之后的数字。目录不存在或没有这样的条目时返回 0。
// 字典序最大者无法解析为数字时（参考实现会直接抛异常）记 WARN，
// 退而取所有可解析条目中的最大编号。
int scanLastEpisodeId(const fs::path& dir) {
  std::error_code ec;
  if (!fs::is_directory(dir, ec)) {
    return 0;
  }
  std::vector<std::string> candidates;
  for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) {
    const std::string name = it->path().filename().string();
    if (name.find(kEpisodePrefix) == std::string::npos || endsWith(name, kZipSuffix)) {
      continue;
    }
    candidates.push_back(name);
  }
  if (ec) {
    WBC_LOG_WARN(kLogTag, "扫描数据集目录 {} 时出错: {}", dir.string(), ec.message());
  }
  if (candidates.empty()) {
    return 0;
  }
  const std::string& last = *std::max_element(candidates.begin(), candidates.end());
  int id = 0;
  if (parseEpisodeId(last, id)) {
    return id;
  }
  int fallback = 0;
  for (const std::string& name : candidates) {
    int parsed = 0;
    if (parseEpisodeId(name, parsed)) {
      fallback = std::max(fallback, parsed);
    }
  }
  WBC_LOG_WARN(kLogTag, "episode 条目 {} 的编号无法解析，改用可解析条目中的最大编号 {}",
               last, fallback);
  return fallback;
}

// 限频告警：第一次立即放行，之后两次放行之间至少间隔 interval。
// 只在单个线程内使用（丢帧、网格跳过告警都在采样线程）。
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

}  // namespace

struct UnitreeRecorder::Impl {
  UnitreeRecorderConfig config;
  fs::path task_dir;
  std::string date;  // 构造当天的日期（YYYY-MM-DD），写入 info.date

  // 录制状态、最近一次提交、采样网格与写盘队列共用一把锁。
  mutable std::mutex mutex;
  std::condition_variable queue_cv;     // 有新帧入队、停止录制，或写盘线程需要退出
  std::condition_variable sampler_cv;   // 录制 / 暂停状态变化，或采样线程需要退出
  std::condition_variable finalize_cv;  // 上一条 episode 的收尾已完成
  std::deque<UnitreeFrame> queue;
  bool stop_writer = false;
  bool stop_sampler = false;

  bool recording = false;
  bool paused = false;
  bool resume_pending = false;
  // 写盘线程正在收尾上一条 episode：排空队列、补文件尾、关闭文件。
  // 收尾期间 data.json 只由写盘线程访问，start() / deleteLastEpisode() 立即返回 false。
  bool finalizing = false;
  bool saved = false;
  // start() 正在状态锁之外创建目录、写 data.json 头（磁盘操作由 control_mutex 串行化）。
  bool starting = false;
  bool stop_during_start = false;  // start() 写头的过程中收到了 stop()
  // 每条 episode 收尾完成时由写盘线程调用（saved 表示文件是否成功保存）。
  std::function<void(bool)> save_callback;
  size_t written_frames = 0;  // 已成功写入 data.json 的帧数
  size_t dropped_frames = 0;  // 本条 episode 因写盘队列已满而丢弃的帧数
  int episode_id = 0;         // 上一条 episode 的编号；下一条为它加 1
  std::string episode_path;

  // 最近一次提交（submitFrame 写入，采样线程读取）与采样网格，全部由 mutex 保护。
  uint64_t submit_seq = 0;   // 每次有效提交递增
  uint64_t sampled_seq = 0;  // 已采样的提交序号
  UnitreeFrame latest;
  std::chrono::steady_clock::time_point next_sample_at;

  // 串行化 start() / deleteLastEpisode() 的磁盘操作；主循环的状态查询与提交不需要它。
  std::mutex control_mutex;

  // 以下只由写盘线程访问；start() 在录制开始前、持有 mutex 时设置。
  std::ofstream json_file;
  fs::path color_dir;
  bool first_item = true;

  // 高频告警的限频器（都在采样线程里使用）。
  WarnLimiter drop_warn{kWarnInterval};
  WarnLimiter grid_skip_warn{kWarnInterval};

  std::thread writer_thread;
  std::thread sampler_thread;

  // 后台清理：deleteLastEpisode() 只把目录改名，真正的删除（可能有上万个文件）在这里做，
  // 主循环线程不会被磁盘操作阻塞。
  std::mutex trash_mutex;
  std::condition_variable trash_cv;
  std::deque<fs::path> trash_queue;
  bool stop_trash = false;
  std::thread trash_thread;
  // 析构时写盘线程卡死（超时未收尾）：线程已 detach，本对象必须泄漏，不能再析构。
  bool writer_abandoned = false;

  explicit Impl(const UnitreeRecorderConfig& in_config) : config(in_config) {
    config.frequency = std::max(1, config.frequency);
    task_dir = fs::path(config.dataset_dir) / config.task_name;
    date = formatLocalDate("%Y-%m-%d");
    std::error_code ec;
    fs::create_directories(task_dir, ec);
    if (ec) {
      WBC_LOG_WARN(kLogTag, "创建数据集目录 {} 失败: {}", task_dir.string(), ec.message());
    } else {
      // 启动时就把 episode_id 设为目录内已有的最大编号：可以删除上一次运行留下的 episode。
      episode_id = scanLastEpisodeId(task_dir);
      WBC_LOG_INFO(kLogTag, "数据集目录: {}，已有 episode 编号: {}", task_dir.string(),
                   episode_id);
    }
    // 上一次运行崩溃时留下的待清理目录：启动时一并交给后台线程。
    std::error_code trash_ec;
    for (fs::directory_iterator it(task_dir, trash_ec), end; !trash_ec && it != end;
         it.increment(trash_ec)) {
      const std::string name = it->path().filename().string();
      if (name.rfind(kTrashPrefix, 0) == 0) {
        trash_queue.push_back(it->path());
      }
    }
    trash_thread = std::thread(&Impl::trashLoop, this);
    writer_thread = std::thread(&Impl::writerLoop, this);
    sampler_thread = std::thread(&Impl::samplerLoop, this);
  }

  // 清理线程：逐个删除待清理目录；stop_trash 置位且队列排空后退出。
  void trashLoop() {
    std::unique_lock<std::mutex> lock(trash_mutex);
    while (true) {
      trash_cv.wait(lock, [this] { return stop_trash || !trash_queue.empty(); });
      if (trash_queue.empty()) {
        return;
      }
      const fs::path path = trash_queue.front();
      trash_queue.pop_front();
      lock.unlock();
      std::error_code ec;
      const std::uintmax_t removed = fs::remove_all(path, ec);
      if (ec) {
        WBC_LOG_WARN(kLogTag, "清理 {} 失败: {}", path.string(), ec.message());
      } else {
        WBC_LOG_DEBUG(kLogTag, "已清理 {}（{} 项）", path.string(), removed);
      }
      lock.lock();
    }
  }

  // 停止采样线程与写盘线程。返回 false 表示写盘线程卡死（等待收尾超时），线程已 detach，
  // 调用方必须放弃析构本对象（泄漏），否则写盘线程会访问已释放的内存。
  bool shutdown() {
    stop();
    {
      // 待清理目录先删完再退出（进程退出后就没有后台线程了）。
      std::lock_guard<std::mutex> lock(trash_mutex);
      stop_trash = true;
    }
    trash_cv.notify_all();
    if (trash_thread.joinable()) {
      trash_thread.join();
    }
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
      // 上一条 episode 可能还在收尾：等写盘线程补完文件尾并关闭文件后再让线程退出。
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
    return !writer_abandoned;
  }

  // info 段：键的顺序与参考实现一致。
  ordered_json makeInfo() const {
    ordered_json image;
    image["width"] = kInfoImageWidth;
    image["height"] = kInfoImageHeight;
    image["fps"] = config.frequency;
    ordered_json depth;
    depth["width"] = kInfoImageWidth;
    depth["height"] = kInfoImageHeight;
    depth["fps"] = config.frequency;
    ordered_json audio;
    audio["sample_rate"] = 16000;
    audio["channels"] = 1;
    audio["format"] = "PCM";
    audio["bits"] = 16;
    ordered_json joint_names;
    joint_names["left_arm"] = ordered_json::array();
    joint_names["left_ee"] = ordered_json::array();
    joint_names["right_arm"] = ordered_json::array();
    joint_names["right_ee"] = ordered_json::array();
    joint_names["body"] = ordered_json::array();
    ordered_json tactile_names;
    tactile_names["left_ee"] = ordered_json::array();
    tactile_names["right_ee"] = ordered_json::array();

    ordered_json info;
    info["version"] = "1.0.0";
    info["date"] = date;
    info["author"] = "unitree";
    info["image"] = std::move(image);
    info["depth"] = std::move(depth);
    info["audio"] = std::move(audio);
    info["joint_names"] = std::move(joint_names);
    info["tactile_names"] = std::move(tactile_names);
    info["sim_state"] = "";
    return info;
  }

  // text 段：键的顺序与参考实现一致。
  ordered_json makeText() const {
    ordered_json text;
    text["goal"] = config.task_goal;
    text["desc"] = "task description";
    text["steps"] = "step1: do this; step2: do that; ...";
    return text;
  }

  // 创建 episode 目录（colors/ depths/ audios/）并写 data.json 头。不持有状态锁。
  // 失败时返回 false，error 记录原因。
  bool createEpisode(const fs::path& episode_dir, std::ofstream& file, std::string& error) {
    std::error_code ec;
    fs::create_directories(episode_dir / kColorsDir, ec);
    fs::create_directories(episode_dir / kDepthsDir, ec);
    fs::create_directories(episode_dir / kAudiosDir, ec);
    if (ec) {
      error = "创建目录失败: " + ec.message();
      return false;
    }
    file.open(episode_dir / kDataJson, std::ios::binary | std::ios::trunc);
    if (!file) {
      error = "无法创建 data.json";
      return false;
    }
    file << "{\n";
    file << "\"info\": " << makeInfo().dump(4) << ",\n";
    file << "\"text\": " << makeText().dump(4) << ",\n";
    file << "\"data\": [\n";
    file.flush();
    if (!file) {
      error = "写入 data.json 文件头失败";
      return false;
    }
    return true;
  }

  bool start() {
    // 磁盘操作期间不持有状态锁；control_mutex 保证同一时刻只有一个 start() / deleteLastEpisode()。
    std::lock_guard<std::mutex> control(control_mutex);
    bool already_recording = false;
    bool still_finalizing = false;
    bool id_overflow = false;
    {
      std::lock_guard<std::mutex> lock(mutex);
      already_recording = recording || starting;
      still_finalizing = finalizing;
      id_overflow = episode_id == std::numeric_limits<int>::max();
      if (!already_recording && !still_finalizing && !id_overflow) {
        starting = true;
        stop_during_start = false;
      }
    }
    if (already_recording) {
      WBC_LOG_WARN(kLogTag, "已在录制中，忽略重复的 start()");
      return true;
    }
    // 上一条 episode 可能还在收尾：绝不阻塞主循环线程，立即返回 false，由调用方稍后重试。
    if (still_finalizing) {
      WBC_LOG_INFO(kLogTag, "上一条 episode 仍在保存，暂时不能开始新的录制");
      return false;
    }
    if (id_overflow) {
      WBC_LOG_ERROR(kLogTag, "episode 编号已达上限，无法开始新的录制");
      return false;
    }

    // episode_id 只在持有 control_mutex 时修改，这里可以不加状态锁读取。
    const int next_id = episode_id + 1;
    const fs::path episode_dir = task_dir / episodeDirName(next_id);
    std::ofstream file;
    std::string error;
    bool ok = false;
    try {
      ok = createEpisode(episode_dir, file, error);
    } catch (const std::exception& e) {
      error = e.what();
    }
    if (!ok) {
      WBC_LOG_ERROR(kLogTag, "开始录制失败（{}）: {}", episode_dir.string(), error);
      std::lock_guard<std::mutex> lock(mutex);
      starting = false;
      return false;
    }

    {
      std::lock_guard<std::mutex> lock(mutex);
      starting = false;
      episode_id = next_id;
      episode_path = episode_dir.string();
      color_dir = episode_dir / kColorsDir;
      json_file = std::move(file);
      first_item = true;
      written_frames = 0;
      dropped_frames = 0;
      saved = false;
      paused = false;
      resume_pending = false;
      // 采样网格从当前时刻开始；start() 之前的提交不算新提交，不产生帧。
      sampled_seq = submit_seq;
      next_sample_at = std::chrono::steady_clock::now();
      recording = true;
      if (stop_during_start) {
        // 写文件头期间收到了 stop()：这条 episode 立即进入收尾。
        recording = false;
        finalizing = true;
        queue_cv.notify_one();
      }
      sampler_cv.notify_all();
    }
    WBC_LOG_INFO(kLogTag, "开始录制: {}", episode_dir.string());
    return true;
  }

  // 采样周期（纳秒）：固定网格，1e9 / frequency。
  std::chrono::nanoseconds samplePeriod() const {
    return std::chrono::nanoseconds(1000000000LL / config.frequency);
  }

  // 立即返回，不等待写盘：停止接收新帧后交给写盘线程收尾
  // （队列排空 → 补文件尾 → 关闭文件 → 置 saved → 调用保存回调）。
  void stop() {
    bool stopped = false;
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (starting) {
        stop_during_start = true;  // start() 写完文件头后立即收尾
        return;
      }
      if (!recording) {
        return;
      }
      recording = false;
      paused = false;
      resume_pending = false;
      finalizing = true;
      stopped = true;
      queue_cv.notify_one();    // 队列为空时写盘线程正阻塞在等待上
      sampler_cv.notify_all();  // 采样线程停止采样
    }
    if (stopped) {
      WBC_LOG_INFO(kLogTag, "停止录制，等待写盘线程收尾");
    }
  }

  void setSaveCallback(std::function<void(bool)> callback) {
    std::lock_guard<std::mutex> lock(mutex);
    save_callback = std::move(callback);
  }

  // 写盘线程：队列已排空且已停止录制，补上文件尾并关闭文件。调用前不持有锁。
  void finalizeEpisode() {
    std::string path;
    size_t frames = 0;
    size_t dropped = 0;
    {
      std::lock_guard<std::mutex> lock(mutex);
      path = episode_path;
      frames = written_frames;
      dropped = dropped_frames;
    }
    bool ok = true;
    try {
      json_file << "\n]\n}";
      json_file.flush();
      if (!json_file) {
        throw std::runtime_error("写入 data.json 文件尾失败");
      }
      json_file.close();
      if (json_file.fail()) {
        throw std::runtime_error("关闭 data.json 失败");
      }
    } catch (const std::exception& e) {
      WBC_LOG_ERROR(kLogTag, "保存 {} 失败: {}", path, e.what());
      json_file.close();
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
      WBC_LOG_INFO(kLogTag, "已保存 | 帧数: {} | 队列丢弃: {} | {}", frames, dropped, path);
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
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (!recording || paused) {
        return;
      }
      paused = true;
      resume_pending = false;
      sampler_cv.notify_all();  // 采样线程停止采样
    }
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
    std::lock_guard<std::mutex> control(control_mutex);
    fs::path path;
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (recording || starting) {
        return false;
      }
      // 上一条 episode 可能还在收尾：绝不阻塞主循环线程，立即返回 false。
      if (finalizing) {
        WBC_LOG_INFO(kLogTag, "上一条 episode 仍在保存，暂时不能删除");
        return false;
      }
      path = task_dir / episodeDirName(episode_id);
    }
    // 删除目录可能涉及上万个文件，绝不能在主循环线程上做：这里只做一次改名
    //（同一文件系统内是原子操作、耗时可忽略），真正的删除交给清理线程。
    // 改名后的目录名不含 "episode_"，因此不会被计数，也不会与随后新建的同编号 episode 冲突。
    std::error_code ec;
    if (!fs::exists(path, ec)) {
      if (ec) {
        WBC_LOG_WARN(kLogTag, "检查 {} 失败: {}", path.string(), ec.message());
      }
      return false;  // 没有可删除的 episode
    }
    const auto stamp =
        std::chrono::steady_clock::now().time_since_epoch().count();
    const fs::path trash = task_dir / (std::string(kTrashPrefix) + std::to_string(stamp));
    fs::rename(path, trash, ec);
    if (ec) {
      WBC_LOG_WARN(kLogTag, "删除 {} 失败: {}", path.string(), ec.message());
      return false;
    }
    {
      std::lock_guard<std::mutex> lock(mutex);
      --episode_id;
      saved = false;
      episode_path.clear();
    }
    {
      std::lock_guard<std::mutex> lock(trash_mutex);
      trash_queue.push_back(trash);
    }
    trash_cv.notify_one();
    WBC_LOG_INFO(kLogTag, "已删除上一条 episode: {}（目录在后台清理）", path.string());
    return true;
  }

  // 不做节流：只保存最近一次提交，由采样线程在下一个采样时刻采用。
  // 录制中且未暂停的提交才算数；恢复请求在这里生效（网格从此刻重新开始）。
  void submitFrame(const UnitreeFrame& frame) {
    bool resumed = false;
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (!recording) {
        return;
      }
      if (resume_pending) {
        paused = false;
        resume_pending = false;
        next_sample_at = std::chrono::steady_clock::now();
        sampler_cv.notify_all();
        resumed = true;
      }
      if (paused) {
        return;
      }
      latest = frame;
      ++submit_seq;
    }
    if (resumed) {
      WBC_LOG_INFO(kLogTag, "录制已恢复");
    }
  }

  // 采样线程：录制中且未暂停时按固定网格等间隔采样。
  //   - 每个采样时刻：最近一次提交的序号大于上次已采样的序号时取它，推入写盘队列；
  //   - 没有新的提交（主循环停顿等）时不产生帧；
  //   - 落后超过一个周期时沿原网格跳过整数个周期（下一个采样点落在"当前时刻之后一个周期内"），
  //     不突发补采；
  //   - 日志一律在锁外打印（spdlog 同步写 + 刷盘，占着 mutex 会阻塞 50 Hz 主循环）。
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
          logGridSkip(lock, late, skip);
          continue;
        }
        next_sample_at += period;
        if (submit_seq <= sampled_seq) {
          continue;  // 没有新的提交
        }
        sampled_seq = submit_seq;
        UnitreeFrame frame = latest;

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

  // 采样线程落后超过一个周期、网格跳过 skip 个周期的限频 WARN 日志。调用时持有 lock；
  // 放锁之后打印，返回前重新加锁。
  void logGridSkip(std::unique_lock<std::mutex>& lock, std::chrono::nanoseconds late,
                   int64_t skip) {
    if (!grid_skip_warn.allow()) {
      return;
    }
    const int64_t suppressed = grid_skip_warn.takeSuppressed();
    const int64_t late_us = std::chrono::duration_cast<std::chrono::microseconds>(late).count();
    lock.unlock();
    WBC_LOG_WARN(kLogTag, "采样线程落后 {} us（超过一个周期），网格沿原网格跳过 {} 个周期"
                          "（期间另有 {} 次未记录）",
                 late_us, skip, suppressed);
    lock.lock();
  }

  void writerLoop() {
    while (true) {
      UnitreeFrame pending;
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
        WBC_LOG_ERROR(kLogTag, "写入帧失败（idx={}）: {}", written_frames, e.what());
      }
    }
  }

  // 彩色图文件名：帧序号零填充 6 位 + "_" + 键名 + ".jpg"。
  static std::string imageFileName(size_t idx, const std::string& key) {
    std::ostringstream name;
    name << std::setfill('0') << std::setw(6) << idx << '_' << key << ".jpg";
    return name.str();
  }

  static void writeFile(const fs::path& path, const std::vector<uint8_t>& data) {
    std::ofstream file(path, std::ios::binary | std::ios::trunc);
    if (!file) {
      throw std::runtime_error("无法创建文件: " + path.string());
    }
    file.write(reinterpret_cast<const char*>(data.data()),
               static_cast<std::streamsize>(data.size()));
    file.close();
    if (file.fail()) {
      throw std::runtime_error("写入文件失败: " + path.string());
    }
  }

  // 写一帧：各路彩色图编码为 JPEG 写入 colors/，再把这一帧的 JSON 文本追加到 data.json。
  // 任何失败都抛异常，由 writerLoop 记录后跳过这一帧（与参考实现一致）。
  void writeFrame(UnitreeFrame& frame, size_t idx) {
    ordered_json colors = ordered_json::object();
    std::vector<uint8_t> jpeg;
    for (size_t i = 0; i < frame.colors.size(); ++i) {
      const wbc::RgbImagePtr& image = frame.colors[i];
      if (!image) {
        continue;  // 该路本帧缺失：不写占位图，colors 里也不出现这个键
      }
      const std::string key = "color_" + std::to_string(i);
      const std::string name = imageFileName(idx, key);
      const int64_t expected_bytes = static_cast<int64_t>(image->width) * image->height * 3;
      if (image->width <= 0 || image->height <= 0 ||
          static_cast<int64_t>(image->rgb.size()) != expected_bytes) {
        throw std::runtime_error("图像尺寸非法: " + name);
      }
      if (!encodeJpeg(image->rgb.data(), image->width, image->height, kJpegQuality, jpeg)) {
        throw std::runtime_error("JPEG 编码失败: " + name);
      }
      writeFile(color_dir / name, jpeg);
      colors[key] = std::string(kColorsDir) + "/" + name;
    }

    // 键的顺序与参考实现一致。
    ordered_json item;
    item["idx"] = idx;
    item["colors"] = std::move(colors);
    item["depths"] = ordered_json::object();
    item["states"] = std::move(frame.states);
    item["actions"] = std::move(frame.actions);
    item["tactiles"] = nullptr;
    item["audios"] = nullptr;
    item["sim_state"] = nullptr;

    const std::string text = item.dump(4);
    if (!first_item) {
      json_file << ",\n";
    }
    json_file << text;
    json_file.flush();  // 每帧落盘：与参考实现逐帧追加（每次打开、关闭文件）的效果一致
    if (!json_file) {
      throw std::runtime_error("写入 data.json 失败");
    }
    first_item = false;
  }
};

UnitreeRecorder::UnitreeRecorder(const UnitreeRecorderConfig& config)
    : impl_(std::make_unique<Impl>(config)) {}

UnitreeRecorder::~UnitreeRecorder() {
  if (!impl_->shutdown()) {
    // 写盘线程卡死并已 detach：泄漏 Impl，避免线程访问已释放的内存（进程即将退出）。
    impl_.release();
  }
}

bool UnitreeRecorder::start() { return impl_->start(); }

void UnitreeRecorder::stop() { impl_->stop(); }

void UnitreeRecorder::setSaveCallback(std::function<void(bool saved)> callback) {
  impl_->setSaveCallback(std::move(callback));
}

void UnitreeRecorder::pause() { impl_->pause(); }

void UnitreeRecorder::requestResume() { impl_->requestResume(); }

bool UnitreeRecorder::deleteLastEpisode() { return impl_->deleteLastEpisode(); }

bool UnitreeRecorder::isRecording() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->recording;
}

bool UnitreeRecorder::isPaused() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->paused;
}

bool UnitreeRecorder::isFinalizing() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->finalizing;
}

bool UnitreeRecorder::episodeSaved() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->saved;
}

std::string UnitreeRecorder::currentEpisodePath() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->episode_path;
}

std::string UnitreeRecorder::datasetDirectory() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->task_dir.string();
}

void UnitreeRecorder::submitFrame(const UnitreeFrame& frame) { impl_->submitFrame(frame); }

}  // namespace wbc::record
