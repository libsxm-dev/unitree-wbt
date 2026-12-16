// 职责：语音提示（TTS）的异步封装。
//
// AudioClient::TtsMaker 是同步阻塞调用（无机器人时最长约 4 秒），因此由独立线程
// 独占客户端并按顺序播报；调用方 speak() 后立即返回。队列有上限，积压时丢弃最旧的
// 内容，保证播报的内容始终是比较新的。

#include "robot/tts_worker.h"

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <exception>
#include <mutex>
#include <thread>
#include <utility>

#include <unitree/robot/g1/audio/g1_audio_client.hpp>

#include "common/logging.h"
#include "robot/dds.h"

namespace wbc::robot {
namespace {

constexpr const char* kLogTag = "robot";
// 单次调用的超时（秒）。取 3 秒：没有机器人时，退出最多等一次调用返回。
constexpr float kClientTimeoutSeconds = 3.0f;
constexpr uint8_t kVolume = 100;
constexpr size_t kMaxQueueSize = 8;  // 待播报队列上限，满则丢弃最旧的一条

using AudioClient = unitree::robot::g1::AudioClient;

struct SpeechRequest {
  std::string text;
  int speaker_id = 1;
};

}  // namespace

struct TtsWorker::Impl {
  // 以下状态由调用方线程写入、工作线程读取。
  std::mutex mutex;
  std::condition_variable cv;
  // Stopping 期间线程仍在退出：此时既不接受新的 start()，也不再入队。
  enum class State { Stopped, Running, Stopping };
  State state = State::Stopped;
  bool stop_requested = false;
  std::deque<SpeechRequest> queue;
  bool overflow_warned = false;

  std::thread thread;
  std::unique_ptr<AudioClient> client;  // 只由工作线程使用

  void run() {
    try {
      // 线程刚启动就已收到 stop() 时，连音量设置也一并跳过，尽快退出。
      if (!stopRequested()) {
        initClient();
      }
      loop();
    } catch (const std::exception& e) {
      WBC_LOG_ERROR(kLogTag, "语音工作线程异常退出: {}", e.what());
    } catch (...) {
      WBC_LOG_ERROR(kLogTag, "语音工作线程异常退出（未知异常）");
    }
  }

 private:
  bool stopRequested() {
    std::lock_guard<std::mutex> lock(mutex);
    return stop_requested;
  }

  // 启动时把音量设为 100。失败只影响音量，不影响播报。
  void initClient() {
    int ret = 0;
    try {
      ret = client->SetVolume(kVolume);
    } catch (const std::exception& e) {
      WBC_LOG_WARN(kLogTag, "设置音量时异常: {}", e.what());
      return;
    }
    if (ret != 0) {
      WBC_LOG_WARN(kLogTag, "设置音量失败，返回码 {}", ret);
    } else {
      WBC_LOG_INFO(kLogTag, "语音播报已就绪，音量 {}", kVolume);
    }
  }

  void loop() {
    while (true) {
      SpeechRequest request;
      {
        // 队列为空时在这里阻塞等待，不忙等；speak() 与 stop() 都会唤醒它。
        std::unique_lock<std::mutex> lock(mutex);
        cv.wait(lock, [this] { return stop_requested || !queue.empty(); });
        if (stop_requested) {
          return;  // stop() 已清空队列：未播报的内容直接丢弃
        }
        request = std::move(queue.front());
        queue.pop_front();
      }

      int ret = 0;
      try {
        ret = client->TtsMaker(request.text, request.speaker_id);
      } catch (const std::exception& e) {
        WBC_LOG_DEBUG(kLogTag, "播报 \"{}\" 时异常: {}", request.text, e.what());
        continue;
      }
      if (ret != 0) {
        WBC_LOG_DEBUG(kLogTag, "播报 \"{}\" 失败，返回码 {}", request.text, ret);
      } else {
        WBC_LOG_INFO(kLogTag, "已播报: {}", request.text);
      }
    }
  }
};

TtsWorker::TtsWorker() : impl_(std::make_unique<Impl>()) {}

TtsWorker::~TtsWorker() { stop(); }

bool TtsWorker::start() {
  Impl& s = *impl_;
  std::lock_guard<std::mutex> lock(s.mutex);
  if (s.state == Impl::State::Running) {
    WBC_LOG_WARN(kLogTag, "语音工作线程已在运行，忽略重复的 start()");
    return true;
  }
  if (s.state == Impl::State::Stopping) {
    WBC_LOG_WARN(kLogTag, "语音工作线程正在停止，start() 失败");
    return false;
  }
  if (!isDdsInitialized()) {
    WBC_LOG_ERROR(kLogTag, "DDS 未初始化，语音工作线程未启动（请先调用 initializeDds）");
    return false;
  }

  try {
    s.client = std::make_unique<AudioClient>();
    s.client->Init();
    s.client->SetTimeout(kClientTimeoutSeconds);
  } catch (const std::exception& e) {
    WBC_LOG_ERROR(kLogTag, "创建语音客户端失败: {}", e.what());
    s.client.reset();
    return false;
  }

  s.queue.clear();
  s.stop_requested = false;
  s.state = Impl::State::Running;
  try {
    s.thread = std::thread([&s] { s.run(); });
  } catch (const std::exception& e) {
    WBC_LOG_ERROR(kLogTag, "启动语音工作线程失败: {}", e.what());
    s.state = Impl::State::Stopped;
    return false;
  }
  WBC_LOG_INFO(kLogTag, "语音工作线程已启动");
  return true;
}

void TtsWorker::stop() {
  Impl& s = *impl_;
  std::thread thread;
  {
    std::lock_guard<std::mutex> lock(s.mutex);
    if (s.state != Impl::State::Running) {
      return;
    }
    s.state = Impl::State::Stopping;
    s.stop_requested = true;
    s.queue.clear();  // 丢弃尚未播报的内容
    thread = std::move(s.thread);
  }
  s.cv.notify_all();
  // 线程可能正阻塞在一次播报里（无机器人时最长约 4 秒），只能等它返回。
  if (thread.joinable()) {
    thread.join();
  }
  {
    std::lock_guard<std::mutex> lock(s.mutex);
    s.state = Impl::State::Stopped;
  }
  WBC_LOG_INFO(kLogTag, "语音工作线程已停止");
}

void TtsWorker::speak(const std::string& text, int speaker_id) {
  Impl& s = *impl_;
  {
    std::lock_guard<std::mutex> lock(s.mutex);
    if (s.state != Impl::State::Running) {
      WBC_LOG_DEBUG(kLogTag, "语音工作线程未运行，忽略播报请求: {}", text);
      return;
    }
    if (text.empty()) {
      WBC_LOG_DEBUG(kLogTag, "忽略空的播报请求");
      return;
    }
    if (s.queue.size() >= kMaxQueueSize) {
      s.queue.pop_front();
      if (!s.overflow_warned) {
        s.overflow_warned = true;
        WBC_LOG_WARN(kLogTag, "待播报队列已满（{} 条），丢弃最旧的内容", kMaxQueueSize);
      } else {
        WBC_LOG_DEBUG(kLogTag, "待播报队列已满（{} 条），再次丢弃最旧的内容", kMaxQueueSize);
      }
    }
    s.queue.push_back(SpeechRequest{text, speaker_id});
  }
  s.cv.notify_all();
}

}  // namespace wbc::robot
