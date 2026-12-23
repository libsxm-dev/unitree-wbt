// 向 VR 头显推送头部双目视频流：按 image_server 的头部双目 UDP 协议单播给头显（见 vr_stream.h）。

#include "video/vr_stream.h"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "common/logging.h"

namespace wbc::video {
namespace {

constexpr const char* kLogTag = "video";
using Clock = std::chrono::steady_clock;

// 没有新帧时，两次向帧来源取图之间的间隔。
constexpr auto kIdlePollInterval = std::chrono::milliseconds(2);
// 打开目标 socket 失败后的重试间隔。
constexpr auto kOpenRetryInterval = std::chrono::seconds(1);
// 发送超时：发送缓冲满时不等下一帧，直接放弃这一帧剩下的包（头显会把残帧丢掉）。
constexpr auto kSendTimeout = std::chrono::milliseconds(500);
// 同类日志的最小间隔。
constexpr auto kLogInterval = std::chrono::seconds(5);
// 头显没有在监听目标端口时的提示间隔（头显只在相机画面状态下收流，平时不监听是常态）。
constexpr auto kRefusedLogInterval = std::chrono::seconds(30);
// 发送缓冲区（内核会翻倍，并受 wmem_max 限制）。
constexpr int kSendBufferBytes = 1 << 20;

void writeLittleEndian32(uint8_t* out, uint32_t value) {
  for (int i = 0; i < 4; ++i) {
    out[i] = static_cast<uint8_t>((value >> (8 * i)) & 0xFFu);
  }
}

void writeLittleEndian64(uint8_t* out, uint64_t value) {
  for (int i = 0; i < 8; ++i) {
    out[i] = static_cast<uint8_t>((value >> (8 * i)) & 0xFFu);
  }
}

// 限频日志：同类消息最多每 kLogInterval 记一次，附带被压掉的条数。
class RateLimitedLog {
 public:
  explicit RateLimitedLog(std::chrono::seconds interval = kLogInterval) : interval_(interval) {}

  bool allow(Clock::time_point now, uint64_t& suppressed) {
    suppressed = pending_;
    pending_ = 0;
    if (last_ != Clock::time_point{} && now - last_ < interval_) {
      return false;
    }
    last_ = now;
    return true;
  }

  void count() { ++pending_; }

 private:
  const std::chrono::seconds interval_;
  Clock::time_point last_{};
  uint64_t pending_ = 0;
};

// 把一帧 JPEG 切成若干个 UDP 包发给已连接的目标；全部发送成功返回 true。
// 任一包发送失败时放弃这一帧剩下的包（头显只认收齐的帧，残帧会被丢弃，下一帧会顶掉它）。
bool sendFrame(int fd, std::vector<uint8_t>& packet, uint64_t frame_id,
               const std::vector<uint8_t>& jpeg) {
  const size_t total = (jpeg.size() + VrStreamPusher::kMaxPayload - 1) / VrStreamPusher::kMaxPayload;
  for (size_t index = 0; index < total; ++index) {
    const size_t offset = index * VrStreamPusher::kMaxPayload;
    const size_t length = std::min(VrStreamPusher::kMaxPayload, jpeg.size() - offset);
    uint8_t* header = packet.data();
    writeLittleEndian64(header, frame_id);
    writeLittleEndian32(header + 8, static_cast<uint32_t>(total));
    writeLittleEndian32(header + 12, static_cast<uint32_t>(index));
    writeLittleEndian32(header + 16, static_cast<uint32_t>(length));
    header[20] = VrStreamPusher::kHeadStereoImageId;
    header[21] = 0;  // encoding：头部双目流是未压缩的 JPEG 载荷
    header[22] = 0;
    header[23] = 0;
    std::memcpy(header + VrStreamPusher::kHeaderSize, jpeg.data() + offset, length);
    const size_t size = VrStreamPusher::kHeaderSize + length;
    const ssize_t sent = ::send(fd, packet.data(), size, MSG_NOSIGNAL);
    if (sent < 0 || static_cast<size_t>(sent) != size) {
      return false;
    }
  }
  return true;
}

// 打开一个连到目标头显的 UDP socket；失败返回 -1。
int openTargetSocket(const std::string& ip, int port) {
  const int fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
  if (fd < 0) {
    return -1;
  }
  int buffer_bytes = kSendBufferBytes;
  ::setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &buffer_bytes, sizeof(buffer_bytes));
  const auto timeout = kSendTimeout;
  ::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));

  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(static_cast<uint16_t>(port));
  if (::inet_pton(AF_INET, ip.c_str(), &address.sin_addr) != 1) {
    ::close(fd);
    errno = EINVAL;
    return -1;
  }
  // connect 之后由内核按路由选择出口网卡与源地址，发送错误（目标不可达等）也能立刻返回。
  if (::connect(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0) {
    const int error = errno;
    ::close(fd);
    errno = error;
    return -1;
  }
  return fd;
}

}  // namespace

struct VrStreamPusher::Impl {
  Impl(FrameProvider frame_provider, int target_port)
      : provider(std::move(frame_provider)), port(target_port) {}

  bool start() {
    std::lock_guard<std::mutex> lock(lifecycle_mutex);
    if (running.load()) {
      WBC_LOG_WARN(kLogTag, "VR 推流已在运行，忽略重复的 start()");
      return true;
    }
    if (port <= 0 || port > 65535) {
      WBC_LOG_ERROR(kLogTag, "VR 推流端口 {} 非法", port);
      return false;
    }
    if (!provider) {
      WBC_LOG_ERROR(kLogTag, "VR 推流没有帧来源");
      return false;
    }
    {
      std::lock_guard<std::mutex> state_lock(mutex);
      running.store(true);
    }
    try {
      thread = std::thread(&Impl::loop, this);
    } catch (const std::exception& e) {
      {
        std::lock_guard<std::mutex> state_lock(mutex);
        running.store(false);
      }
      WBC_LOG_ERROR(kLogTag, "启动 VR 推流线程失败: {}", e.what());
      return false;
    }
    WBC_LOG_INFO(kLogTag, "VR 推流已启动：头显连上遥操链路后按 image_server 的 UDP 协议单播到端口 {}", port);
    return true;
  }

  void stop() {
    std::lock_guard<std::mutex> lock(lifecycle_mutex);
    if (!running.load()) {
      return;
    }
    {
      std::lock_guard<std::mutex> state_lock(mutex);
      running.store(false);
    }
    cv.notify_all();
    if (thread.joinable()) {
      if (thread.get_id() == std::this_thread::get_id()) {
        thread.detach();  // 在推流线程里调用：不能等自己
      } else {
        thread.join();
      }
    }
    WBC_LOG_INFO(kLogTag, "VR 推流已停止");
  }

  void setTarget(const std::string& ip) {
    {
      std::lock_guard<std::mutex> state_lock(mutex);
      if (ip == target) {
        return;
      }
      target = ip;
    }
    cv.notify_all();
  }

  bool hasTarget() const {
    std::lock_guard<std::mutex> state_lock(mutex);
    return !target.empty();
  }

  // 等到有目标或被要求停止。返回 false 表示要退出。
  bool waitForTarget(std::string& out) {
    std::unique_lock<std::mutex> state_lock(mutex);
    cv.wait(state_lock, [this] { return !running.load() || !target.empty(); });
    if (!running.load()) {
      return false;
    }
    out = target;
    return true;
  }

  // 等一段时间；返回 false 表示要退出。target_for 给出时，目标变化会提前结束等待。
  bool waitFor(std::chrono::milliseconds duration, const std::string& target_for) {
    std::unique_lock<std::mutex> state_lock(mutex);
    cv.wait_for(state_lock, duration, [&] { return !running.load() || target != target_for; });
    return running.load();
  }

  void loop() {
    std::vector<uint8_t> jpeg;
    std::vector<uint8_t> packet(kHeaderSize + kMaxPayload);
    RateLimitedLog send_log;
    RateLimitedLog refused_log{kRefusedLogInterval};
    RateLimitedLog open_log;
    RateLimitedLog image_log;
    uint64_t frame_id = 0;
    int fd = -1;
    std::string fd_target;

    while (true) {
      std::string target;
      if (!waitForTarget(target)) {
        break;
      }
      if (fd >= 0 && fd_target != target) {
        ::close(fd);
        fd = -1;
      }
      if (fd < 0) {
        fd = openTargetSocket(target, port);
        if (fd < 0) {
          uint64_t suppressed = 0;
          if (open_log.allow(Clock::now(), suppressed)) {
            WBC_LOG_WARN(kLogTag, "VR 推流：无法连接头显 {}:{}: {}", target, port, std::strerror(errno));
          } else {
            open_log.count();
          }
          if (!waitFor(kOpenRetryInterval, target)) {
            break;
          }
          continue;
        }
        fd_target = target;
        WBC_LOG_INFO(kLogTag, "VR 推流开始：向头显 {}:{} 单播头部双目视频流", target, port);
      }

      bool have_frame = false;
      try {
        have_frame = provider(jpeg);
      } catch (const std::exception& e) {
        uint64_t suppressed = 0;
        if (image_log.allow(Clock::now(), suppressed)) {
          WBC_LOG_ERROR(kLogTag, "VR 推流：帧来源抛出异常: {}", e.what());
        } else {
          image_log.count();
        }
      } catch (...) {
        uint64_t suppressed = 0;
        if (image_log.allow(Clock::now(), suppressed)) {
          WBC_LOG_ERROR(kLogTag, "VR 推流：帧来源未知异常");
        } else {
          image_log.count();
        }
      }

      if (!have_frame) {
        // 没有新帧：稍等再取；停止或目标变化会提前唤醒。
        if (!waitFor(kIdlePollInterval, fd_target)) {
          break;
        }
        continue;
      }
      // 头显按"包数 × 1400"做内存保护：超过 8 MB 的帧它会整帧丢弃，这里也就不发。
      const size_t packet_count = (jpeg.size() + kMaxPayload - 1) / kMaxPayload;
      if (jpeg.empty() || packet_count * kMaxPayload > kMaxFrameBytes) {
        uint64_t suppressed = 0;
        if (image_log.allow(Clock::now(), suppressed)) {
          WBC_LOG_WARN(kLogTag, "VR 推流：帧来源给出的 JPEG 大小非法（{} 字节），已跳过", jpeg.size());
        } else {
          image_log.count();
        }
        continue;
      }

      ++frame_id;
      if (!sendFrame(fd, packet, frame_id, jpeg)) {
        const int error = errno;
        if (error == ECONNREFUSED) {
          // 头显没有在监听这个端口（头显只在相机画面状态下收流）：这是常态，30 秒最多记一条。
          // 目标端口没人监听时，连接态 UDP 的发送是"失败一次、成功一次"交替出现的，不能按状态翻转记日志。
          uint64_t suppressed = 0;
          if (refused_log.allow(Clock::now(), suppressed)) {
            WBC_LOG_INFO(kLogTag, "VR 推流：头显 {}:{} 暂时没有在监听（头显未进入相机画面），等待接收", target, port);
          } else {
            refused_log.count();
          }
        } else {
          uint64_t suppressed = 0;
          if (send_log.allow(Clock::now(), suppressed)) {
            WBC_LOG_WARN(kLogTag, "VR 推流：向 {} 发送第 {} 帧失败: {}", target, frame_id, std::strerror(error));
          } else {
            send_log.count();
          }
        }
      }
    }

    if (fd >= 0) {
      ::close(fd);
    }
  }

  FrameProvider provider;
  const int port;

  // 串行化 start() / stop()。
  std::mutex lifecycle_mutex;
  std::thread thread;

  // 保护 running / target：推流线程等待条件变量，其它线程写入。
  mutable std::mutex mutex;
  std::condition_variable cv;
  std::atomic<bool> running{false};
  std::string target;
};

VrStreamPusher::VrStreamPusher(FrameProvider provider, int port)
    : impl_(std::make_unique<Impl>(std::move(provider), port)) {}

VrStreamPusher::~VrStreamPusher() { impl_->stop(); }

bool VrStreamPusher::start() { return impl_->start(); }

void VrStreamPusher::stop() { impl_->stop(); }

void VrStreamPusher::setTarget(const std::string& ip) { impl_->setTarget(ip); }

bool VrStreamPusher::running() const { return impl_->running.load(); }

bool VrStreamPusher::hasTarget() const { return impl_->hasTarget(); }

}  // namespace wbc::video
