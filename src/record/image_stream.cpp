// 职责：图像服务 UDP 拉流接收端。
//
// 接收线程只做"收包 + 重组"：poll + recvmmsg 批量收包，按包头逐包校验，
// 每一路维护一个重组槽；收齐的完整帧通过"交换缓冲区"交给该路的最新帧槽。
// 采集线程通过 latestShared() 取只读快照（只复制指针），latest() 则会深拷贝整帧。
// 接收线程里不做解码、base64 或写盘。

#include "record/image_stream.h"

#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "common/logging.h"

namespace wbc::record {
namespace {

// 本模块日志的模块标签（WBC_LOG_* 的第一个参数）。
constexpr const char* kLogTag = "record";

// 协议常量（image_server/include/udp_sender.h）。
constexpr size_t kHeaderSize = 24;
constexpr uint32_t kMaxPayload = 1400;
constexpr uint32_t kMaxPackets = 20000;  // 约 28 MB，足够容纳一帧

// 每一路单帧的包数上限（按 image_id 收紧）：正常流量远低于这些值
// （头部 JPEG 约 110 包，腕部 JPEG 约 60~100 包，640x480 Z16 深度固定 439 包）。
// 超过上限的包按坏包处理，避免一个声明 total=20000 的异常包就触发 28 MB 的分配与清零。
constexpr uint32_t kMaxPacketsHead = 2048;   // 头部双目 JPEG（1280x480）
constexpr uint32_t kMaxPacketsWrist = 1024;  // 腕部 RGB JPEG（640x480）
constexpr uint32_t kMaxPacketsDepth = 640;   // 腕部深度 Z16（640x480 = 439 包）

// image_id 对应的单帧包数上限；非法 id 返回 0。
uint32_t maxPacketsFor(ImageId id) {
  switch (id) {
    case ImageId::HeadStereo: return kMaxPacketsHead;
    case ImageId::LeftRgb:
    case ImageId::RightRgb: return kMaxPacketsWrist;
    case ImageId::LeftDepth:
    case ImageId::RightDepth: return kMaxPacketsDepth;
    case ImageId::HeadRgb:
    case ImageId::HeadDepth: return kMaxPacketsHead;
  }
  return 0;
}

// 收包参数（与 image_client.cpp 一致）。
constexpr int kRecvBatch = 64;
constexpr size_t kPacketBufSize = 2048;
constexpr int kPollTimeoutMs = 50;
constexpr int kReceiveBufferBytes = 8 * 1024 * 1024;

// 迟到的旧帧分包：帧号回退不超过 1000、且距当前帧最后一个包不足 200 ms 时丢弃；
// 超过这个时间则视为发送端重启（帧号从 0 重新开始），接受新帧号。
constexpr uint64_t kLateFrameGap = 1000;
constexpr int64_t kLatePacketWindowNs = 200'000'000;

// 诊断日志周期。
constexpr int64_t kDebugLogIntervalNs = 5'000'000'000;

int64_t steadyNowNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

uint32_t readLe32(const uint8_t* p) {
  return static_cast<uint32_t>(p[0]) | static_cast<uint32_t>(p[1]) << 8 |
         static_cast<uint32_t>(p[2]) << 16 | static_cast<uint32_t>(p[3]) << 24;
}

uint64_t readLe64(const uint8_t* p) {
  return static_cast<uint64_t>(readLe32(p)) | static_cast<uint64_t>(readLe32(p + 4)) << 32;
}

// image_id（1~7）转成数组下标（0~6）；非法返回 -1。
int streamIndex(ImageId id) {
  const int value = static_cast<int>(id);
  return value >= 1 && value <= kImageStreamCount ? value - 1 : -1;
}

// 正在重组的一帧（只在接收线程里访问）。
struct Assembly {
  bool active = false;
  uint64_t frame_id = 0;
  uint32_t total_packets = 0;
  uint32_t received = 0;
  uint32_t last_packet_len = 0;
  int64_t last_packet_ns = 0;
  std::vector<uint8_t> data;  // 按 total * kMaxPayload 分配，收齐后裁到实际长度
  std::vector<uint8_t> got;   // 已收到的分包位图

  void begin(uint64_t id, uint32_t total) {
    active = true;
    frame_id = id;
    total_packets = total;
    received = 0;
    last_packet_len = 0;
    data.resize(static_cast<size_t>(total) * kMaxPayload);
    got.assign(total, 0);
  }
};

// 一路图像流的全部状态。
struct Stream {
  // 重组（接收线程独占）。
  Assembly assembly;
  bool have_last_id = false;
  uint64_t last_complete_id = 0;
  int64_t last_complete_ns = 0;

  // 最新帧槽：接收线程写、采集线程读。保存的是只读快照的指针，
  // 采集线程取快照时只复制指针（latestShared()），不在锁内做整帧拷贝。
  mutable std::mutex slot_mutex;
  bool has_frame = false;
  std::shared_ptr<const ImageFrame> latest;

  // 统计。
  std::atomic<uint64_t> complete_frames{0};
  std::atomic<uint64_t> incomplete_frames{0};
  std::atomic<uint64_t> missed_frames{0};
  std::atomic<uint64_t> bad_packets{0};
};

// 上一次诊断日志时的累计值（接收线程独占）。
struct DebugSnapshot {
  int64_t last_log_ns = 0;
  uint64_t complete = 0;
  uint64_t incomplete = 0;
  uint64_t missed = 0;
  uint64_t bad = 0;
};

}  // namespace

struct ImageStreamReceiver::Impl {
  explicit Impl(int port) : port(port) {}
  ~Impl() { stop(); }

  bool start() {
    std::lock_guard<std::mutex> lock(lifecycle_mutex);
    if (running.load()) {
      return true;
    }
    if (port <= 0 || port > 65535) {
      WBC_LOG_ERROR(kLogTag, "图像拉流端口非法: {}", port);
      return false;
    }
    const int fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (fd < 0) {
      WBC_LOG_ERROR(kLogTag, "创建 UDP socket 失败: {}", std::strerror(errno));
      return false;
    }
    int on = 1;
    ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
    ::setsockopt(fd, SOL_SOCKET, SO_REUSEPORT, &on, sizeof(on));
    // 一帧的所有分包是连续突发到达的，接收缓冲区要足够大，否则内核会丢包
    // （实际大小受 net.core.rmem_max 限制）。
    int rcvbuf = kReceiveBufferBytes;
    ::setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);  // 绑定 0.0.0.0 才能收到广播包
    addr.sin_port = htons(static_cast<uint16_t>(port));
    if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
      WBC_LOG_ERROR(kLogTag, "绑定 UDP 端口 {} 失败: {}", port, std::strerror(errno));
      ::close(fd);
      return false;
    }

    int actual_rcvbuf = 0;
    socklen_t opt_len = sizeof(actual_rcvbuf);
    ::getsockopt(fd, SOL_SOCKET, SO_RCVBUF, &actual_rcvbuf, &opt_len);

    socket_fd = fd;
    stop_requested.store(false);
    running.store(true);
    thread = std::thread(&Impl::receiveLoop, this);
    WBC_LOG_INFO(kLogTag, "图像拉流已启动: UDP 端口 {}，接收缓冲区 {} 字节", port, actual_rcvbuf);
    return true;
  }

  void stop() {
    std::lock_guard<std::mutex> lock(lifecycle_mutex);
    stop_requested.store(true);
    if (thread.joinable()) {
      thread.join();
    }
    if (socket_fd >= 0) {
      ::close(socket_fd);
      socket_fd = -1;
    }
    running.store(false);
  }

  // 处理一个收到的 UDP 包：校验 → 重组 → 收齐后发布到最新帧槽。
  void handlePacket(const uint8_t* packet, size_t size) {
    if (size < kHeaderSize) {
      countBadPacket(packet, size);
      return;
    }
    const uint64_t frame_id = readLe64(packet);
    const uint32_t total = readLe32(packet + 8);
    const uint32_t index = readLe32(packet + 12);
    const uint32_t payload_len = readLe32(packet + 16);
    const int stream_index = streamIndexOf(packet, size);
    if (stream_index < 0) {
      unknown_id_packets.fetch_add(1, std::memory_order_relaxed);
      return;
    }
    // total 既不能超过全局上限，也不能超过该路的单帧包数上限（防止异常包触发巨量分配）。
    const uint32_t max_packets = maxPacketsFor(static_cast<ImageId>(packet[20]));
    if (total == 0 || total > kMaxPackets || total > max_packets || index >= total ||
        payload_len > kMaxPayload || size != kHeaderSize + payload_len) {
      countBadPacket(packet, size);
      return;
    }
    // 除最后一个包外，其余包的数据长度必须是 1400。
    if (index + 1 < total && payload_len != kMaxPayload) {
      countBadPacket(packet, size);
      return;
    }

    Stream& stream = streams[static_cast<size_t>(stream_index)];
    Assembly& current = stream.assembly;
    const int64_t now_ns = steadyNowNs();

    // 帧号不大于已收齐的帧：重复包或迟到的旧帧分包。
    if (stream.have_last_id && frame_id <= stream.last_complete_id) {
      const bool sender_restarted = now_ns - stream.last_complete_ns >= kLatePacketWindowNs;
      if (!sender_restarted) {
        return;
      }
      stream.have_last_id = false;  // 发送端重启，帧号重新计数
    }

    if (!current.active || frame_id != current.frame_id) {
      if (current.active && frame_id < current.frame_id &&
          current.frame_id - frame_id < kLateFrameGap &&
          now_ns - current.last_packet_ns < kLatePacketWindowNs) {
        return;  // 迟到的旧帧分包
      }
      if (current.active) {
        stream.incomplete_frames.fetch_add(1, std::memory_order_relaxed);
      }
      current.begin(frame_id, total);
      current.last_packet_ns = now_ns;
    }
    if (total != current.total_packets || current.got[index] != 0) {
      return;  // 同一帧内 total 不一致或重复 index
    }

    std::memcpy(current.data.data() + static_cast<size_t>(index) * kMaxPayload,
                packet + kHeaderSize, payload_len);
    current.got[index] = 1;
    ++current.received;
    current.last_packet_ns = now_ns;
    if (index + 1 == total) {
      current.last_packet_len = payload_len;
    }
    if (current.received == current.total_packets) {
      completeFrame(stream, frame_id, now_ns);
    }
  }

  void receiveLoop() {
    std::vector<std::vector<uint8_t>> buffers(kRecvBatch,
                                              std::vector<uint8_t>(kPacketBufSize));
    std::vector<iovec> iovs(kRecvBatch);
    std::vector<mmsghdr> msgs(kRecvBatch);
    for (int i = 0; i < kRecvBatch; ++i) {
      iovs[static_cast<size_t>(i)].iov_base = buffers[static_cast<size_t>(i)].data();
      iovs[static_cast<size_t>(i)].iov_len = kPacketBufSize;
      std::memset(&msgs[static_cast<size_t>(i)], 0, sizeof(mmsghdr));
      msgs[static_cast<size_t>(i)].msg_hdr.msg_iov = &iovs[static_cast<size_t>(i)];
      msgs[static_cast<size_t>(i)].msg_hdr.msg_iovlen = 1;
    }

    DebugSnapshot debug;
    debug.last_log_ns = steadyNowNs();
    while (!stop_requested.load()) {
      pollfd pfd{};
      pfd.fd = socket_fd;
      pfd.events = POLLIN;
      const int ready = ::poll(&pfd, 1, kPollTimeoutMs);
      if (ready < 0) {
        if (errno != EINTR) {
          WBC_LOG_DEBUG(kLogTag, "poll 失败: {}", std::strerror(errno));
        }
        continue;
      }
      if (ready == 0) {
        continue;
      }
      const int count = ::recvmmsg(socket_fd, msgs.data(), kRecvBatch, MSG_DONTWAIT, nullptr);
      if (count < 0) {
        if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
          WBC_LOG_DEBUG(kLogTag, "recvmmsg 失败: {}", std::strerror(errno));
        }
        continue;
      }
      for (int i = 0; i < count; ++i) {
        const size_t index = static_cast<size_t>(i);
        handlePacket(buffers[index].data(), msgs[index].msg_len);
      }
      logDebugStats(debug);
    }
  }

  // 包所属的流下标：image_id 在 1~7 之间时返回 0~6，否则返回 -1。
  // 过短的包只要还带着 image_id 字节（偏移 20）就仍然可以归属。
  static int streamIndexOf(const uint8_t* packet, size_t size) {
    if (size <= 20) {
      return -1;
    }
    const int image_id = packet[20];
    return image_id >= 1 && image_id <= kImageStreamCount ? image_id - 1 : -1;
  }

  // 坏包计入对应流的统计；image_id 非法或无法识别的包无法归属，计入全局计数。
  void countBadPacket(const uint8_t* packet, size_t size) {
    const int stream_index = streamIndexOf(packet, size);
    if (stream_index < 0) {
      unknown_id_packets.fetch_add(1, std::memory_order_relaxed);
      return;
    }
    streams[static_cast<size_t>(stream_index)].bad_packets.fetch_add(1, std::memory_order_relaxed);
  }

  // 一帧收齐：裁到实际长度，更新统计，把缓冲区交换进最新帧槽。
  void completeFrame(Stream& stream, uint64_t frame_id, int64_t now_ns) {
    Assembly& current = stream.assembly;
    const size_t size =
        static_cast<size_t>(current.total_packets - 1) * kMaxPayload + current.last_packet_len;
    current.data.resize(size);

    stream.complete_frames.fetch_add(1, std::memory_order_relaxed);
    if (stream.have_last_id && frame_id > stream.last_complete_id + 1) {
      stream.missed_frames.fetch_add(frame_id - stream.last_complete_id - 1,
                                     std::memory_order_relaxed);
    }
    stream.have_last_id = true;
    stream.last_complete_id = frame_id;
    stream.last_complete_ns = now_ns;
    current.active = false;

    // 只交换缓冲区指针，避免大块拷贝；读侧持有快照指针期间数据保持有效。
    // 交换后重组槽的缓冲区被取走，下一帧由 begin() 重新分配。
    auto frame = std::make_shared<ImageFrame>();
    frame->data.swap(current.data);
    frame->frame_id = frame_id;
    frame->receive_time_ns = now_ns;
    std::lock_guard<std::mutex> lock(stream.slot_mutex);
    stream.latest = std::move(frame);
    stream.has_frame = true;
  }

  // 每 5 秒汇总一次各路统计（debug 级别），没有收包时保持安静。
  void logDebugStats(DebugSnapshot& debug) {
    const int64_t now_ns = steadyNowNs();
    if (now_ns - debug.last_log_ns < kDebugLogIntervalNs) {
      return;
    }
    uint64_t complete = 0;
    uint64_t incomplete = 0;
    uint64_t missed = 0;
    uint64_t bad = unknown_id_packets.load(std::memory_order_relaxed);
    for (const Stream& stream : streams) {
      complete += stream.complete_frames.load(std::memory_order_relaxed);
      incomplete += stream.incomplete_frames.load(std::memory_order_relaxed);
      missed += stream.missed_frames.load(std::memory_order_relaxed);
      bad += stream.bad_packets.load(std::memory_order_relaxed);
    }
    debug.last_log_ns = now_ns;
    if (complete == debug.complete && bad == debug.bad && incomplete == debug.incomplete) {
      return;
    }
    WBC_LOG_DEBUG(kLogTag, 
                  "图像拉流近 5 s: 收齐 {} 帧，残帧 {}，丢帧 {}，坏包 {}（累计）",
                  complete - debug.complete, incomplete - debug.incomplete, missed - debug.missed,
                  bad - debug.bad);
    debug.complete = complete;
    debug.incomplete = incomplete;
    debug.missed = missed;
    debug.bad = bad;
  }

  int port;
  std::mutex lifecycle_mutex;
  int socket_fd = -1;
  std::thread thread;
  std::atomic<bool> running{false};
  std::atomic<bool> stop_requested{false};
  std::array<Stream, kImageStreamCount> streams;
  std::atomic<uint64_t> unknown_id_packets{0};
};

ImageStreamReceiver::ImageStreamReceiver(int port) : impl_(std::make_unique<Impl>(port)) {}

ImageStreamReceiver::~ImageStreamReceiver() = default;

bool ImageStreamReceiver::start() { return impl_->start(); }

void ImageStreamReceiver::stop() { impl_->stop(); }

bool ImageStreamReceiver::running() const { return impl_->running.load(); }

bool ImageStreamReceiver::latestShared(ImageId id, std::shared_ptr<const ImageFrame>& frame) const {
  const int index = streamIndex(id);
  if (index < 0) {
    return false;
  }
  const Stream& stream = impl_->streams[static_cast<size_t>(index)];
  std::lock_guard<std::mutex> lock(stream.slot_mutex);
  if (!stream.has_frame || !stream.latest) {
    return false;
  }
  if (steadyNowNs() - stream.latest->receive_time_ns > kStaleTimeoutNs) {
    return false;
  }
  frame = stream.latest;  // 只复制指针，不拷贝图像数据
  return true;
}

bool ImageStreamReceiver::latest(ImageId id, ImageFrame& frame) const {
  std::shared_ptr<const ImageFrame> shared;
  if (!latestShared(id, shared)) {
    return false;
  }
  frame = *shared;
  return true;
}

ImageStreamStats ImageStreamReceiver::stats(ImageId id) const {
  ImageStreamStats result;
  const int index = streamIndex(id);
  if (index < 0) {
    return result;
  }
  const Stream& stream = impl_->streams[static_cast<size_t>(index)];
  result.complete_frames = stream.complete_frames.load(std::memory_order_relaxed);
  result.incomplete_frames = stream.incomplete_frames.load(std::memory_order_relaxed);
  result.missed_frames = stream.missed_frames.load(std::memory_order_relaxed);
  result.bad_packets = stream.bad_packets.load(std::memory_order_relaxed);
  return result;
}

}  // namespace wbc::record
