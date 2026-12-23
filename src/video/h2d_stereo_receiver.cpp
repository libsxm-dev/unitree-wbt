// 职责：接收 H2D 头部双目相机的两路 RTP/H.264 单播流并解码成 RGB 图像。
//
// 线程结构见头文件。每路流一个接收/解码线程：poll → recvfrom → RTP 解析
// （RFC 3550）→ H.264 重组（RFC 6184：单 NAL / STAP-A / FU-A，按 marker 判定
// 访问单元结束）→ 补 SPS/PPS → Annex-B → libavcodec 解码 → libswscale 转
// RGB24 → 写入该路的最新帧槽。
//
// 没有 FFmpeg 时（-DWBC_VIDEO_NO_FFMPEG）解码器被替换成占位实现，start()
// 直接返回 false；RTP/H.264 重组部分不依赖 FFmpeg，始终参与编译。

#include "video/h2d_stereo_receiver.h"

#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifndef WBC_VIDEO_NO_FFMPEG
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/error.h>
#include <libavutil/pixfmt.h>
#include <libswscale/swscale.h>
}
#endif

#include "common/logging.h"

namespace wbc::video {
namespace {

// 本模块日志的模块标签（WBC_LOG_* 的第一个参数）。
constexpr const char* kLogTag = "video";

// RTP（RFC 3550）。
constexpr size_t kRtpHeaderSize = 12;
constexpr uint8_t kRtpVersion = 2;
constexpr uint8_t kPayloadTypeH264 = 96;

// H.264 RTP 负载（RFC 6184）。
constexpr uint8_t kNalTypeSps = 7;
constexpr uint8_t kNalTypePps = 8;
constexpr uint8_t kNalTypeStapA = 24;
constexpr uint8_t kNalTypeFuA = 28;

// 收包参数。
constexpr size_t kMaxPacketSize = 65536;  // UDP 数据报的上限
constexpr int kPollTimeoutMs = 50;        // stop() 后线程最多再等这么久

// 单个访问单元的字节上限：正常流量远小于它（1080p 的关键帧也只有几百 KB），
// 超过上限的访问单元按坏包丢弃，防止异常流把内存撑大。
constexpr size_t kMaxAccessUnitBytes = 16u * 1024u * 1024u;

// 限频日志的间隔。
constexpr int64_t kLogIntervalNs = 5'000'000'000;

// Annex-B 起始码。
constexpr uint8_t kStartCode[4] = {0x00, 0x00, 0x00, 0x01};

uint16_t readBe16(const uint8_t* p) {
  return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) << 8 | p[1]);
}

uint32_t readBe32(const uint8_t* p) {
  return static_cast<uint32_t>(p[0]) << 24 | static_cast<uint32_t>(p[1]) << 16 |
         static_cast<uint32_t>(p[2]) << 8 | static_cast<uint32_t>(p[3]);
}

int64_t steadyNowNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

// 限频日志：第一次调用放行，之后每 kLogIntervalNs 放行一次，
// 并把两次之间被抑制的条数交给调用方。
class RateLimitedLog {
 public:
  bool allow(int64_t now_ns, uint64_t& suppressed) {
    if (first_ || now_ns - last_ns_ >= kLogIntervalNs) {
      suppressed = suppressed_;
      suppressed_ = 0;
      last_ns_ = now_ns;
      first_ = false;
      return true;
    }
    ++suppressed_;
    return false;
  }

 private:
  bool first_ = true;
  int64_t last_ns_ = 0;
  uint64_t suppressed_ = 0;
};

// 被抑制日志的补充说明（没有抑制时为空串）。
std::string suppressedNote(uint64_t suppressed) {
  if (suppressed == 0) {
    return std::string();
  }
  return "（另有 " + std::to_string(suppressed) + " 条同类日志被抑制）";
}

// ---------------------------------------------------------------------------
// RTP 解析
// ---------------------------------------------------------------------------

// 一个 RTP 包的解析结果；payload 指向原始数据报内部，不拷贝。
struct RtpPacket {
  bool marker = false;
  uint8_t payload_type = 0;
  uint16_t sequence = 0;
  uint32_t timestamp = 0;
  const uint8_t* payload = nullptr;
  size_t payload_size = 0;
};

// 按 RFC 3550 解析一个 RTP 包：固定 12 字节头 + CSRC 列表 + 可选扩展头，
// 末尾的可选填充按最后一个字节给出的长度去掉。格式不合法时返回 false。
bool parseRtp(const uint8_t* data, size_t size, RtpPacket& out) {
  if (size < kRtpHeaderSize) {
    return false;
  }
  if ((data[0] >> 6) != kRtpVersion) {
    return false;
  }
  const uint8_t csrc_count = data[0] & 0x0F;
  const bool extension = (data[0] & 0x10) != 0;
  const bool padding = (data[0] & 0x20) != 0;
  out.marker = (data[1] & 0x80) != 0;
  out.payload_type = data[1] & 0x7F;
  out.sequence = readBe16(data + 2);
  out.timestamp = readBe32(data + 4);

  size_t offset = kRtpHeaderSize + static_cast<size_t>(csrc_count) * 4;
  if (extension) {
    if (size < offset + 4) {
      return false;
    }
    // 扩展头：4 字节（profile + 以 32 位字为单位的长度）+ 扩展数据。
    offset += 4 + static_cast<size_t>(readBe16(data + offset + 2)) * 4;
  }
  if (size < offset) {
    return false;
  }
  size_t end = size;
  if (padding) {
    const size_t pad = data[size - 1];
    if (pad == 0 || pad > size - offset) {
      return false;
    }
    end = size - pad;
  }
  out.payload = data + offset;
  out.payload_size = end - offset;
  return true;
}

// ---------------------------------------------------------------------------
// H.264 重组（RFC 6184）
// ---------------------------------------------------------------------------

// 送入一个 RTP 包后的结果。
struct DepacketizeResult {
  bool complete = false;                // access_unit 中是一个可解码的完整访问单元
  bool dropped = false;                 // 丢弃了一个不完整的访问单元
  bool malformed = false;               // 本包负载格式错误或打包类型不支持
  bool missing_parameter_sets = false;  // 该访问单元没有 SPS/PPS，也没有缓存可用
};

// 把 RTP 负载还原成 Annex-B 访问单元。
//
// 支持的打包类型：单 NAL 单元包（类型 1~23）、STAP-A（24）、FU-A（28）。
// 访问单元在 marker 位为 1 的包结束时完成。序号不连续、时间戳变化而上一个包
// 没有 marker，都说明有丢包：这样的访问单元整体丢弃并计数。
// 码流里带过的 SPS/PPS 会缓存下来，访问单元自己不带时补在它的前面。
class H264Depacketizer {
 public:
  DepacketizeResult push(const RtpPacket& packet, std::vector<uint8_t>& access_unit) {
    DepacketizeResult result;
    if (have_previous_) {
      const bool timestamp_changed = packet.timestamp != previous_timestamp_;
      if (timestamp_changed) {
        // 时间戳变了而上一个包没有 marker：上一个访问单元的结尾丢了。
        if (vcl_count_ > 0 || fu_active_) {
          result.dropped = true;
        }
        resetAccessUnit();
      }
      // 序号不连续：有丢包。
      const uint16_t step = static_cast<uint16_t>(packet.sequence - previous_sequence_);
      if (step != 1) {
        // 恰好缺 1 包、时间戳又变了、且上一个包没有 marker：按发送端的规矩，
        // 缺的正是上一个访问单元带 marker 的结尾包，当前访问单元不受影响。
        // 其它情况无法判断丢的是谁的包：当前访问单元作废，已开始的分片也要重置。
        const bool only_previous_end_lost = timestamp_changed && !previous_marker_ && step == 2;
        if (!only_previous_end_lost) {
          damaged_ = true;
          resetFragment();
        }
      }
    }
    have_previous_ = true;
    previous_sequence_ = packet.sequence;
    previous_timestamp_ = packet.timestamp;
    previous_marker_ = packet.marker;

    if (!pushPayload(packet.payload, packet.payload_size)) {
      damaged_ = true;
      result.malformed = true;
    }

    if (packet.marker) {
      if (damaged_) {
        result.dropped = true;
      } else if (vcl_count_ > 0) {
        build(access_unit);
        result.complete = true;
        result.missing_parameter_sets =
            (!au_has_sps_ && sps_.empty()) || (!au_has_pps_ && pps_.empty());
      }
      resetAccessUnit();
    }
    return result;
  }

 private:
  // 把一个 NAL 单元（不含起始码）追加到当前访问单元。
  bool appendNal(const uint8_t* nal, size_t size) {
    if (size == 0) {
      return false;
    }
    const uint8_t type = nal[0] & 0x1F;
    if (type == 0 || type > 23) {
      return false;  // 0 未定义，24~31 是 RTP 打包类型而不是 NAL 类型
    }
    if (type == kNalTypeSps) {
      sps_.assign(nal, nal + size);
      au_has_sps_ = true;
    } else if (type == kNalTypePps) {
      pps_.assign(nal, nal + size);
      au_has_pps_ = true;
    }
    if (type <= 5) {
      ++vcl_count_;  // 1~5 是图像片
    }
    if (au_.size() + sizeof(kStartCode) + size > kMaxAccessUnitBytes) {
      return false;
    }
    au_.insert(au_.end(), kStartCode, kStartCode + sizeof(kStartCode));
    au_.insert(au_.end(), nal, nal + size);
    return true;
  }

  // 处理一个 RTP 负载；格式错误或不支持时返回 false。
  bool pushPayload(const uint8_t* data, size_t size) {
    if (size == 0) {
      return false;
    }
    const uint8_t type = data[0] & 0x1F;
    if (type >= 1 && type <= 23) {
      // 单 NAL 单元包：整个负载就是一个 NAL 单元。
      return appendNal(data, size);
    }
    if (type == kNalTypeStapA) {
      // STAP-A：1 字节头，后面是若干个「2 字节长度 + NAL 单元」。
      size_t offset = 1;
      bool ok = true;
      while (ok && offset + 2 <= size) {
        const size_t length = readBe16(data + offset);
        offset += 2;
        if (length == 0 || length > size - offset) {
          ok = false;
          break;
        }
        ok = appendNal(data + offset, length);
        offset += length;
      }
      return ok && offset == size;
    }
    if (type == kNalTypeFuA) {
      // FU-A：1 字节 FU indicator + 1 字节 FU header（S/E/R + 原 NAL 类型），
      // 后面是分片数据。S 置位时用 FU header 里的类型重建 NAL 头。
      if (size < 2) {
        return false;
      }
      const uint8_t fu_header = data[1];
      const uint8_t nal_type = fu_header & 0x1F;
      if (nal_type == 0 || nal_type > 23) {
        return false;
      }
      const bool start = (fu_header & 0x80) != 0;
      const bool end = (fu_header & 0x40) != 0;
      if (start) {
        if (fu_active_) {
          return false;  // 上一个分片还没收完
        }
        fu_active_ = true;
        fu_type_ = nal_type;
        fu_nal_.clear();
        fu_nal_.push_back(static_cast<uint8_t>((data[0] & 0xE0) | nal_type));
      } else if (!fu_active_ || nal_type != fu_type_) {
        return false;  // 丢了开头，或与正在重组的类型不一致
      }
      if (fu_nal_.size() + (size - 2) > kMaxAccessUnitBytes) {
        return false;  // 分片总长超过单个访问单元的上限
      }
      fu_nal_.insert(fu_nal_.end(), data + 2, data + size);
      if (end) {
        fu_active_ = false;
        return appendNal(fu_nal_.data(), fu_nal_.size());
      }
      return true;
    }
    // STAP-B（25）、MTAP16（26）、MTAP24（27）、FU-B（29）以及 30/31：不支持。
    return false;
  }

  // 输出当前访问单元（Annex-B），前面补上它自己没带的 SPS/PPS。
  void build(std::vector<uint8_t>& out) const {
    out.clear();
    out.reserve(sps_.size() + pps_.size() + au_.size() + 2 * sizeof(kStartCode));
    if (!au_has_sps_ && !sps_.empty()) {
      out.insert(out.end(), kStartCode, kStartCode + sizeof(kStartCode));
      out.insert(out.end(), sps_.begin(), sps_.end());
    }
    if (!au_has_pps_ && !pps_.empty()) {
      out.insert(out.end(), kStartCode, kStartCode + sizeof(kStartCode));
      out.insert(out.end(), pps_.begin(), pps_.end());
    }
    out.insert(out.end(), au_.begin(), au_.end());
  }

  void resetFragment() {
    fu_active_ = false;
    fu_type_ = 0;
    fu_nal_.clear();
  }

  void resetAccessUnit() {
    au_.clear();
    vcl_count_ = 0;
    au_has_sps_ = false;
    au_has_pps_ = false;
    damaged_ = false;
    resetFragment();
  }

  // 缓存的参数集。
  std::vector<uint8_t> sps_;
  std::vector<uint8_t> pps_;

  // 当前访问单元。
  std::vector<uint8_t> au_;
  size_t vcl_count_ = 0;
  bool au_has_sps_ = false;
  bool au_has_pps_ = false;
  bool damaged_ = false;

  // 正在重组的 FU-A 分片。
  bool fu_active_ = false;
  uint8_t fu_type_ = 0;
  std::vector<uint8_t> fu_nal_;

  // 上一个包的序号与时间戳（用于发现丢包）。
  bool have_previous_ = false;
  uint16_t previous_sequence_ = 0;
  uint32_t previous_timestamp_ = 0;
  bool previous_marker_ = false;
};

// ---------------------------------------------------------------------------
// H.264 解码与色彩转换
// ---------------------------------------------------------------------------

#ifdef WBC_VIDEO_NO_FFMPEG

// 没有 FFmpeg 时的占位解码器：接口与真实解码器一致，start() 在此之前就返回 false。
class H264Decoder {
 public:
  bool open() { return false; }
  void close() {}

  template <typename OnImage>
  bool decode(const uint8_t*, size_t, OnImage&&) {
    return false;
  }
};

#else

// libavcodec H.264 解码器 + libswscale YUV→RGB24 转换。
// 只使用 FFmpeg 4.4 与 6/7 都有的 send/receive 接口。
class H264Decoder {
 public:
  H264Decoder() = default;
  ~H264Decoder() { close(); }
  H264Decoder(const H264Decoder&) = delete;
  H264Decoder& operator=(const H264Decoder&) = delete;

  bool open() {
    codec_ = avcodec_find_decoder(AV_CODEC_ID_H264);
    if (codec_ == nullptr) {
      WBC_LOG_ERROR(kLogTag, "FFmpeg 里没有 H.264 解码器");
      return false;
    }
    context_ = avcodec_alloc_context3(codec_);
    if (context_ == nullptr) {
      WBC_LOG_ERROR(kLogTag, "分配 H.264 解码上下文失败");
      return false;
    }
    // 单线程解码；不等参考帧重排，收到一个访问单元就尽快吐出一帧。
    // FFmpeg 7.1 起 AV_CODEC_FLAG_LOW_DELAY 废弃，改用 AV_CODEC_FLAG2_FAST。
    context_->thread_count = 1;
#if LIBAVCODEC_VERSION_INT >= AV_VERSION_INT(61, 0, 0)
    context_->flags2 |= AV_CODEC_FLAG2_FAST;
#else
    context_->flags |= AV_CODEC_FLAG_LOW_DELAY;
#endif
    const int ret = avcodec_open2(context_, codec_, nullptr);
    if (ret < 0) {
      logError("打开解码器失败", ret);
      close();
      return false;
    }
    packet_ = av_packet_alloc();
    frame_ = av_frame_alloc();
    if (packet_ == nullptr || frame_ == nullptr) {
      WBC_LOG_ERROR(kLogTag, "分配 H.264 解码包或帧失败");
      close();
      return false;
    }
    return true;
  }

  void close() {
    if (sws_ != nullptr) {
      sws_freeContext(sws_);
      sws_ = nullptr;
    }
    if (frame_ != nullptr) {
      av_frame_free(&frame_);
    }
    if (packet_ != nullptr) {
      av_packet_free(&packet_);
    }
    if (context_ != nullptr) {
      avcodec_free_context(&context_);
    }
    codec_ = nullptr;
  }

  // 解码一个 Annex-B 访问单元（作为一个包送入），对每个解码出的帧调用
  // on_image(RgbImagePtr)。送入或取帧失败时清空解码器缓冲并返回 false。
  template <typename OnImage>
  bool decode(const uint8_t* data, size_t size, OnImage&& on_image) {
    packet_->data = const_cast<uint8_t*>(data);
    packet_->size = static_cast<int>(size);
    int ret = avcodec_send_packet(context_, packet_);
    if (ret < 0) {
      logError("送入访问单元失败", ret);
      recover();
      return false;
    }
    for (;;) {
      ret = avcodec_receive_frame(context_, frame_);
      if (ret == AVERROR(EAGAIN) || ret == AVERROR_EOF) {
        return true;  // 这次没有更多帧（帧可能在后续访问单元之后才吐出来）
      }
      if (ret < 0) {
        logError("取解码帧失败", ret);
        recover();
        return false;
      }
      auto image = std::make_shared<wbc::RgbImage>();
      const bool converted = toRgb(*frame_, *image);
      av_frame_unref(frame_);
      if (!converted) {
        return false;
      }
      on_image(std::move(image));
    }
  }

 private:
  // 解码出错后清空缓冲，下一个访问单元从头开始。
  void recover() { avcodec_flush_buffers(context_); }

  // YUV（通常是 YUV420P）→ RGB24。分辨率或像素格式变化时重建转换上下文。
  bool toRgb(const AVFrame& frame, wbc::RgbImage& image) {
    const int width = frame.width;
    const int height = frame.height;
    if (width <= 0 || height <= 0) {
      logError("解码帧的尺寸非法", 0);
      return false;
    }
    if (sws_ == nullptr || sws_width_ != width || sws_height_ != height ||
        sws_format_ != frame.format) {
      if (sws_ != nullptr) {
        sws_freeContext(sws_);
        sws_ = nullptr;
      }
      sws_ = sws_getCachedContext(nullptr, width, height,
                                 static_cast<AVPixelFormat>(frame.format), width, height,
                                 AV_PIX_FMT_RGB24, SWS_BILINEAR, nullptr, nullptr, nullptr);
      if (sws_ == nullptr) {
        logError("创建色彩转换上下文失败", 0);
        return false;
      }
      sws_width_ = width;
      sws_height_ = height;
      sws_format_ = frame.format;
      WBC_LOG_INFO(kLogTag, "H.264 解码输出：{}x{}，像素格式 {}", width, height,
                   static_cast<int>(frame.format));
    }
    image.width = width;
    image.height = height;
    image.rgb.resize(static_cast<size_t>(width) * static_cast<size_t>(height) * 3);
    uint8_t* dst[1] = {image.rgb.data()};
    const int dst_stride[1] = {width * 3};
    const int rows = sws_scale(sws_, frame.data, frame.linesize, 0, height, dst, dst_stride);
    if (rows != height) {
      logError("色彩转换失败", 0);
      return false;
    }
    return true;
  }

  void logError(const char* what, int error) {
    uint64_t suppressed = 0;
    if (!error_log_.allow(steadyNowNs(), suppressed)) {
      return;
    }
    std::string detail;
    if (error != 0) {
      char text[AV_ERROR_MAX_STRING_SIZE] = {};
      av_strerror(error, text, sizeof(text));
      detail = std::string("（") + text + "）";
    }
    WBC_LOG_WARN(kLogTag, "H.264 解码：{}{}，已清空解码器缓冲后继续{}", what, detail,
                 suppressedNote(suppressed));
  }

  const AVCodec* codec_ = nullptr;
  AVCodecContext* context_ = nullptr;
  AVPacket* packet_ = nullptr;
  AVFrame* frame_ = nullptr;
  SwsContext* sws_ = nullptr;
  int sws_width_ = 0;
  int sws_height_ = 0;
  int sws_format_ = -1;
  RateLimitedLog error_log_;
};

// libavcodec 自己会往 stderr 打印警告（例如丢包后的错误隐藏），码流有问题时会刷屏。
// 这里把它接到本模块的日志上并限频。回调是进程级的，在 start() 里安装一次。
void ffmpegLogCallback(void* ptr, int level, const char* format, va_list args) {
  if (level > AV_LOG_WARNING) {
    return;
  }
  char text[512] = {};
  int print_prefix = 1;
  av_log_format_line(ptr, level, format, args, text, sizeof(text), &print_prefix);
  std::string message(text);
  while (!message.empty() && (message.back() == '\n' || message.back() == '\r')) {
    message.pop_back();
  }
  static std::mutex mutex;
  static RateLimitedLog limiter;
  std::lock_guard<std::mutex> lock(mutex);
  uint64_t suppressed = 0;
  if (!limiter.allow(steadyNowNs(), suppressed)) {
    return;
  }
  WBC_LOG_WARN(kLogTag, "FFmpeg: {}{}", message, suppressedNote(suppressed));
}

#endif  // WBC_VIDEO_NO_FFMPEG

// ---------------------------------------------------------------------------
// 单路流的状态
// ---------------------------------------------------------------------------

// 一路流（一个 UDP 端口）的全部状态。
struct Stream {
  const char* name = "";  // 日志里的名字："左目" / "右目"
  int port = 0;
  int fd = -1;
  std::thread thread;
  std::unique_ptr<H264Decoder> decoder;  // 只由该路的接收线程使用

  // 最新帧槽：接收线程写、调用方线程读。锁内只交换指针。
  mutable std::mutex frame_mutex;
  wbc::RgbImagePtr latest;

  // 统计。
  std::atomic<uint64_t> packets{0};
  std::atomic<uint64_t> frames_decoded{0};
  std::atomic<uint64_t> decode_errors{0};
  std::atomic<uint64_t> incomplete_frames{0};
  std::atomic<uint64_t> missing_parameter_sets{0};
  std::atomic<int> width{0};
  std::atomic<int> height{0};

  wbc::RgbImagePtr latestFrame() const {
    std::lock_guard<std::mutex> lock(frame_mutex);
    return latest;
  }

  StereoStats stats() const {
    StereoStats s;
    s.packets = packets.load(std::memory_order_relaxed);
    s.frames_decoded = frames_decoded.load(std::memory_order_relaxed);
    s.decode_errors = decode_errors.load(std::memory_order_relaxed);
    s.incomplete_frames = incomplete_frames.load(std::memory_order_relaxed);
    s.width = width.load(std::memory_order_relaxed);
    s.height = height.load(std::memory_order_relaxed);
    return s;
  }
};

// 接收线程的私有状态（只在该线程内访问）。
struct StreamContext {
  H264Depacketizer depacketizer;
  std::vector<uint8_t> packet = std::vector<uint8_t>(kMaxPacketSize);
  std::vector<uint8_t> access_unit;
  RateLimitedLog bad_rtp_log;
  RateLimitedLog bad_type_log;
  RateLimitedLog malformed_log;
  RateLimitedLog missing_ps_log;
};

// 绑定 0.0.0.0:<port> 的非阻塞 UDP socket；失败时返回 -1 并记日志。
[[maybe_unused]] int bindSocket(const char* name, int port, int receive_buffer_bytes) {
  const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) {
    WBC_LOG_ERROR(kLogTag, "{}：创建 UDP socket 失败: {}", name, std::strerror(errno));
    return -1;
  }
  const int one = 1;
  if (::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one)) < 0) {
    WBC_LOG_WARN(kLogTag, "{}：设置 SO_REUSEADDR 失败: {}", name, std::strerror(errno));
  }
  if (receive_buffer_bytes > 0) {
    // 只是建议值：内核会把它翻倍并按 rmem_max 截断，失败不影响接收。
    if (::setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &receive_buffer_bytes,
                     sizeof(receive_buffer_bytes)) < 0) {
      WBC_LOG_WARN(kLogTag, "{}：设置接收缓冲区（{} 字节）失败: {}", name, receive_buffer_bytes,
                   std::strerror(errno));
    }
  }
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(static_cast<uint16_t>(port));
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  if (::bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) < 0) {
    WBC_LOG_ERROR(kLogTag, "{}：绑定 UDP 端口 {} 失败: {}", name, port, std::strerror(errno));
    ::close(fd);
    return -1;
  }
  const int flags = ::fcntl(fd, F_GETFL, 0);
  if (flags < 0 || ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) {
    WBC_LOG_ERROR(kLogTag, "{}：把 UDP socket 设为非阻塞失败: {}", name, std::strerror(errno));
    ::close(fd);
    return -1;
  }
  return fd;
}

void closeSocket(int& fd) {
  if (fd >= 0) {
    ::close(fd);
    fd = -1;
  }
}

}  // namespace

// ---------------------------------------------------------------------------
// H2dStereoReceiver
// ---------------------------------------------------------------------------

struct H2dStereoReceiver::Impl {
  explicit Impl(const StereoConfig& config)
      : left_port(config.left_port),
        right_port(config.right_port),
        receive_buffer_bytes(config.receive_buffer_bytes) {
    left.name = "左目";
    left.port = left_port;
    right.name = "右目";
    right.port = right_port;
  }

  // start() / stop() 串行化；running / stop_requested 供线程与 running() 无锁读取。
  std::mutex lifecycle_mutex;
  std::atomic<bool> running{false};
  std::atomic<bool> stop_requested{false};

  int left_port;
  int right_port;
  int receive_buffer_bytes;
  Stream left;
  Stream right;

  bool start() {
    std::lock_guard<std::mutex> lock(lifecycle_mutex);
    if (running.load()) {
      WBC_LOG_WARN(kLogTag, "H2D 双目接收已在运行，忽略重复的 start()");
      return true;
    }
#ifdef WBC_VIDEO_NO_FFMPEG
    WBC_LOG_ERROR(kLogTag,
                  "编译时没有启用 FFmpeg（缺少 libavcodec/libavutil/libswscale 开发包），"
                  "无法接收 H2D 双目视频");
    return false;
#else
    if (left_port <= 0 || left_port > 65535 || right_port <= 0 || right_port > 65535 ||
        left_port == right_port) {
      WBC_LOG_ERROR(kLogTag, "端口配置非法：左目 {}，右目 {}", left_port, right_port);
      return false;
    }
    // 先把两个 socket 都绑定好：任何一个失败都整体回滚，不留半启动状态。
    Stream* streams[2] = {&left, &right};
    for (Stream* stream : streams) {
      stream->fd = bindSocket(stream->name, stream->port, receive_buffer_bytes);
      if (stream->fd < 0) {
        for (Stream* other : streams) {
          closeSocket(other->fd);
        }
        return false;
      }
    }
    av_log_set_callback(ffmpegLogCallback);
    for (Stream* stream : streams) {
      stream->decoder = std::make_unique<H264Decoder>();
      if (!stream->decoder->open()) {
        for (Stream* other : streams) {
          closeSocket(other->fd);
          other->decoder.reset();
        }
        return false;
      }
    }
    stop_requested.store(false);
    try {
      for (Stream* stream : streams) {
        stream->thread = std::thread(&Impl::receiveLoop, this, std::ref(*stream));
      }
    } catch (const std::exception& e) {
      // 线程创建失败：整体回滚，不留半启动状态。
      WBC_LOG_ERROR(kLogTag, "启动接收线程失败: {}", e.what());
      stop_requested.store(true);
      for (Stream* stream : streams) {
        if (stream->thread.joinable()) {
          stream->thread.join();
        }
        closeSocket(stream->fd);
        stream->decoder.reset();
      }
      return false;
    }
    running.store(true);
    WBC_LOG_INFO(kLogTag, "H2D 双目接收已启动：左目 UDP 端口 {}，右目 UDP 端口 {}", left_port,
                 right_port);
    return true;
#endif
  }

  void stop() {
    std::lock_guard<std::mutex> lock(lifecycle_mutex);
    if (!running.load()) {
      return;
    }
    stop_requested.store(true);
    Stream* streams[2] = {&left, &right};
    for (Stream* stream : streams) {
      if (stream->thread.joinable()) {
        stream->thread.join();
      }
    }
    for (Stream* stream : streams) {
      closeSocket(stream->fd);
      stream->decoder.reset();
    }
    running.store(false);
    WBC_LOG_INFO(kLogTag, "H2D 双目接收已停止：左目 {}，右目 {}", describe(left.stats()),
                 describe(right.stats()));
  }

  // 接收/解码线程：一直循环到 stop() 置位。
  void receiveLoop(Stream& stream) {
    try {
      StreamContext ctx;
      int64_t last_log_ns = steadyNowNs();
      while (!stop_requested.load()) {
        pollfd pfd{};
        pfd.fd = stream.fd;
        pfd.events = POLLIN;
        const int ready = ::poll(&pfd, 1, kPollTimeoutMs);
        if (ready < 0) {
          if (errno == EINTR) {
            continue;
          }
          WBC_LOG_ERROR(kLogTag, "{}：poll 失败，接收线程退出: {}", stream.name,
                        std::strerror(errno));
          break;
        }
        if (ready > 0) {
          // 一次 poll 之后把内核缓冲里的包都收完，直到 EAGAIN。
          while (!stop_requested.load()) {
            const ssize_t n = ::recv(stream.fd, ctx.packet.data(), ctx.packet.size(), 0);
            if (n < 0) {
              if (errno == EINTR) {
                continue;
              }
              if (errno == EAGAIN || errno == EWOULDBLOCK) {
                break;
              }
              WBC_LOG_ERROR(kLogTag, "{}：recvfrom 失败，接收线程退出: {}", stream.name,
                            std::strerror(errno));
              return;
            }
            if (n == 0) {
              break;
            }
            handlePacket(stream, ctx, ctx.packet.data(), static_cast<size_t>(n));
          }
        }
        const int64_t now_ns = steadyNowNs();
        if (now_ns - last_log_ns >= kLogIntervalNs) {
          last_log_ns = now_ns;
          logStats(stream);
        }
      }
    } catch (const std::exception& e) {
      WBC_LOG_ERROR(kLogTag, "{}：接收线程异常退出: {}", stream.name, e.what());
    } catch (...) {
      WBC_LOG_ERROR(kLogTag, "{}：接收线程异常退出（未知异常）", stream.name);
    }
  }

  // 处理一个 UDP 数据报：RTP 解析 → 重组 →（有完整访问单元时）解码并发布。
  void handlePacket(Stream& stream, StreamContext& ctx, const uint8_t* data, size_t size) {
    stream.packets.fetch_add(1, std::memory_order_relaxed);
    RtpPacket rtp;
    if (!parseRtp(data, size, rtp)) {
      uint64_t suppressed = 0;
      if (ctx.bad_rtp_log.allow(steadyNowNs(), suppressed)) {
        WBC_LOG_WARN(kLogTag, "{}：RTP 包格式错误（{} 字节），已丢弃{}", stream.name, size,
                     suppressedNote(suppressed));
      }
      return;
    }
    if (rtp.payload_type != kPayloadTypeH264) {
      uint64_t suppressed = 0;
      if (ctx.bad_type_log.allow(steadyNowNs(), suppressed)) {
        WBC_LOG_WARN(kLogTag, "{}：忽略负载类型 {} 的 RTP 包（只接收 H.264 的 {}）{}",
                     stream.name, static_cast<int>(rtp.payload_type),
                     static_cast<int>(kPayloadTypeH264), suppressedNote(suppressed));
      }
      return;
    }

    const DepacketizeResult result = ctx.depacketizer.push(rtp, ctx.access_unit);
    if (result.malformed) {
      uint64_t suppressed = 0;
      if (ctx.malformed_log.allow(steadyNowNs(), suppressed)) {
        WBC_LOG_WARN(kLogTag,
                     "{}：H.264 RTP 负载格式错误、打包类型不支持或分片不完整，本访问单元作废{}",
                     stream.name, suppressedNote(suppressed));
      }
    }
    if (result.dropped) {
      stream.incomplete_frames.fetch_add(1, std::memory_order_relaxed);
    }
    if (!result.complete) {
      return;
    }
    if (result.missing_parameter_sets) {
      const uint64_t count =
          stream.missing_parameter_sets.fetch_add(1, std::memory_order_relaxed) + 1;
      uint64_t suppressed = 0;
      if (ctx.missing_ps_log.allow(steadyNowNs(), suppressed)) {
        WBC_LOG_WARN(kLogTag, "{}：第 {} 个访问单元没有 SPS/PPS，码流里也还没出现过，解码可能失败{}",
                     stream.name, count, suppressedNote(suppressed));
      }
    }
    const bool ok = stream.decoder->decode(
        ctx.access_unit.data(), ctx.access_unit.size(),
        [&stream](wbc::RgbImagePtr image) { publish(stream, std::move(image)); });
    if (!ok) {
      stream.decode_errors.fetch_add(1, std::memory_order_relaxed);
    }
  }

  // 把解码出的图像放进最新帧槽（只保留最新一帧）。
  static void publish(Stream& stream, wbc::RgbImagePtr image) {
    stream.width.store(image->width, std::memory_order_relaxed);
    stream.height.store(image->height, std::memory_order_relaxed);
    {
      std::lock_guard<std::mutex> lock(stream.frame_mutex);
      stream.latest = std::move(image);
    }
    stream.frames_decoded.fetch_add(1, std::memory_order_relaxed);
  }

  static void logStats(const Stream& stream) {
    const StereoStats s = stream.stats();
    if (s.packets == 0) {
      return;  // 还没有收到任何包，不刷日志
    }
    WBC_LOG_DEBUG(kLogTag,
                  "{}：累计收包 {}，解码 {} 帧（{}x{}），丢弃不完整访问单元 {}，解码错误 {}，"
                  "缺 SPS/PPS {}",
                  stream.name, s.packets, s.frames_decoded, s.width, s.height,
                  s.incomplete_frames, s.decode_errors,
                  stream.missing_parameter_sets.load(std::memory_order_relaxed));
  }

  static std::string describe(const StereoStats& s) {
    return "收包 " + std::to_string(s.packets) + "，解码 " + std::to_string(s.frames_decoded) +
           " 帧（" + std::to_string(s.width) + "x" + std::to_string(s.height) +
           "），不完整访问单元 " + std::to_string(s.incomplete_frames) + "，解码错误 " +
           std::to_string(s.decode_errors);
  }
};

H2dStereoReceiver::H2dStereoReceiver(const StereoConfig& config)
    : impl_(std::make_unique<Impl>(config)) {}

H2dStereoReceiver::~H2dStereoReceiver() { stop(); }

bool H2dStereoReceiver::start() { return impl_->start(); }

void H2dStereoReceiver::stop() { impl_->stop(); }

bool H2dStereoReceiver::running() const { return impl_->running.load(); }

wbc::RgbImagePtr H2dStereoReceiver::latestLeft() const { return impl_->left.latestFrame(); }

wbc::RgbImagePtr H2dStereoReceiver::latestRight() const { return impl_->right.latestFrame(); }

StereoStats H2dStereoReceiver::leftStats() const { return impl_->left.stats(); }

StereoStats H2dStereoReceiver::rightStats() const { return impl_->right.stats(); }

}  // namespace wbc::video
