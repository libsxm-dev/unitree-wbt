#pragma once
// 图像服务拉流客户端：接收 image_server 通过 UDP 推送的 RGB 与深度视频流。
//
// 协议（image_server/include/udp_sender.h）：UDP 单向推流，默认端口 8823，
// 每个包 = 24 字节小端包头 + 不超过 1400 字节的数据：
//   frame_id(u64) total_packets(u32) packet_index(u32) payload_len(u32) image_id(u8)
//   encoding(u8) reserved(2)
// 一帧被拆成多个包，接收端按 frame_id 重组，收齐全部包才算完整帧。
//
// 线程模型：接收线程只做"收包 + 重组"，完整帧放入每路各自的最新帧槽位；
// 采集线程通过 latest() 取快照，不在接收线程里做解码或写盘。

#include <array>
#include <cstdint>
#include <memory>
#include <vector>

namespace wbc::record {

// 图像流编号。
enum class ImageId : uint8_t {
  HeadStereo = 0x01,  // 头部双目（左右并排的一幅 JPEG，1280x480）
  LeftRgb = 0x02,     // 左腕 RGB（JPEG）
  LeftDepth = 0x03,   // 左腕深度（服务端原始字节：zstd 压缩帧，或未压缩的 Z16）
  RightRgb = 0x04,    // 右腕 RGB（JPEG）
  RightDepth = 0x05,  // 右腕深度（服务端原始字节：zstd 压缩帧，或未压缩的 Z16）
  HeadRgb = 0x06,     // 头部 D435i RGB（JPEG，640x480）
  HeadDepth = 0x07,   // 头部 D435i 深度（服务端原始字节：zstd 压缩帧，或未压缩的 Z16）
};

constexpr int kImageStreamCount = 7;

// 一帧完整图像的原始数据。
struct ImageFrame {
  std::vector<uint8_t> data;
  // 发送端为该路维护的帧号（24 字节 UDP 包头里的 frame_id）。同一路内从 0 递增；
  // image_server 重启后会重新从 0 开始。录制时随图像一起写入，用于与相机侧原始帧对应。
  uint64_t frame_id = 0;
  int64_t receive_time_ns = 0;  // 收齐时的本机单调时钟
};

// 每一路的接收统计（用于 debug 级别日志）。
struct ImageStreamStats {
  uint64_t complete_frames = 0;    // 收齐的帧数
  uint64_t incomplete_frames = 0;  // 被打断的残帧数
  uint64_t missed_frames = 0;      // 整帧丢失的帧数
  uint64_t bad_packets = 0;        // 校验失败的包数
};

class ImageStreamReceiver {
 public:
  // 图像服务默认使用的 UDP 端口。
  static constexpr int kDefaultPort = 8823;

  // 端口参数仅用于测试；默认使用 8823。
  explicit ImageStreamReceiver(int port = kDefaultPort);

  // 超过该时间没有新帧时，latest() 返回 false。
  static constexpr int64_t kStaleTimeoutNs = 1'000'000'000;  // 1 s

  ~ImageStreamReceiver();
  ImageStreamReceiver(const ImageStreamReceiver&) = delete;
  ImageStreamReceiver& operator=(const ImageStreamReceiver&) = delete;

  // 绑定 UDP 端口并启动接收线程。失败返回 false。
  bool start();
  void stop();
  bool running() const;

  // 取某一路最近的一帧完整图像。流不存在、服务未启动或超时未更新时返回 false。
  // 该重载会深拷贝整帧数据（深度图约 614 KB/路）；采集线程请用 latestShared()。
  bool latest(ImageId id, ImageFrame& frame) const;

  // 取某一路最近一帧的只读快照：只复制指针，不拷贝图像数据。
  // 语义与 latest() 完全一致（超时未更新时返回 false），快照在所有引用释放前一直有效。
  bool latestShared(ImageId id, std::shared_ptr<const ImageFrame>& frame) const;

  ImageStreamStats stats(ImageId id) const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wbc::record
