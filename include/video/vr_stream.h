#pragma once
// 向 VR 头显推送头部双目视频流。
//
// 协议与 image_server 的头部双目 UDP 推流完全一致（VR 端的 UnitreeDataCollector 按这个协议收流）：
//   每个 UDP 包 = 24 字节小端包头 + 不超过 1400 字节的 JPEG 数据，发到头显的 8823 端口；
//   包头 = frame_id(u64) total_packets(u32) packet_index(u32) payload_len(u32)
//          image_id(u8) encoding(u8) reserved(2)；
//   image_id 固定为 0x01（头部双目），encoding 为 0，保留字节为 0；
//   除最后一包外，每包的数据长度正好是 1400 字节。
//
// 头显被动监听这个端口，不需要发任何请求：头显连上遥操链路（TCP 63901）后，程序就向它的 IP
// 单播推流；头显断开后停止。头显上按右手手柄的 grip 键切换画面显示，与推流无关。
//
// 线程模型：一个推流线程。帧来源在推流线程里被调用，必须是线程安全的。

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace wbc::video {

class VrStreamPusher {
 public:
  // image_server 的头部双目 UDP 端口。
  static constexpr int kDefaultPort = 8823;
  // 包头长度与单个包的最大数据长度（字节）。
  static constexpr size_t kHeaderSize = 24;
  static constexpr size_t kMaxPayload = 1400;
  // 头部双目流的 image_id。
  static constexpr uint8_t kHeadStereoImageId = 0x01;
  // 单帧 JPEG 的大小上限（8 MB）：与头显接收端的内存保护一致，超过的头显会整帧丢弃。
  static constexpr size_t kMaxFrameBytes = 8u * 1024u * 1024u;

  // 帧来源：把最近一帧新出现的头部双目 JPEG（左右并排的一幅）写进 jpeg；没有新帧时返回 false。
  // 不应抛异常（抛了会被记日志并当作没有帧）。
  using FrameProvider = std::function<bool(std::vector<uint8_t>& jpeg)>;

  // port 仅用于测试；默认 8823。
  explicit VrStreamPusher(FrameProvider provider, int port = kDefaultPort);
  ~VrStreamPusher();
  VrStreamPusher(const VrStreamPusher&) = delete;
  VrStreamPusher& operator=(const VrStreamPusher&) = delete;

  // 启动推流线程。端口非法时返回 false。重复调用返回 true。
  bool start();

  // 停止推流线程并等它退出。可在任意线程调用。
  void stop();

  // 设置推流目标（头显的 IP）；空字符串表示没有头显，推流线程等待。可在任意线程调用，立即返回。
  void setTarget(const std::string& ip);

  bool running() const;

  // 当前是否有推流目标。
  bool hasTarget() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wbc::video
