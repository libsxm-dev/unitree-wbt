#pragma once
// H2D 头部双目相机的 RTP/H.264 接收与解码。
//
// H2D 的头部双目画面不是由本工程的 image_server 推送，而是由机器人上的
// "Stereo patch PC1" 服务以 RTP/H.264 单播推到接收端：
//   - 5004 端口：左目 RGB，544x448 @ 10 fps
//   - 5006 端口：右目 RGB，544x448 @ 10 fps
//
// 线程结构：每路流一个接收/解码线程（两个端口各一个）。线程内依次完成
// 收包（poll + recvfrom）、RTP 解析（RFC 3550）、H.264 重组（RFC 6184）、
// 解码（libavcodec）与 YUV→RGB 转换（libswscale），解码出的图像以
// wbc::RgbImagePtr 放进该路的"最新帧槽"。调用方线程通过 latestLeft() /
// latestRight() 取最新一帧（只复制指针，不在锁内拷贝像素）。
// 线程之间只通过帧槽指针和原子统计量交互；stop() 置位后线程在一次 poll
// 超时（50 ms）内退出。

#include <cstdint>
#include <memory>

#include "common/rgb_image.h"

namespace wbc::video {

// 接收参数。
struct StereoConfig {
  int left_port = 5004;
  int right_port = 5006;
  // 内核接收缓冲区（SO_RCVBUF）。内核会把它翻倍，并受 rmem_max 限制；
  // 设置失败只记日志，不影响启动。
  int receive_buffer_bytes = 4 * 1024 * 1024;
};

// 单路流的运行统计。
struct StereoStats {
  uint64_t packets = 0;            // 收到的 UDP 数据报数（含格式错误的）
  uint64_t frames_decoded = 0;     // 成功解码并转成 RGB 的帧数
  uint64_t decode_errors = 0;      // 解码或色彩转换失败的次数
  uint64_t incomplete_frames = 0;  // 因丢包等原因被丢弃的访问单元数
  int width = 0;                   // 最近一帧的宽（尚无帧时为 0）
  int height = 0;                  // 最近一帧的高（尚无帧时为 0）
};

class H2dStereoReceiver {
 public:
  explicit H2dStereoReceiver(const StereoConfig& config);
  ~H2dStereoReceiver();  // stop()
  H2dStereoReceiver(const H2dStereoReceiver&) = delete;
  H2dStereoReceiver& operator=(const H2dStereoReceiver&) = delete;

  // 绑定两个端口并启动两个接收/解码线程。
  // 编译时没有 FFmpeg、端口非法、绑定失败或解码器初始化失败时返回 false 并记日志。
  // 已经在运行时返回 true。
  bool start();

  // 停止接收并回收线程。幂等；未启动时什么也不做。
  void stop();

  bool running() const;

  // 最新一帧；尚无帧时为空指针。
  wbc::RgbImagePtr latestLeft() const;
  wbc::RgbImagePtr latestRight() const;

  StereoStats leftStats() const;
  StereoStats rightStats() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wbc::video
