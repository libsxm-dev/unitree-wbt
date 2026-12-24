#pragma once
// 遥操作主程序：把 VR 输入、重定向、运控指令、末端控制与数据采集串联起来。
//
// 线程结构：
//   - VR 服务线程        ：接收 XRoboToolkit 数据；
//   - 运控指令线程        ：异步执行 SetFsmId 与 50 Hz 的速度指令；
//   - TTS 线程           ：异步播报语音提示；
//   - 图像接收线程        ：接收并重组 image_server 的视频流；
//   - 头部双目线程        ：仅 head_cam_source = internal：H2dStereoReceiver 的两路 RTP/H.264
//                           解码线程，以及把左右眼合成一幅 1280×480 JPEG 的线程；
//   - 采集写盘线程        ：把帧写入 MCAP；
//   - HTTP 接口线程       ：监听 8085 端口并响应 API.md 定义的接口请求，不阻塞主循环；
//   - 主循环（run）       ：50 Hz，完成按键处理、重定向、指令下发与帧提交。

#include <memory>

#include "common/config.h"

namespace wbc::app {

class TeleopApp {
 public:
  explicit TeleopApp(const AppConfig& config);
  ~TeleopApp();
  TeleopApp(const TeleopApp&) = delete;
  TeleopApp& operator=(const TeleopApp&) = delete;

  // 初始化 DDS、启动各工作线程。失败返回 false 并已记录错误日志。
  bool start();

  // 运行 50 Hz 主循环，直到 requestStop() 被调用（Ctrl+C 会触发）。
  void run();

  // 请求退出主循环（线程安全）。
  void requestStop();

  // 请求强制收尾（线程安全）：shutdown() 里剩余的等待（运控状态轮询、episode 保存、
  // 语音排空）立即结束，不再等满超时。第二个 Ctrl+C 会触发。停止各工作线程本身的
  // 阻塞调用（运控 / 语音客户端）不受影响。
  void requestAbort();

  // 有序收尾：清零速度、停止遥操作发送流、机器人处于全身遥操作时请求切回走跑运控并等待
  // 真实状态变化、末端下发走跑运控预设、保存录制、停止各工作线程。
  // 可重复调用；析构时会自动调用。程序正常退出时由 main 显式调用，
  // 之后不析构本对象（原因见 main.cpp）。
  void shutdown();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wbc::app
