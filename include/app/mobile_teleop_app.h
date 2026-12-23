#pragma once
// G1D / H2D 遥操作主程序：手臂（H2D 还有头部）关节的 GMR 重定向与 lowcmd 下发、
// 底盘 / 升降立柱 / 腰部俯仰，H2D 另加头部双目视频流。
//
// 线程结构：
//   - VR 服务线程        ：接收 XRoboToolkit 数据；
//   - 手臂控制线程        ：250 Hz 向 rt/lowcmd 下发手臂（H2D 还有头部）指令；
//   - 底盘 / 立柱线程     ：30 Hz 下发底盘速度与立柱指令；腰部俯仰 200 Hz（--use_waist）；
//   - 图像转换线程        ：把图像服务的 JPEG（H2D 头部为 RTP/H.264 双目流）解码成 RGB 最新帧；
//   - 采集采样 / 写盘线程  ：按 30 Hz 采样，写成 unitree 格式数据集；
//   - HTTP 接口线程       ：独立响应接口请求，不阻塞主循环；
//   - 主循环（run）       ：50 Hz，完成按键、GMR 重定向、摇杆映射、末端控制与帧提交。
//
// 与全身遥操作（TeleopApp）的区别：
//   - 没有运控，只有调试模式：不读 rt/sportmodestate，不存在 FSM，不切换运控模式，
//     X 键与 HTTP 的 switch_fsm / get_fsm 不可用；
//   - 手臂关节由全身动捕经 GMR 解算后经 lowcmd 直接控制（不使用手柄 / 手部位姿）；
//     左手 grip 不切换任何模式；
//   - 摇杆：左摇杆前后 = 底盘前进 / 后退，左摇杆左右 = 底盘旋转，
//           右摇杆前后 = 立柱升降，右摇杆左右 = 腰部俯仰（仅 --use_waist）。
// 按键与全身遥操作一致：Y 开始 / 结束录制，A 删除上一条 episode，B 暂停 / 恢复。

#include <memory>

#include "common/config.h"

namespace wbc::app {

class MobileTeleopApp {
 public:
  // config.robot 必须是 G1D 或 H2D。
  explicit MobileTeleopApp(const AppConfig& config);
  ~MobileTeleopApp();
  MobileTeleopApp(const MobileTeleopApp&) = delete;
  MobileTeleopApp& operator=(const MobileTeleopApp&) = delete;

  // 初始化 DDS、创建各模块并启动工作线程。失败返回 false 并已记录错误日志。
  bool start();

  // 运行 50 Hz 主循环，直到 requestStop() 被调用（Ctrl+C 会触发）。
  void run();

  // 请求退出主循环（线程安全）。
  void requestStop();

  // 请求强制收尾（线程安全）：shutdown() 里剩余的等待立即结束。第二个 Ctrl+C 会触发。
  void requestAbort();

  // 有序收尾：底盘与立柱立即归零 → 停止 HTTP 接口 → 手臂回到启动姿态 → 腰部俯仰抬回 0 →
  // 末端下发 801 预设 → 保存录制 → 停止各工作线程。可重复调用；析构时会自动调用。
  void shutdown();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wbc::app
