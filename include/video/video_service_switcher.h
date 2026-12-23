#pragma once
// H2D 视频相关机器人服务的开关，以及推流接收端 IP 的配置。
//
// 要让 H2D 的头部双目画面推到本机，需要：
//   1. 关闭 video_hub 服务（它与 stereo_patch_pc1 冲突）；
//   2. 打开 stereo_patch_pc1 服务；
//   3. 把 PC1（192.168.123.161:9080）上的接收端 IP 设为本机 IP，然后重启该服务。
//
// 本类的所有方法都不会抛异常：DDS 未初始化、客户端调用失败或 HTTP 请求失败时
// 记日志并返回 false。服务开关通过 DDS（unitree RobotStateClient）完成，因此必须在
// wbc::robot::initializeDds() 之后调用；setReceiverIp() 只走 HTTP，不依赖 DDS。

#include <string>

namespace wbc::video {

class VideoServiceSwitcher {
 public:
  // timeout_seconds：服务开关的 DDS 调用超时（秒）。
  explicit VideoServiceSwitcher(double timeout_seconds = 10.0);

  // 关闭 video_hub。调用成功且服务状态为"已关闭"时返回 true。
  bool disableVideoHub();

  // 打开 stereo_patch_pc1。调用成功且服务状态为"已打开"时返回 true。
  bool enableStereoPatch();

  // 关闭 stereo_patch_pc1。调用成功且服务状态为"已关闭"时返回 true。
  // 修改接收端 IP 后配合 enableStereoPatch() 重启该服务。
  bool disableStereoPatch();

  // 把 PC1 上推流服务的接收端 IP 设为 host_ip（点分十进制 IPv4）。
  // 先读取当前值（GET http://192.168.123.161:9080/）：已经相同则不发送设置请求并返回 true；
  // 否则发送 GET /set?ip=<host_ip>，请求成功返回 true。
  // host_ip 不是合法的 IPv4 时直接返回 false，不发送任何请求。
  // 注意：修改后需要重启 stereo_patch_pc1 服务才会生效。
  bool setReceiverIp(const std::string& host_ip);

  // 同 setReceiverIp(host_ip)。changed 非空时，*changed 表示是否实际发送了设置请求
  // （即接收端 IP 发生了变化，需要重启 stereo_patch_pc1 才会生效）。
  bool setReceiverIp(const std::string& host_ip, bool* changed);

 private:
  double timeout_seconds_;
};

}  // namespace wbc::video
