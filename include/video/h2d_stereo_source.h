#pragma once
// 按 H2D 的方法启动头部双目相机接收（wbc 的 head_cam_source = internal 与 h2d 模式共用）。

#include <memory>
#include <string>

namespace wbc::video {

class H2dStereoReceiver;

// H2D 的头部双目画面不是由 image_server 推送，而是由机器人上的 stereo_patch_pc1 服务
// 以 RTP/H.264 单播推到接收端。startH2dStereo() 依次完成：
//   1. 在 5004 / 5006 端口启动左、右目的接收与解码（绑定失败时直接返回，不改动机器人上的服务）；
//   2. 关闭 video_hub 服务（它与 stereo_patch_pc1 冲突）；
//   3. 把 PC1（192.168.123.161:9080）上的推流接收端 IP 设为 interface_name 网卡的本机地址；
//   4. 打开 stereo_patch_pc1（接收端 IP 变了则先关闭再打开，即重启）。
// switch_services 为 false 时跳过 2-4，只做 1（没有机器人的离线测试）。
// 服务开关失败只记日志（头部图像可能缺失）；接收器启动失败时返回空指针。
// 机器人上的这些服务在程序退出时不会恢复（与 h2d 模式一致）。
// 必须在 wbc::robot::initializeDds() 之后调用（服务开关走 DDS）。
std::unique_ptr<H2dStereoReceiver> startH2dStereo(const std::string& interface_name,
                                                  bool switch_services);

}  // namespace wbc::video
