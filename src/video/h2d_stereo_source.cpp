// 职责：按 H2D 的方法启动头部双目相机接收（服务开关 + RTP/H.264 接收）。

#include "video/h2d_stereo_source.h"

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <netinet/in.h>
#include <sys/socket.h>

#include <string>

#include "common/logging.h"
#include "video/h2d_stereo_receiver.h"
#include "video/video_service_switcher.h"

namespace wbc::video {
namespace {

constexpr const char* kLogTag = "video";

// 网卡名对应的 IPv4 地址；找不到时返回空串。
std::string interfaceIpv4(const std::string& name) {
  ifaddrs* list = nullptr;
  std::string ip;
  if (::getifaddrs(&list) == 0) {
    for (const ifaddrs* it = list; it != nullptr; it = it->ifa_next) {
      if (it->ifa_addr == nullptr || it->ifa_addr->sa_family != AF_INET || name != it->ifa_name) {
        continue;
      }
      char buffer[INET_ADDRSTRLEN] = {};
      const auto* address = reinterpret_cast<const sockaddr_in*>(it->ifa_addr);
      if (::inet_ntop(AF_INET, &address->sin_addr, buffer, sizeof(buffer)) != nullptr) {
        ip = buffer;
      }
      break;
    }
    ::freeifaddrs(list);
  }
  return ip;
}

}  // namespace

std::unique_ptr<H2dStereoReceiver> startH2dStereo(const std::string& interface_name,
                                                  bool switch_services) {
  // 先绑定端口、启动接收：起不来（端口被占用、没有 FFmpeg 等）就直接返回，
  // 不为一次收不到的画面去改动机器人上的服务。
  auto stereo = std::make_unique<H2dStereoReceiver>(StereoConfig{});
  if (!stereo->start()) {
    WBC_LOG_WARN(kLogTag, "H2D 头部双目视频流接收未启动，头部图像将缺失");
    return nullptr;
  }

  if (switch_services) {
    VideoServiceSwitcher switcher;
    if (!switcher.disableVideoHub()) {
      WBC_LOG_WARN(kLogTag, "关闭 video_hub 服务失败，头部双目推流可能受影响");
    }
    const std::string ip = interfaceIpv4(interface_name);
    bool changed = false;
    if (ip.empty()) {
      WBC_LOG_WARN(kLogTag, "找不到网卡 {} 的 IPv4 地址，跳过推流接收端 IP 的配置", interface_name);
    } else if (!switcher.setReceiverIp(ip, &changed)) {
      WBC_LOG_WARN(kLogTag, "把推流接收端 IP 设为 {} 失败", ip);
    }
    if (changed && !switcher.disableStereoPatch()) {
      WBC_LOG_WARN(kLogTag, "重启 stereo_patch_pc1 前关闭服务失败");
    }
    if (!switcher.enableStereoPatch()) {
      WBC_LOG_WARN(kLogTag, "打开 stereo_patch_pc1 服务失败，头部双目图像将缺失");
    }
  }
  return stereo;
}

}  // namespace wbc::video
