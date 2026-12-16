// 职责：DDS 初始化。
//
// 所有订阅、发布与客户端都依赖 ChannelFactory，必须在构造本模块的任何对象之前
// 调用 initializeDds()。本文件同时提供"是否已初始化"的查询，供各对象构造时自检。

#include "robot/dds.h"

#include <exception>
#include <mutex>
#include <stdexcept>
#include <string>

#include <ifaddrs.h>

#include <unitree/robot/channel/channel_factory.hpp>

#include "common/logging.h"

namespace wbc::robot {
namespace {

constexpr const char* kLogTag = "robot";

std::mutex g_init_mutex;
bool g_initialized = false;

// 网卡名是否存在于本机。取不到网卡列表时返回 true，不拦截 SDK 的默认行为。
bool interfaceExists(const std::string& name) {
  ifaddrs* list = nullptr;
  if (getifaddrs(&list) != 0 || list == nullptr) {
    return true;
  }
  bool found = false;
  for (const ifaddrs* item = list; item != nullptr; item = item->ifa_next) {
    if (item->ifa_name != nullptr && name == item->ifa_name) {
      found = true;
      break;
    }
  }
  freeifaddrs(list);
  return found;
}

std::runtime_error initError(const std::string& network_interface, const std::string& reason) {
  return std::runtime_error("DDS 初始化失败（网卡 \"" + network_interface + "\"）：" + reason);
}

}  // namespace

bool isDdsInitialized() {
  std::lock_guard<std::mutex> lock(g_init_mutex);
  return g_initialized;
}

void initializeDds(const std::string& network_interface) {
  std::lock_guard<std::mutex> lock(g_init_mutex);
  if (g_initialized) {
    WBC_LOG_WARN(kLogTag, "DDS 已初始化，忽略重复的 initializeDds({})", network_interface);
    return;
  }

  // 网卡名写错时 SDK 不会报错，而是悄悄改用其它网卡；这里提前拦下，
  // 避免连到错误的网络（例如把数据发给另一台机器人）。
  if (!network_interface.empty() && !interfaceExists(network_interface)) {
    throw initError(network_interface, "网卡不存在");
  }

  try {
    unitree::robot::ChannelFactory::Instance()->Init(kDdsDomain, network_interface);
  } catch (const std::exception& e) {
    throw initError(network_interface, e.what());
  } catch (...) {
    throw initError(network_interface, "未知异常");
  }

  g_initialized = true;
  WBC_LOG_INFO(kLogTag, "DDS 初始化完成：域号 {}，网卡 {}，话题 {}", kDdsDomain,
               network_interface.empty() ? "(由 SDK 选择)" : network_interface, kTopicTeleopCmd);
}

}  // namespace wbc::robot
