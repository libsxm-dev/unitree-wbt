// 职责：H2D 视频相关机器人服务的开关（video_hub / stereo_patch_pc1），
// 以及 PC1 上推流服务接收端 IP 的配置。
//
// 服务开关走 DDS：unitree RobotStateClient::ServiceSwitch(name, swit, status)，
// swit 1 = 打开、0 = 关闭，返回的 status 0 = 已打开、1 = 已关闭。
// 接收端 IP 走 HTTP：GET http://192.168.123.161:9080/ 读当前值，
// GET /set?ip=<本机 IP> 写入。所有方法都不抛异常，失败时记日志并返回 false。

#include "video/video_service_switcher.h"

#include <arpa/inet.h>

#include <cstddef>
#include <cstdint>
#include <exception>
#include <string>

#include <httplib.h>
#include <unitree/robot/b2/robot_state/robot_state_client.hpp>

#include "common/logging.h"
#include "robot/dds.h"

namespace wbc::video {
namespace {

// 本模块日志的模块标签（WBC_LOG_* 的第一个参数）。
constexpr const char* kLogTag = "video";

// 机器人上的服务名。
constexpr const char* kVideoHubService = "video_hub";
constexpr const char* kStereoPatchService = "stereo_patch_pc1";

// ServiceSwitch 的 swit 取值。
constexpr int32_t kSwitchEnable = 1;
constexpr int32_t kSwitchDisable = 0;

// ServiceSwitch 返回的 status 取值。
constexpr int32_t kStatusEnabled = 0;
constexpr int32_t kStatusDisabled = 1;

// PC1 上配置页面的地址（固定 IP，端口 9080）。
constexpr const char* kConfigHost = "192.168.123.161";
constexpr int kConfigPort = 9080;
constexpr int kHttpTimeoutSeconds = 3;
// 构造时传入的超时不是正数时使用的默认值（秒）。
constexpr double kDefaultTimeoutSeconds = 10.0;

// 严格的点分十进制 IPv4：四段、每段 1~3 位十进制数字、值不超过 255、不允许前导零。
// 其它写法（带端口、带空格、十六进制、缩写形式）一律拒绝。
bool isDottedQuadIpv4(const std::string& text) {
  size_t begin = 0;
  for (int part = 0; part < 4; ++part) {
    size_t end = text.find('.', begin);
    const bool last = (part == 3);
    if (last != (end == std::string::npos)) {
      return false;
    }
    if (last) {
      end = text.size();
    }
    const size_t length = end - begin;
    if (length == 0 || length > 3) {
      return false;
    }
    if (text[begin] == '0' && length > 1) {
      return false;
    }
    int value = 0;
    for (size_t i = begin; i < end; ++i) {
      const char c = text[i];
      if (c < '0' || c > '9') {
        return false;
      }
      value = value * 10 + (c - '0');
    }
    if (value > 255) {
      return false;
    }
    begin = end + 1;
  }
  // 再让系统库确认一遍。
  in_addr addr{};
  return ::inet_pton(AF_INET, text.c_str(), &addr) == 1;
}

// 从配置页面的 HTML 里取出 <input id="ip"> 的当前值。
// 找不到 id="ip"、找不到 value 属性或取不到值时返回 false。
bool parseCurrentIp(const std::string& html, std::string& ip) {
  size_t id_pos = html.find("id=\"ip\"");
  if (id_pos == std::string::npos) {
    id_pos = html.find("id='ip'");
  }
  if (id_pos == std::string::npos) {
    return false;
  }
  // 只在这个 <input> 标签内部找 value 属性（它在 id 之前或之后都有可能）。
  const size_t tag_begin = html.rfind('<', id_pos);
  const size_t tag_end = html.find('>', id_pos);
  if (tag_begin == std::string::npos || tag_end == std::string::npos) {
    return false;
  }
  const size_t value_pos = html.find("value=", tag_begin);
  if (value_pos == std::string::npos || value_pos > tag_end) {
    return false;
  }
  const size_t quote_begin = value_pos + 6;
  if (quote_begin >= tag_end) {
    return false;
  }
  const char quote = html[quote_begin];
  if (quote != '"' && quote != '\'') {
    return false;
  }
  const size_t quote_end = html.find(quote, quote_begin + 1);
  if (quote_end == std::string::npos || quote_end > tag_end) {
    return false;
  }
  ip = html.substr(quote_begin + 1, quote_end - quote_begin - 1);
  return true;
}

}  // namespace

VideoServiceSwitcher::VideoServiceSwitcher(double timeout_seconds)
    : timeout_seconds_(timeout_seconds > 0.0 ? timeout_seconds : kDefaultTimeoutSeconds) {
  if (!(timeout_seconds > 0.0)) {
    WBC_LOG_WARN(kLogTag, "服务开关超时 {} 秒非法，改用默认的 {} 秒", timeout_seconds,
                 kDefaultTimeoutSeconds);
  }
}

namespace {

// 开关一个机器人服务；expected_status 是调用成功后服务应处的状态。
// 只有调用返回 0 且服务状态符合预期时才返回 true。
bool switchService(const char* name, int32_t swit, int32_t expected_status,
                          double timeout_seconds) {
  const char* action = (swit == kSwitchEnable) ? "打开" : "关闭";
  if (!wbc::robot::isDdsInitialized()) {
    WBC_LOG_ERROR(kLogTag, "{}服务 {} 失败：DDS 尚未初始化（需先调用 initializeDds()）", action,
                  name);
    return false;
  }
  try {
    unitree::robot::b2::RobotStateClient client;
    client.SetTimeout(static_cast<float>(timeout_seconds));
    client.Init();
    int32_t status = -1;
    const int32_t ret = client.ServiceSwitch(name, swit, status);
    if (ret != 0) {
      WBC_LOG_ERROR(kLogTag, "{}服务 {} 失败：ServiceSwitch 返回错误码 {}（状态 {}）", action, name,
                    ret, status);
      return false;
    }
    if (status != expected_status) {
      WBC_LOG_ERROR(kLogTag, "{}服务 {} 后状态不符合预期：期望 {}，实际 {}", action, name,
                    expected_status, status);
      return false;
    }
    WBC_LOG_INFO(kLogTag, "已{}服务 {}（状态 {}）", action, name, status);
    return true;
  } catch (const std::exception& e) {
    WBC_LOG_ERROR(kLogTag, "{}服务 {} 时异常: {}", action, name, e.what());
    return false;
  } catch (...) {
    WBC_LOG_ERROR(kLogTag, "{}服务 {} 时异常（未知异常）", action, name);
    return false;
  }
}

}  // namespace

bool VideoServiceSwitcher::disableVideoHub() {
  return switchService(kVideoHubService, kSwitchDisable, kStatusDisabled, timeout_seconds_);
}

bool VideoServiceSwitcher::enableStereoPatch() {
  return switchService(kStereoPatchService, kSwitchEnable, kStatusEnabled, timeout_seconds_);
}

bool VideoServiceSwitcher::disableStereoPatch() {
  return switchService(kStereoPatchService, kSwitchDisable, kStatusDisabled, timeout_seconds_);
}

bool VideoServiceSwitcher::setReceiverIp(const std::string& host_ip) {
  return setReceiverIp(host_ip, nullptr);
}

bool VideoServiceSwitcher::setReceiverIp(const std::string& host_ip, bool* changed) {
  if (changed != nullptr) {
    *changed = false;
  }
  if (!isDottedQuadIpv4(host_ip)) {
    WBC_LOG_ERROR(kLogTag, "接收端 IP \"{}\" 不是合法的点分十进制 IPv4，未发送任何请求", host_ip);
    return false;
  }
  try {
    // 3 秒超时：PC1 不在线时不至于长时间卡住调用方。
    httplib::Client client(kConfigHost, kConfigPort);
    client.set_connection_timeout(kHttpTimeoutSeconds, 0);
    client.set_read_timeout(kHttpTimeoutSeconds, 0);
    client.set_write_timeout(kHttpTimeoutSeconds, 0);

    // 先读当前值：已经是目标 IP 就不再发送设置请求。
    std::string current;
    bool have_current = false;
    if (auto res = client.Get("/")) {
      if (res->status == 200) {
        have_current = parseCurrentIp(res->body, current);
        if (!have_current) {
          WBC_LOG_WARN(kLogTag, "无法从 {}:{}/ 的页面里解析出 <input id=\"ip\"> 的当前值，继续设置",
                       kConfigHost, kConfigPort);
        }
      } else {
        WBC_LOG_WARN(kLogTag, "读取 {}:{}/ 失败：HTTP {}，继续设置", kConfigHost, kConfigPort,
                     res->status);
      }
    } else {
      WBC_LOG_WARN(kLogTag, "读取 {}:{}/ 失败：{}，继续设置", kConfigHost, kConfigPort,
                   httplib::to_string(res.error()));
    }
    if (have_current && current == host_ip) {
      WBC_LOG_INFO(kLogTag, "PC1 推流接收端 IP 已经是 {}，无需修改", host_ip);
      return true;
    }
    if (changed != nullptr) {
      *changed = true;
    }
    if (have_current) {
      WBC_LOG_INFO(kLogTag, "PC1 推流接收端 IP 当前为 {}，改为 {}", current, host_ip);
    }

    const httplib::Result res = client.Get("/set?ip=" + host_ip);
    if (!res) {
      WBC_LOG_ERROR(kLogTag, "设置 PC1 推流接收端 IP 为 {} 失败：{}", host_ip,
                    httplib::to_string(res.error()));
      return false;
    }
    if (res->status != 200) {
      WBC_LOG_ERROR(kLogTag, "设置 PC1 推流接收端 IP 为 {} 失败：HTTP {}", host_ip, res->status);
      return false;
    }
    WBC_LOG_INFO(kLogTag, "已把 PC1 推流接收端 IP 设为 {}；重启 {} 服务后生效", host_ip,
                 kStereoPatchService);
    return true;
  } catch (const std::exception& e) {
    WBC_LOG_ERROR(kLogTag, "设置 PC1 推流接收端 IP 为 {} 时异常: {}", host_ip, e.what());
    return false;
  } catch (...) {
    WBC_LOG_ERROR(kLogTag, "设置 PC1 推流接收端 IP 为 {} 时异常（未知异常）", host_ip);
    return false;
  }
}

}  // namespace wbc::video
