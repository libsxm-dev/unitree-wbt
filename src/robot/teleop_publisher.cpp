// 职责：505 运控遥操作指令发布器。
//
// 向 rt/fsm/teleop/cmd 发送 std_msgs::msg::dds_::String_，内容是手工拼接的 JSON：
//   {"name":"<前缀><模式后缀>","frame_id":<从 0 递增>,"frame":[...]}
// 本文件同时负责发送前的校验（发送状态、frame 长度、有限数值、帧号上限）。

#include "robot/teleop_publisher.h"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <mutex>
#include <string>
#include <vector>

#include <unitree/idl/ros2/String_.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>

#include "common/logging.h"
#include "robot/dds.h"

namespace wbc::robot {
namespace {

constexpr const char* kLogTag = "robot";
constexpr int64_t kMaxFrameId = 2147483647;  // 协议规定的帧号上限
constexpr size_t kNumberBufferSize = 32;     // "%.9g" 最长约 20 字符
constexpr auto kWriteErrorLogInterval = std::chrono::seconds(1);

using StringMsg = std_msgs::msg::dds_::String_;

// name 后缀与 frame 长度。必须与 common/config.h 的 modeFrameSize() 保持一致。
struct ModeSpec {
  const char* suffix;
  size_t frame_size;
};
constexpr ModeSpec kModeSpecs[] = {
    {"_robot", 36},
    {"_smpl_stable", 72},
    {"_smpl_fast", 72},
    {"_arm_loco", 14},
};

// name 后缀规定的 frame 长度；后缀不合法时返回 0。
size_t frameSizeForName(const std::string& name) {
  for (const ModeSpec& spec : kModeSpecs) {
    const std::string suffix = spec.suffix;
    if (name.size() >= suffix.size() &&
        name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0) {
      return spec.frame_size;
    }
  }
  return 0;
}

bool allFinite(const std::vector<double>& frame) {
  for (const double value : frame) {
    if (!std::isfinite(value)) {
      return false;
    }
  }
  return true;
}

// 把文本转义成合法的 JSON 字符串内容（不含首尾引号）。
void appendJsonEscaped(std::string& out, const std::string& text) {
  for (const char c : text) {
    if (c == '"' || c == '\\') {
      out += '\\';
      out += c;
    } else if (static_cast<unsigned char>(c) < 0x20) {
      char buffer[8] = {};
      std::snprintf(buffer, sizeof(buffer), "\\u%04x", static_cast<unsigned char>(c));
      out += buffer;
    } else {
      out += c;
    }
  }
}

// 拼接一帧 JSON。数值用 "%.9g" 输出：有限数值一定得到合法的 JSON 数字。
// 依赖进程使用默认的 C 数值区域设置（小数点为 '.'）。
std::string buildJson(const std::string& name, int64_t frame_id,
                      const std::vector<double>& frame) {
  std::string json;
  json.reserve(64 + name.size() + frame.size() * 16);
  json += "{\"name\":\"";
  appendJsonEscaped(json, name);
  json += "\",\"frame_id\":";
  json += std::to_string(frame_id);
  json += ",\"frame\":[";
  char buffer[kNumberBufferSize] = {};
  for (size_t i = 0; i < frame.size(); ++i) {
    if (i > 0) {
      json += ',';
    }
    std::snprintf(buffer, sizeof(buffer), "%.9g", frame[i]);
    json += buffer;
  }
  json += "]}";
  return json;
}

}  // namespace

struct TeleopPublisher::Impl {
  std::mutex mutex;  // 保护以下全部状态；发送也在锁内完成，保证帧号与发送顺序一致
  unitree::robot::ChannelPublisher<StringMsg> publisher;
  bool channel_ready = false;
  bool active = false;
  std::string name;
  size_t frame_size = 0;
  int64_t frame_id = 0;

  // 发送失败日志的限频状态（发送是 50 Hz 的高频操作）。
  std::chrono::steady_clock::time_point last_write_error_log{};
  int64_t suppressed_write_errors = 0;

  Impl() : publisher(kTopicTeleopCmd) {}

  void open() {
    if (!isDdsInitialized()) {
      WBC_LOG_ERROR(kLogTag, "DDS 未初始化，遥操作指令发布器未创建（请先调用 initializeDds）");
      return;
    }
    try {
      publisher.InitChannel();
      channel_ready = true;
      WBC_LOG_INFO(kLogTag, "已创建发布通道 {}", kTopicTeleopCmd);
    } catch (const std::exception& e) {
      WBC_LOG_ERROR(kLogTag, "创建发布通道 {} 失败: {}", kTopicTeleopCmd, e.what());
    }
  }

  void logWriteFailure() {
    const auto now = std::chrono::steady_clock::now();
    if (last_write_error_log != std::chrono::steady_clock::time_point{} &&
        now - last_write_error_log < kWriteErrorLogInterval) {
      ++suppressed_write_errors;
      return;
    }
    WBC_LOG_ERROR(kLogTag, "发送遥操作指令失败（name={}，期间另有 {} 次失败未记录）", name,
                  suppressed_write_errors);
    last_write_error_log = now;
    suppressed_write_errors = 0;
  }
};

TeleopPublisher::TeleopPublisher() : impl_(std::make_unique<Impl>()) { impl_->open(); }

TeleopPublisher::~TeleopPublisher() = default;

bool TeleopPublisher::startStream(const std::string& name) {
  Impl& s = *impl_;
  std::lock_guard<std::mutex> lock(s.mutex);
  const size_t frame_size = frameSizeForName(name);
  if (frame_size == 0) {
    WBC_LOG_WARN(kLogTag, "startStream 拒绝非法 name: \"{}\"（后缀必须是 _robot / _smpl_stable "
                          "/ _smpl_fast / _arm_loco）",
                 name);
    return false;
  }
  if (!s.channel_ready) {
    WBC_LOG_ERROR(kLogTag, "发布通道不可用，无法开始发送 {}", name);
    return false;
  }
  // 协议要求每次发送使用新的 name，因此这里总是切到新 name 并把帧号归零。
  s.name = name;
  s.frame_size = frame_size;
  s.frame_id = 0;
  s.active = true;
  WBC_LOG_INFO(kLogTag, "开始发送遥操作指令：name={}，frame 长度 {}", name, frame_size);
  return true;
}

bool TeleopPublisher::startStreamWithSize(const std::string& name, size_t frame_size) {
  Impl& s = *impl_;
  std::lock_guard<std::mutex> lock(s.mutex);
  if (frame_size == 0) {
    return false;
  }
  if (!s.channel_ready) {
    WBC_LOG_ERROR(kLogTag, "发布通道不可用，无法开始发送 {}", name);
    return false;
  }
  s.name = name;
  s.frame_size = frame_size;
  s.frame_id = 0;
  s.active = true;
  WBC_LOG_INFO(kLogTag, "开始发送遥操作指令：name={}，frame 长度 {}", name, frame_size);
  return true;
}

void TeleopPublisher::stopStream() {
  Impl& s = *impl_;
  std::lock_guard<std::mutex> lock(s.mutex);
  if (!s.active) {
    return;
  }
  s.active = false;
  WBC_LOG_INFO(kLogTag, "停止发送遥操作指令：name={}，已发送 {} 帧", s.name, s.frame_id);
}

bool TeleopPublisher::active() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->active;
}

std::string TeleopPublisher::name() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->name;
}

int64_t TeleopPublisher::frameId() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->frame_id;
}

bool TeleopPublisher::publish(const std::vector<double>& frame) {
  Impl& s = *impl_;
  std::lock_guard<std::mutex> lock(s.mutex);
  if (!s.active) {
    WBC_LOG_DEBUG(kLogTag, "未处于发送状态，丢弃本帧");
    return false;
  }
  if (frame.size() != s.frame_size) {
    WBC_LOG_DEBUG(kLogTag, "frame 长度 {} 与 name={} 要求的 {} 不符，丢弃本帧", frame.size(),
                  s.name, s.frame_size);
    return false;
  }
  if (!allFinite(frame)) {
    WBC_LOG_DEBUG(kLogTag, "frame 含 NaN 或 Inf，丢弃本帧（name={}）", s.name);
    return false;
  }
  if (s.frame_id > kMaxFrameId) {
    WBC_LOG_DEBUG(kLogTag, "帧号 {} 已超过上限 {}，丢弃本帧（name={}）", s.frame_id, kMaxFrameId,
                  s.name);
    return false;
  }

  StringMsg msg;
  msg.data(buildJson(s.name, s.frame_id, frame));
  if (!s.publisher.Write(msg)) {
    s.logWriteFailure();
    return false;
  }
  ++s.frame_id;
  return true;
}

}  // namespace wbc::robot
