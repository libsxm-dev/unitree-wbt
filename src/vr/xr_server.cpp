// XRoboToolkit PC 端服务实现：设备状态 JSON 解析、TCP 接收与 UDP 单播设备发现。
//
// 角色分工：头显是 TCP 客户端，主动连入本程序的 tcp_port；本程序另起一个 UDP
// 设备发现线程，向 discovery_port_ 网卡所在网段的每个主机地址轮流单播本机 IP，供头显发现。
// 头显的网卡驱动收不到广播，所以不用广播；连接成功后停止单播。
//
// 线程模型：
//   - 网络线程：poll 同时监听监听套接字与当前头显连接；新连接到来时先关闭旧连接。
//   - 设备发现线程：启动后立即开始向网段内各地址轮流单播，约 1 秒一轮；头显连接后停止，
//     断开一段时间后恢复。
//   - 快照由互斥量保护，snapshot() / isStreaming() 可在任意线程调用。

#include "vr/xr_server.h"

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <mutex>
#include <set>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "common/logging.h"

namespace wbc::vr {
namespace {

using json = nlohmann::json;
using SteadyClock = std::chrono::steady_clock;

constexpr const char* kLogTag = "vr";

// 报文固定开销：head(1) + cmd(1) + length(4) + timestamp(8) + tail(1)。
constexpr size_t kHeaderSize = 6;
constexpr size_t kPacketOverhead = 15;

// 负载长度上限；超过即认为报文头不可信，按字节重同步。
constexpr uint32_t kMaxPayloadSize = 8u * 1024u * 1024u;

// 单次 recv 的缓冲大小（不小于 64 KB）。
constexpr size_t kRecvChunkSize = 64 * 1024;

// 重组缓冲上限：一条最大报文加一个接收分块。
constexpr size_t kMaxBufferSize = static_cast<size_t>(kMaxPayloadSize) + kRecvChunkSize + 64;

constexpr int kListenBacklog = 8;
constexpr int kPollTimeoutMs = 100;

// 未完成的报文等待超过该时间仍无后续数据，判定为误同步并逐字节重同步。
constexpr auto kPartialPacketTimeout = std::chrono::milliseconds(200);
// 设备发现：一轮单播约 1 秒（/24 网段约 254 个地址），单个地址之间至少间隔 0.5 ms、最多 4 ms。
constexpr auto kDiscoverySweepPeriod = std::chrono::microseconds(1'000'000);
constexpr int64_t kDiscoveryMinIntervalUs = 500;
constexpr int64_t kDiscoveryMaxIntervalUs = 4000;
// 头显连接期间检查"是否已断开"的间隔；头显断开后等这么久才恢复单播（短暂掉线重连期间不打扰）。
constexpr auto kDiscoveryPollInterval = std::chrono::milliseconds(100);
constexpr auto kDiscoveryResumeDelay = std::chrono::seconds(10);
// 网卡不存在或没有 IPv4 时重试的间隔。
constexpr auto kDiscoveryRetryInterval = std::chrono::seconds(5);
// 子网主机数上限（/16）：更大的网段不扫，避免向网络里灌入海量报文。
constexpr uint32_t kDiscoveryMaxHosts = 65534;
constexpr auto kParseFailureLogInterval = std::chrono::seconds(1);

// ---------------------------------------------------------------------------
// 字节序工具
// ---------------------------------------------------------------------------

// 把 value 的低 byte_count 个字节按小端追加到 out。
void appendLittleEndian(std::vector<uint8_t>& out, uint64_t value, size_t byte_count) {
  for (size_t i = 0; i < byte_count; ++i) {
    out.push_back(static_cast<uint8_t>((value >> (8 * i)) & 0xFFu));
  }
}

uint32_t readLittleEndian32(const uint8_t* data) {
  return static_cast<uint32_t>(data[0]) | (static_cast<uint32_t>(data[1]) << 8) |
         (static_cast<uint32_t>(data[2]) << 16) | (static_cast<uint32_t>(data[3]) << 24);
}

// 限频器：高频路径上最多每 interval 记录一次日志。只在单个线程内使用。
class RateLimiter {
 public:
  explicit RateLimiter(std::chrono::nanoseconds interval) : interval_(interval) {}

  bool allow() {
    const SteadyClock::time_point now = SteadyClock::now();
    if (last_ != SteadyClock::time_point{} && now - last_ < interval_) {
      return false;
    }
    last_ = now;
    return true;
  }

 private:
  const std::chrono::nanoseconds interval_;
  SteadyClock::time_point last_{};
};

// ---------------------------------------------------------------------------
// JSON 解析
// ---------------------------------------------------------------------------

// "p" 字段中的数值个数：位置 3 + 四元数 4。
constexpr int kPoseValueCount = 7;

// 四元数长度低于该值时视为无效数据。
constexpr double kMinQuatNorm = 1e-6;

const char* skipSpaces(const char* cursor) {
  while (*cursor == ' ' || *cursor == '\t') {
    ++cursor;
  }
  return cursor;
}

// 解析 "x,y,z,qx,qy,qz,qw"（可能出现科学计数法）。
// 四元数按 (x, y, z, w) 读入后转为内部 (w, x, y, z) 并归一化。
// 数值个数不是 7、含非有限值或四元数长度过小时返回 false。
bool parsePoseString(const std::string& text, Vec3& position, Quat& orientation) {
  double values[kPoseValueCount] = {};
  const char* cursor = text.c_str();
  for (int i = 0; i < kPoseValueCount; ++i) {
    if (i > 0) {
      cursor = skipSpaces(cursor);
      if (*cursor != ',') {
        return false;
      }
      ++cursor;
    }
    char* end = nullptr;
    values[i] = std::strtod(cursor, &end);
    if (end == cursor) {
      return false;
    }
    cursor = end;
  }
  if (*skipSpaces(cursor) != '\0') {
    return false;
  }
  for (double value : values) {
    if (!std::isfinite(value)) {
      return false;
    }
  }

  const double qx = values[3];
  const double qy = values[4];
  const double qz = values[5];
  const double qw = values[6];
  const double length = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
  if (!std::isfinite(length) || length < kMinQuatNorm) {
    return false;
  }

  position = {values[0], values[1], values[2]};
  orientation = {qw / length, qx / length, qy / length, qz / length};
  return true;
}

// 取出 object[key]；键缺失或不是对象时返回 nullptr。
const json* findObject(const json& object, const char* key) {
  if (!object.is_object()) {
    return nullptr;
  }
  const auto it = object.find(key);
  if (it == object.end() || !it->is_object()) {
    return nullptr;
  }
  return &(*it);
}

// 读取数值字段；键缺失或不是数值时保持 out 原值。
void readNumber(const json& object, const char* key, double& out) {
  const auto it = object.find(key);
  if (it != object.end() && it->is_number()) {
    out = it->get<double>();
  }
}

// 读取整数字段；键缺失或不是整数时保持 out 原值。
void readInteger(const json& object, const char* key, int64_t& out) {
  const auto it = object.find(key);
  if (it != object.end() && it->is_number_integer()) {
    out = it->get<int64_t>();
  }
}

// 读取布尔字段；键缺失或不是布尔值时保持 out 原值。
void readBool(const json& object, const char* key, bool& out) {
  const auto it = object.find(key);
  if (it != object.end() && it->is_boolean()) {
    out = it->get<bool>();
  }
}

// 解析对象中的位姿字段（key 为 "p" 或 "pose"）。
bool parsePose(const json& object, const char* key, Vec3& position, Quat& orientation) {
  const auto it = object.find(key);
  if (it == object.end() || !it->is_string()) {
    return false;
  }
  return parsePoseString(it->get_ref<const std::string&>(), position, orientation);
}

// 解析固定数量的关节数组：必须恰好 count 个关节且每个关节的位姿都有效。
template <size_t N>
bool parseJointArray(const json& array, std::array<Vec3, N>& positions,
                     std::array<Quat, N>& orientations) {
  if (!array.is_array() || array.size() != N) {
    return false;
  }
  for (size_t i = 0; i < N; ++i) {
    if (!array[i].is_object() ||
        !parsePose(array[i], "p", positions[i], orientations[i])) {
      return false;
    }
  }
  return true;
}

// 解析单个手柄；键存在即视为该手柄出现。
void parseController(const json& controller, const char* key, ControllerState& state) {
  const json* item = findObject(controller, key);
  if (item == nullptr) {
    return;
  }
  state.present = true;
  readNumber(*item, "axisX", state.axis_x);
  readNumber(*item, "axisY", state.axis_y);
  readNumber(*item, "trigger", state.trigger);
  readNumber(*item, "grip", state.grip);
  readBool(*item, "primaryButton", state.primary_button);
  readBool(*item, "secondaryButton", state.secondary_button);
  readBool(*item, "menuButton", state.menu_button);
  readBool(*item, "axisClick", state.axis_click);
  // 手柄的位姿字段名是 pose（关节里才是 p）。
  parsePose(*item, "pose", state.position, state.orientation);
}

// 解析单手五指动捕；只有拿到恰好 26 个有效关节时才视为该手出现。
// 客户端跨帧复用 JSON 对象，数据无效时旧值会残留，因此不能只看键是否存在。
void parseHand(const json& hand, HandState& state) {
  const auto it = hand.find("HandJointLocations");
  if (it == hand.end() || !parseJointArray(*it, state.positions, state.orientations)) {
    return;
  }
  state.present = true;
  int64_t is_active = 0;
  readInteger(hand, "isActive", is_active);
  state.active = (is_active == 1);
  readNumber(hand, "scale", state.scale);
}

// 解析全身动捕；只有拿到恰好 24 个有效关节时才视为出现。
// Body 没有自己的时间戳，使用内层顶层的 timeStampNs。
void parseBody(const json& inner, int64_t root_timestamp_ns, BodyState& body) {
  const json* body_json = findObject(inner, "Body");
  if (body_json == nullptr) {
    return;
  }
  const auto it = body_json->find("joints");
  if (it == body_json->end() || !parseJointArray(*it, body.positions, body.orientations)) {
    return;
  }
  body.present = true;
  body.timestamp_ns = root_timestamp_ns;
}

// 把内层设备状态 JSON 中出现的字段填入 snapshot（调用前必须是全新的默认快照）。
void fillSnapshot(const json& inner, VrSnapshot& snapshot) {
  readInteger(inner, "timeStampNs", snapshot.timestamp_ns);
  int64_t input = 0;
  readInteger(inner, "Input", input);
  snapshot.input_device = static_cast<int>(input);

  if (const json* head = findObject(inner, "Head")) {
    snapshot.head.present = parsePose(*head, "pose", snapshot.head.position, snapshot.head.orientation);
  }
  if (const json* controller = findObject(inner, "Controller")) {
    parseController(*controller, "left", snapshot.left);
    parseController(*controller, "right", snapshot.right);
  }
  if (const json* hand = findObject(inner, "Hand")) {
    if (const json* left = findObject(*hand, "leftHand")) {
      parseHand(*left, snapshot.left_hand);
    }
    if (const json* right = findObject(*hand, "rightHand")) {
      parseHand(*right, snapshot.right_hand);
    }
  }
  parseBody(inner, snapshot.timestamp_ns, snapshot.body);
}

// ---------------------------------------------------------------------------
// UDP 单播设备发现
// ---------------------------------------------------------------------------

std::string ipv4ToString(const in_addr& address) {
  char text[INET_ADDRSTRLEN] = {};
  if (::inet_ntop(AF_INET, &address, text, sizeof(text)) == nullptr) {
    return {};
  }
  return text;
}

// 网卡上的 IPv4 子网（地址与掩码都是主机序）。
struct Subnet {
  uint32_t address = 0;
  uint32_t mask = 0;
  uint32_t peer = 0;  // 点对点链路的对端地址（不是点对点时为 0）
};

// 读取指定网卡的 IPv4 地址与子网掩码（要求网卡 UP、非回环、掩码是连续的）。
// 网卡不存在、没有 IPv4 或掩码不合法时返回 false。
bool interfaceSubnet(const std::string& name, Subnet& out) {
  ifaddrs* interfaces = nullptr;
  if (::getifaddrs(&interfaces) != 0) {
    return false;
  }
  bool found = false;
  for (const ifaddrs* it = interfaces; it != nullptr; it = it->ifa_next) {
    if (it->ifa_addr == nullptr || it->ifa_addr->sa_family != AF_INET || it->ifa_name == nullptr ||
        name != it->ifa_name) {
      continue;
    }
    if ((it->ifa_flags & IFF_UP) == 0 || (it->ifa_flags & IFF_LOOPBACK) != 0) {
      continue;
    }
    if (it->ifa_netmask == nullptr || it->ifa_netmask->sa_family != AF_INET) {
      continue;
    }
    const uint32_t mask = ntohl(reinterpret_cast<const sockaddr_in*>(it->ifa_netmask)->sin_addr.s_addr);
    const uint32_t inverted = ~mask;
    // 连续的掩码：取反后加 1 是 2 的幂（inverted + 1 与 inverted 按位与为 0）。
    if (mask == 0 || ((inverted + 1) & inverted) != 0) {
      continue;
    }
    out.address = ntohl(reinterpret_cast<const sockaddr_in*>(it->ifa_addr)->sin_addr.s_addr);
    out.mask = mask;
    if ((it->ifa_flags & IFF_POINTOPOINT) != 0 && it->ifa_dstaddr != nullptr &&
        it->ifa_dstaddr->sa_family == AF_INET) {
      out.peer = ntohl(reinterpret_cast<const sockaddr_in*>(it->ifa_dstaddr)->sin_addr.s_addr);
    }
    found = true;
    break;
  }
  ::freeifaddrs(interfaces);
  return found;
}

// 掩码对应的前缀长度。
int prefixLength(uint32_t mask) {
  int bits = 0;
  while ((mask & 0x80000000u) != 0) {
    ++bits;
    mask <<= 1;
  }
  return bits;
}

}  // namespace

// ---------------------------------------------------------------------------
// 协议打包与解析（对外接口）
// ---------------------------------------------------------------------------

std::vector<uint8_t> buildPacket(uint8_t head, uint8_t cmd, const std::string& payload) {
  std::vector<uint8_t> packet;
  packet.reserve(kPacketOverhead + payload.size());
  packet.push_back(head);
  packet.push_back(cmd);
  appendLittleEndian(packet, static_cast<uint64_t>(payload.size()), 4);
  packet.insert(packet.end(), payload.begin(), payload.end());
  appendLittleEndian(packet, static_cast<uint64_t>(std::time(nullptr)), 8);
  packet.push_back(kTail);
  return packet;
}

bool parseDeviceStateJson(const std::string& payload, VrSnapshot& snapshot) {
  try {
    const json outer = json::parse(payload, nullptr, false);
    if (outer.is_discarded() || !outer.is_object()) {
      // 包括客户端回复的裸字符串 "timeTest"。
      WBC_LOG_DEBUG(kLogTag, "0x6D 负载不是合法 JSON 对象（长度 {} 字节）", payload.size());
      return false;
    }
    const auto value_it = outer.find("value");
    if (value_it == outer.end()) {
      WBC_LOG_DEBUG(kLogTag, "0x6D 负载缺少 value 字段");
      return false;
    }

    json inner;
    if (value_it->is_string()) {
      inner = json::parse(value_it->get_ref<const std::string&>(), nullptr, false);
      if (inner.is_discarded()) {
        WBC_LOG_DEBUG(kLogTag, "0x6D 的 value 不是合法 JSON");
        return false;
      }
    } else if (value_it->is_object()) {
      inner = *value_it;
    } else {
      WBC_LOG_DEBUG(kLogTag, "0x6D 的 value 既不是字符串也不是对象");
      return false;
    }
    if (!inner.is_object()) {
      WBC_LOG_DEBUG(kLogTag, "0x6D 的 value 不是 JSON 对象");
      return false;
    }

    // 每次都从全新的默认快照开始，只填本次出现的字段。
    VrSnapshot fresh;
    fillSnapshot(inner, fresh);
    snapshot = fresh;
    return true;
  } catch (const std::exception& e) {
    WBC_LOG_DEBUG(kLogTag, "0x6D 解析异常: {}", e.what());
    return false;
  }
}

// ---------------------------------------------------------------------------
// XrServer
// ---------------------------------------------------------------------------

struct XrServer::Impl {
  Impl(int tcp_port, int discovery_port, std::string discovery_interface)
      : tcp_port_(tcp_port),
        discovery_port_(discovery_port),
        discovery_interface_(std::move(discovery_interface)) {}

  ~Impl() { stop(); }

  bool start();
  void stop();

  VrSnapshot snapshot() const;
  bool hasClient() const;
  bool isStreaming() const;
  std::string clientIp() const;

  void networkLoop();
  void discoveryLoop();

  void acceptClient(std::vector<uint8_t>& buffer);
  bool receiveFromClient(int fd, std::vector<uint8_t>& chunk, std::vector<uint8_t>& buffer);
  void processBuffer(std::vector<uint8_t>& buffer);
  bool partialTimedOut() const;
  void handlePacket(uint8_t cmd, const std::string& payload);
  void handleDeviceState(const std::string& payload);
  void recordDeviceSn(const std::string& payload);

  int currentClientFd();
  void closeClient(const char* reason);
  void closeListenSocket();
  void stopThreads();

  const int tcp_port_;
  const int discovery_port_;
  const std::string discovery_interface_;

  // 串行化 start() / stop()。
  std::mutex lifecycle_mutex_;
  bool started_ = false;
  std::atomic<bool> running_{false};

  // 设备发现线程的等待条件：stop() 时立即唤醒。
  std::mutex discovery_mutex_;
  std::condition_variable discovery_cv_;

  // 保护套接字描述符：网络线程负责关闭，stop() 只对其 shutdown。
  std::mutex fd_mutex_;
  int listen_fd_ = -1;
  int client_fd_ = -1;

  std::thread network_thread_;
  std::thread discovery_thread_;
  std::atomic<bool> client_connected_{false};

  // 以下由 state_mutex_ 保护。
  mutable std::mutex state_mutex_;
  VrSnapshot snapshot_;
  bool has_state_ = false;
  SteadyClock::time_point last_state_time_{};
  std::string device_sn_;
  std::string client_ip_;

  // 仅网络线程使用。
  RateLimiter parse_failure_log_{kParseFailureLogInterval};
  int64_t parse_failure_count_ = 0;
  bool has_partial_ = false;  // 缓冲末尾是否有一条未完成的候选报文
  SteadyClock::time_point partial_since_{};
};

bool XrServer::Impl::start() {
  std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
  if (started_) {
    WBC_LOG_WARN(kLogTag, "VR 服务已在运行，忽略重复启动");
    return false;
  }
  if (tcp_port_ <= 0 || tcp_port_ > 65535 || discovery_port_ <= 0 || discovery_port_ > 65535) {
    WBC_LOG_ERROR(kLogTag, "端口号非法: TCP {} / UDP {}", tcp_port_, discovery_port_);
    return false;
  }

  const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  if (fd < 0) {
    WBC_LOG_ERROR(kLogTag, "创建 TCP 套接字失败: {}", std::strerror(errno));
    return false;
  }
  int enable = 1;
  ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &enable, sizeof(enable));

  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(static_cast<uint16_t>(tcp_port_));
  address.sin_addr.s_addr = htonl(INADDR_ANY);
  if (::bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0 ||
      ::listen(fd, kListenBacklog) != 0) {
    WBC_LOG_ERROR(kLogTag, "TCP 端口 {} 监听失败: {}", tcp_port_, std::strerror(errno));
    ::close(fd);
    return false;
  }

  {
    std::lock_guard<std::mutex> lock(fd_mutex_);
    listen_fd_ = fd;
  }
  running_.store(true);
  try {
    network_thread_ = std::thread(&Impl::networkLoop, this);
    discovery_thread_ = std::thread(&Impl::discoveryLoop, this);
  } catch (const std::system_error& e) {
    WBC_LOG_ERROR(kLogTag, "启动线程失败: {}", e.what());
    stopThreads();
    closeListenSocket();
    return false;
  }

  started_ = true;
  WBC_LOG_INFO(kLogTag, "VR 服务已启动: TCP 0.0.0.0:{}，UDP 设备发现端口 {}，发现网卡 {}",
               tcp_port_, discovery_port_,
               discovery_interface_.empty() ? "（未指定，不做设备发现）" : discovery_interface_);
  return true;
}

void XrServer::Impl::stop() {
  std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
  if (!started_) {
    return;
  }
  stopThreads();
  started_ = false;
  WBC_LOG_INFO(kLogTag, "VR 服务已停止");
}

// 通知各线程退出并等待它们结束。调用者需持有 lifecycle_mutex_，线程本身不会获取该锁。
void XrServer::Impl::stopThreads() {
  {
    // 必须在持有 discovery_mutex_ 的情况下改标志，否则通知可能落在设备发现线程
    // "检查谓词"与"进入等待"之间而丢失，停止时最多多睡满一个等待周期。
    std::lock_guard<std::mutex> lock(discovery_mutex_);
    running_.store(false);
  }
  discovery_cv_.notify_all();
  {
    std::lock_guard<std::mutex> lock(fd_mutex_);
    if (listen_fd_ >= 0) {
      ::shutdown(listen_fd_, SHUT_RDWR);
    }
    if (client_fd_ >= 0) {
      ::shutdown(client_fd_, SHUT_RDWR);
    }
  }
  if (network_thread_.joinable()) {
    network_thread_.join();
  }
  if (discovery_thread_.joinable()) {
    discovery_thread_.join();
  }
}

VrSnapshot XrServer::Impl::snapshot() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return snapshot_;
}

bool XrServer::Impl::hasClient() const { return client_connected_.load(); }

std::string XrServer::Impl::clientIp() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return client_ip_;
}



bool XrServer::Impl::isStreaming() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!has_state_) {
    return false;
  }
  return SteadyClock::now() - last_state_time_ <= std::chrono::nanoseconds(kStreamTimeoutNs);
}

int XrServer::Impl::currentClientFd() {
  std::lock_guard<std::mutex> lock(fd_mutex_);
  return client_fd_;
}

// 关闭当前头显连接（若有）。
void XrServer::Impl::closeClient(const char* reason) {
  int fd = -1;
  {
    std::lock_guard<std::mutex> lock(fd_mutex_);
    fd = client_fd_;
    client_fd_ = -1;
  }
  if (fd < 0) {
    return;
  }
  ::shutdown(fd, SHUT_RDWR);
  ::close(fd);
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    client_ip_.clear();
  }
  client_connected_.store(false);
  WBC_LOG_INFO(kLogTag, "头显连接已关闭（{}）", reason);
}

void XrServer::Impl::closeListenSocket() {
  int fd = -1;
  {
    std::lock_guard<std::mutex> lock(fd_mutex_);
    fd = listen_fd_;
    listen_fd_ = -1;
  }
  if (fd >= 0) {
    ::close(fd);
  }
}

void XrServer::Impl::networkLoop() {
  std::vector<uint8_t> chunk(kRecvChunkSize);
  std::vector<uint8_t> buffer;
  while (running_.load()) {
    const int client_fd = currentClientFd();
    pollfd fds[2] = {};
    fds[0].fd = listen_fd_;  // 监听套接字在本线程退出前不会改变
    fds[0].events = POLLIN;
    fds[1].fd = client_fd;
    fds[1].events = POLLIN;
    const nfds_t fd_count = client_fd >= 0 ? 2 : 1;

    const int ready = ::poll(fds, fd_count, kPollTimeoutMs);
    if (ready < 0) {
      if (errno == EINTR) {
        continue;
      }
      WBC_LOG_ERROR(kLogTag, "poll 失败: {}", std::strerror(errno));
      break;
    }
    if (!running_.load()) {
      break;
    }
    if (ready == 0) {
      // 没有新数据：检查未完成的报文是否已等待超时。
      if (partialTimedOut()) {
        processBuffer(buffer);
      }
      continue;
    }

    if (fds[0].revents != 0) {
      // 新连接优先：旧连接可能已失效（头显断线后会每 2 秒重连）。
      acceptClient(buffer);
      continue;
    }
    if (client_fd >= 0 && fds[1].revents != 0 &&
        !receiveFromClient(client_fd, chunk, buffer)) {
      closeClient("对端断开或读取失败");
    }
  }
  closeClient("服务停止");
  closeListenSocket();
}

// 接受一个新连接；若已有旧连接，先关闭旧连接再服务新连接。
void XrServer::Impl::acceptClient(std::vector<uint8_t>& buffer) {
  sockaddr_in peer{};
  socklen_t peer_length = sizeof(peer);
  const int fd = ::accept(listen_fd_, reinterpret_cast<sockaddr*>(&peer), &peer_length);
  if (fd < 0) {
    if (running_.load() && errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK &&
        errno != ECONNABORTED) {
      WBC_LOG_WARN(kLogTag, "accept 失败: {}", std::strerror(errno));
      std::this_thread::sleep_for(std::chrono::milliseconds(kPollTimeoutMs));
    }
    return;
  }
  int enable = 1;
  ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &enable, sizeof(enable));
  // TCP 保活：头显断网时收不到 FIN / RST，没有保活的话连接会一直"保持"，设备发现也就一直停着。
  // 约 11 秒（5 + 2 × 3）收不到对端的保活应答后 recv 报错，连接关闭，设备发现随后恢复。
  ::setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &enable, sizeof(enable));
  int keep_idle = 5;
  int keep_interval = 2;
  int keep_count = 3;
  ::setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &keep_idle, sizeof(keep_idle));
  ::setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &keep_interval, sizeof(keep_interval));
  ::setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &keep_count, sizeof(keep_count));

  int old_fd = -1;
  {
    std::lock_guard<std::mutex> lock(fd_mutex_);
    old_fd = client_fd_;
    client_fd_ = fd;
  }
  if (old_fd >= 0) {
    ::shutdown(old_fd, SHUT_RDWR);
    ::close(old_fd);
    WBC_LOG_INFO(kLogTag, "已有旧连接，关闭后改用新连接");
  }
  buffer.clear();
  has_partial_ = false;
  char peer_text[INET_ADDRSTRLEN] = {};
  ::inet_ntop(AF_INET, &peer.sin_addr, peer_text, sizeof(peer_text));
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    device_sn_.clear();
    client_ip_ = peer_text;
  }
  client_connected_.store(true);
  WBC_LOG_INFO(kLogTag, "头显已连接: {}:{}", peer_text, ntohs(peer.sin_port));
}

// 读取一块数据并重组；返回 false 表示连接已断开或出错。
bool XrServer::Impl::receiveFromClient(int fd, std::vector<uint8_t>& chunk,
                                       std::vector<uint8_t>& buffer) {
  const ssize_t received = ::recv(fd, chunk.data(), chunk.size(), 0);
  if (received < 0) {
    if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
      return true;
    }
    WBC_LOG_WARN(kLogTag, "接收头显数据失败: {}", std::strerror(errno));
    return false;
  }
  if (received == 0) {
    return false;
  }
  buffer.insert(buffer.end(), chunk.begin(),
                chunk.begin() + static_cast<std::vector<uint8_t>::difference_type>(received));
  processBuffer(buffer);
  return true;
}

// 未完成的候选报文是否已等待超时。
bool XrServer::Impl::partialTimedOut() const {
  return has_partial_ && SteadyClock::now() - partial_since_ >= kPartialPacketTimeout;
}

// 按 "15 + length" 重组报文；头或尾不匹配、长度异常时逐字节重同步。
// 误同步到二进制字节（例如时间戳里的 0x3F）时声明的长度可能看似合法却永远等不到
// 完整报文，因此对未完成的候选报文加一个等待超时，超时后同样逐字节重同步。
void XrServer::Impl::processBuffer(std::vector<uint8_t>& buffer) {
  size_t resync_bytes = 0;
  if (partialTimedOut() && !buffer.empty()) {
    buffer.erase(buffer.begin());
    has_partial_ = false;
    ++resync_bytes;
  }

  size_t offset = 0;
  bool waiting = false;
  while (buffer.size() - offset >= kHeaderSize) {
    const uint8_t* packet = buffer.data() + offset;
    if (packet[0] != kClientHead) {
      ++offset;
      ++resync_bytes;
      continue;
    }
    const uint32_t length = readLittleEndian32(packet + 2);
    if (length > kMaxPayloadSize) {
      ++offset;
      ++resync_bytes;
      continue;
    }
    const size_t packet_size = kPacketOverhead + static_cast<size_t>(length);
    if (buffer.size() - offset < packet_size) {
      waiting = true;  // 报文不完整，等待后续数据
      break;
    }
    if (packet[packet_size - 1] != kTail) {
      ++offset;
      ++resync_bytes;
      continue;
    }
    const std::string payload(reinterpret_cast<const char*>(packet + kHeaderSize), length);
    handlePacket(packet[1], payload);
    offset += packet_size;
  }
  if (offset > 0) {
    buffer.erase(buffer.begin(),
                 buffer.begin() + static_cast<std::vector<uint8_t>::difference_type>(offset));
  }
  if (waiting) {
    if (!has_partial_) {
      has_partial_ = true;
      partial_since_ = SteadyClock::now();
    }
  } else {
    has_partial_ = false;
  }
  if (resync_bytes > 0) {
    WBC_LOG_DEBUG(kLogTag, "重同步丢弃 {} 字节", resync_bytes);
  }
  if (buffer.size() > kMaxBufferSize) {
    WBC_LOG_WARN(kLogTag, "接收缓冲超过 {} 字节，清空", kMaxBufferSize);
    buffer.clear();
    has_partial_ = false;
  }
}

void XrServer::Impl::handlePacket(uint8_t cmd, const std::string& payload) {
  switch (cmd) {
    case kCmdConnect:
    case kCmdBattery:
    case kCmdSensor:
      recordDeviceSn(payload);
      break;
    case kCmdHeartbeat:
      WBC_LOG_DEBUG(kLogTag, "收到头显心跳（负载 {} 字节）", payload.size());
      break;
    case kCmdVersion:
      WBC_LOG_DEBUG(kLogTag, "收到头显版本信息，忽略");
      break;
    case kCmdDeviceState:
      handleDeviceState(payload);
      break;
    default:
      WBC_LOG_DEBUG(kLogTag, "忽略未知命令 0x{:02X}（负载 {} 字节）", cmd, payload.size());
      break;
  }
}

// 0x19 / 0x1A / 0x1B：取 '|' 之前的部分作为设备 SN；SN 变化时记录一次 info。
void XrServer::Impl::recordDeviceSn(const std::string& payload) {
  const std::string sn = payload.substr(0, payload.find('|'));
  if (sn.empty()) {
    WBC_LOG_DEBUG(kLogTag, "连接报文中没有设备 SN");
    return;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (sn == device_sn_) {
    return;
  }
  device_sn_ = sn;
  WBC_LOG_INFO(kLogTag, "头显设备 SN: {}", sn);
}

// 0x6D：解析成功后加锁更新快照与最近收数时间。服务端不向头显回任何报文。
void XrServer::Impl::handleDeviceState(const std::string& payload) {
  VrSnapshot parsed;
  if (!parseDeviceStateJson(payload, parsed)) {
    ++parse_failure_count_;
    if (parse_failure_log_.allow()) {
      WBC_LOG_DEBUG(kLogTag, "设备状态解析失败（累计 {} 次）", parse_failure_count_);
    }
    return;
  }

  const SteadyClock::time_point now = SteadyClock::now();
  bool first_state = false;
  bool resumed = false;
  int64_t gap_ms = 0;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!has_state_) {
      first_state = true;
    } else if (now - last_state_time_ > std::chrono::nanoseconds(kStreamTimeoutNs)) {
      resumed = true;
      const auto gap = now - last_state_time_;
      gap_ms = std::chrono::duration_cast<std::chrono::milliseconds>(gap).count();
    }
    snapshot_ = parsed;
    last_state_time_ = now;
    has_state_ = true;
  }
  if (first_state) {
    WBC_LOG_INFO(kLogTag, "已收到头显设备状态数据");
  } else if (resumed) {
    WBC_LOG_INFO(kLogTag, "头显设备状态数据恢复（中断 {} ms）", gap_ms);
  }
}

void XrServer::Impl::discoveryLoop() {
  const int fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
  if (fd < 0) {
    WBC_LOG_ERROR(kLogTag, "创建设备发现 UDP 套接字失败: {}", std::strerror(errno));
    return;
  }

  // 等待一段时间；返回 true 表示服务已停止。
  const auto wait = [this](std::chrono::microseconds duration) {
    std::unique_lock<std::mutex> lock(discovery_mutex_);
    return discovery_cv_.wait_for(lock, duration, [this] { return !running_.load(); });
  };

  if (discovery_interface_.empty()) {
    WBC_LOG_WARN(kLogTag, "没有指定设备发现网卡，不发送设备发现单播");
    while (!wait(std::chrono::microseconds(kDiscoveryRetryInterval))) {
    }
    ::close(fd);
    return;
  }

  bool sweeping = false;            // 是否已开始单播（头显连接后据此记一次"停止单播"）
  bool was_connected = false;       // 上一轮检查时是否有头显连接
  bool resume_pending = false;      // 头显断开后重新开始单播时记一条日志
  bool logged_unavailable = false;  // 网卡不可用是否已记过日志
  bool logged_too_large = false;    // 网段过大是否已记过日志
  bool logged_bind_failure = false;
  std::string bound_ip;             // 套接字已绑定的本机 IP（空表示未绑定）
  std::string last_subnet_ip;       // 上一次通告的子网（用于日志）
  SteadyClock::time_point disconnected_since{};
  uint64_t sweep_count = 0;

  while (running_.load()) {
    if (client_connected_.load()) {
      if (sweeping) {
        sweeping = false;
        WBC_LOG_INFO(kLogTag, "头显已连接，停止设备发现单播");
      }
      was_connected = true;
      disconnected_since = SteadyClock::time_point{};
      if (wait(std::chrono::microseconds(kDiscoveryPollInterval))) {
        break;
      }
      continue;
    }
    if (was_connected && !sweeping) {
      // 头显断开：等 kDiscoveryResumeDelay 再恢复单播（头显短暂掉线会自己重连，不需要重新发现）。
      const SteadyClock::time_point now = SteadyClock::now();
      if (disconnected_since == SteadyClock::time_point{}) {
        disconnected_since = now;
      }
      const auto remaining = kDiscoveryResumeDelay - (now - disconnected_since);
      if (remaining > std::chrono::steady_clock::duration::zero()) {
        if (wait(std::chrono::duration_cast<std::chrono::microseconds>(remaining))) {
          break;
        }
        continue;
      }
      was_connected = false;
      resume_pending = true;
    }

    Subnet subnet;
    if (!interfaceSubnet(discovery_interface_, subnet)) {
      if (!logged_unavailable) {
        logged_unavailable = true;
        WBC_LOG_WARN(kLogTag, "网卡 {} 不可用（不存在、未启用或没有 IPv4），设备发现暂停，{} 秒后重试",
                     discovery_interface_, kDiscoveryRetryInterval.count());
      }
      if (wait(std::chrono::microseconds(kDiscoveryRetryInterval))) {
        break;
      }
      continue;
    }
    logged_unavailable = false;

    const std::string own_ip = ipv4ToString(in_addr{htonl(subnet.address)});
    const uint32_t network = subnet.address & subnet.mask;
    const uint32_t broadcast = network | ~subnet.mask;
    // 主机地址范围：去掉网络地址与广播地址；/31（点对点）两个地址都是主机。
    const bool point_to_point = prefixLength(subnet.mask) >= 31;
    uint32_t first_host = point_to_point ? network : network + 1;
    uint32_t last_host = point_to_point ? broadcast : broadcast - 1;
    uint32_t host_count = first_host <= last_host ? last_host - first_host + 1 : 0;
    bool own_in_range = subnet.address >= first_host && subnet.address <= last_host;
    if (point_to_point && subnet.peer != 0 && subnet.peer != subnet.address) {
      // /32 点对点链路：对端地址只能来自网卡的 ifa_dstaddr。
      first_host = subnet.peer;
      last_host = subnet.peer;
      host_count = 1;
      own_in_range = false;
    }
    // 实际发送的目标数：主机地址里去掉本机自己。
    const uint32_t target_count = host_count - (own_in_range ? 1 : 0);
    if (host_count > kDiscoveryMaxHosts) {
      if (!logged_too_large) {
        logged_too_large = true;
        WBC_LOG_ERROR(kLogTag, "网卡 {} 的网段是 /{}（{} 个地址），超过设备发现上限 {}，不发送单播",
                      discovery_interface_, prefixLength(subnet.mask), host_count, kDiscoveryMaxHosts);
      }
      if (wait(std::chrono::microseconds(kDiscoveryRetryInterval))) {
        break;
      }
      continue;
    }
    logged_too_large = false;

    // 绑定到发现网卡自己的 IP：报文从该网卡发出，源地址就是通告的 IP。
    if (bound_ip != own_ip) {
      sockaddr_in local{};
      local.sin_family = AF_INET;
      local.sin_port = htons(0);
      local.sin_addr.s_addr = htonl(subnet.address);
      if (::bind(fd, reinterpret_cast<sockaddr*>(&local), sizeof(local)) == 0) {
        bound_ip = own_ip;
      } else if (!logged_bind_failure) {
        logged_bind_failure = true;
        WBC_LOG_WARN(kLogTag, "设备发现套接字绑定 {} 失败: {}（改为不绑定，由系统选择出口网卡）",
                     own_ip, std::strerror(errno));
      }
    }

    const std::vector<uint8_t> packet = buildPacket(kServerHead, kCmdTcpIp, own_ip);
    if (last_subnet_ip != own_ip) {
      last_subnet_ip = own_ip;
      WBC_LOG_INFO(kLogTag, "设备发现：向网卡 {}（{}/{}）网段的 {} 个地址轮流单播本机 IP，UDP 端口 {}",
                   discovery_interface_, own_ip, prefixLength(subnet.mask), target_count,
                   discovery_port_);
    }
    if (target_count == 0) {
      // 网段里只有本机一个地址：没有可发送的目标，等一会儿再检查（网卡可能换网段）。
      if (wait(std::chrono::microseconds(kDiscoveryRetryInterval))) {
        break;
      }
      continue;
    }

    sweeping = true;
    if (resume_pending) {
      resume_pending = false;
      WBC_LOG_INFO(kLogTag, "头显未连接，恢复设备发现单播");
    }
    // 一轮约 1 秒；地址多的网段按 0.5 ms 一个地址的下限发送（/16 约 33 秒一轮）。
    const int64_t interval_us = std::clamp<int64_t>(
        kDiscoverySweepPeriod.count() / target_count, kDiscoveryMinIntervalUs, kDiscoveryMaxIntervalUs);
    ++sweep_count;
    bool failed = false;
    bool stopped = false;
    for (uint32_t index = 0; index < host_count; ++index) {
      const uint32_t host = first_host + index;
      if (!running_.load() || client_connected_.load()) {
        stopped = true;
        break;
      }
      if (host == subnet.address) {
        continue;  // 不向自己发送
      }
      sockaddr_in destination{};
      destination.sin_family = AF_INET;
      destination.sin_port = htons(static_cast<uint16_t>(discovery_port_));
      destination.sin_addr.s_addr = htonl(host);
      const ssize_t sent = ::sendto(fd, packet.data(), packet.size(), 0,
                                    reinterpret_cast<sockaddr*>(&destination), sizeof(destination));
      if (sent < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR && !failed) {
        failed = true;
        WBC_LOG_WARN(kLogTag, "设备发现单播发送失败（目标 {}）: {}",
                     ipv4ToString(destination.sin_addr), std::strerror(errno));
      }
      if (wait(std::chrono::microseconds(interval_us))) {
        stopped = true;
        break;
      }
    }
    WBC_LOG_DEBUG(kLogTag, "设备发现单播第 {} 轮{}（{} 个地址）", sweep_count,
                  stopped ? "中断" : "完成", target_count);
  }
  ::close(fd);
}

XrServer::XrServer(int tcp_port, int discovery_port, std::string discovery_interface)
    : impl_(std::make_unique<Impl>(tcp_port, discovery_port, std::move(discovery_interface))) {}

XrServer::~XrServer() = default;

bool XrServer::start() { return impl_->start(); }

void XrServer::stop() { impl_->stop(); }

VrSnapshot XrServer::snapshot() const { return impl_->snapshot(); }

bool XrServer::hasClient() const { return impl_->hasClient(); }

bool XrServer::isStreaming() const { return impl_->isStreaming(); }

std::string XrServer::clientIp() const { return impl_->clientIp(); }


}  // namespace wbc::vr
