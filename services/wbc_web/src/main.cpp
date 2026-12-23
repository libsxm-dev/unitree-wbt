#include <arpa/inet.h>
#include <dirent.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <openssl/bio.h>
#include <openssl/evp.h>
#include <openssl/pem.h>
#include <openssl/rsa.h>
#include <openssl/x509.h>
#include <openssl/x509v3.h>
#include <signal.h>
#include <sys/resource.h>
#include <sys/statvfs.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <unistd.h>
#include <zmq.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <functional>
#include <future>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "httplib.h"
#include "service_manager.h"
#include "web_ui.h"

namespace {

constexpr int kWebPort = 12369;
// image_server ZMQ preview ports (see services/image_server/include/preview_publisher.h):
//   5555 Legacy combined strip (head L/R + wrist L/R); stereo head only, fallback for old devices
//   5556 Head stereo side-by-side frame (split into left/right by wbc_web)
//   5562 Head D435i single RGB frame (not split)
//   5557/5558 Left/right wrist RGB
//   5559/5560/5561 Depth visualizations (head / left / right); published when depth_preview=1
constexpr int kCombinedPort = 5555;
constexpr int kHeadPort = 5556;
constexpr int kHeadSinglePort = 5562;
constexpr int kWristLeftPort = 5557;
constexpr int kWristRightPort = 5558;
constexpr int kHeadDepthPort = 5559;
constexpr int kWristLeftDepthPort = 5560;
constexpr int kWristRightDepthPort = 5561;
// Default host for preview streams and main API; override with WBC_WEB_STREAM_HOST / WBC_WEB_API_HOST.
constexpr const char* kDefaultStreamHost = "127.0.0.1";
constexpr const char* kBindHost = "0.0.0.0";
constexpr const char* kMjpegBoundary = "frame";
constexpr const char* kDefaultWbcApiHost = "127.0.0.1";
constexpr int kWbcApiPort = 8085;
constexpr const char* kWbcApiPathPrefix = "/api/wbc";
constexpr const char* kPicoProcessNeedle = "wbc_pico_teleop_cpp";
// Managed binaries: prefer the current deployment tree (~/wbc_nx: release/wbc_pico_teleop_cpp,
// image_server/release/image_server); legacy /home/unitree/wbc_nx/... and wbc_install are fallbacks.
// Directories are resolved on each start and overridable via --pico_dir / --image_server_dir or env.
constexpr const char* kPicoBinaryName = "wbc_pico_teleop_cpp";
constexpr const char* kImageServerBinaryName = "image_server";
constexpr const char* kDefaultInstallDir = "/home/unitree/wbc_install";
constexpr const char* kDefaultImageServerDir = "/home/unitree/wbc_install/image_server";
constexpr const char* kLegacyInstallDir = "/home/unitree/wbc_nx/release";
constexpr const char* kLegacyImageServerDir = "/home/unitree/wbc_nx/image_server/release";
constexpr const char* kPicoLogPath = "/tmp/wbc_web_wbc_pico_teleop_cpp.log";
constexpr const char* kImageServerLogPath = "/tmp/wbc_web_image_server.log";
constexpr double kFallbackTotalBandwidthMbps = 1000.0;

// image_server camera API (defaults to localhost:8824); override with --image_server_api or WBC_WEB_IMAGE_SERVER_API.
std::string gCameraApiHost = "127.0.0.1";
std::string gStreamHost = kDefaultStreamHost;
std::string gNetworkInterface;  // --network_interface / WBC_NETWORK_INTERFACE: passed to pico and image_server
std::string gTeleopName;        // --name / WBC_WEB_TELEOP_NAME: optional --name passed to pico
std::string gWbcApiHost = kDefaultWbcApiHost;
int gCameraApiPort = 8824;
// Directory overrides; auto-detected when empty.
std::string gPicoDirOverride;
std::string gImageServerDirOverride;
// Fall back to legacy port 5555 only after single-stream feeds stay stale for this duration.
constexpr std::chrono::milliseconds kCombinedFallbackAge{1500};

std::atomic<bool> g_running{true};

void handleSignal(int) {
  g_running.store(false);
}

std::string zmqError() {
  return zmq_strerror(zmq_errno());
}

void setZmqIntOpt(void* socket, int opt, int value) {
  if (zmq_setsockopt(socket, opt, &value, sizeof(value)) != 0) {
    std::cerr << "zmq_setsockopt failed: " << zmqError() << std::endl;
  }
}

std::string endpointFor(int port) {
  return std::string("tcp://") + gStreamHost + ":" + std::to_string(port);
}

std::vector<std::string> localIPv4Addresses() {
  std::vector<std::string> addresses;
  ifaddrs* interfaces = nullptr;
  if (getifaddrs(&interfaces) != 0) {
    return addresses;
  }

  for (ifaddrs* item = interfaces; item != nullptr; item = item->ifa_next) {
    if (!item->ifa_addr || item->ifa_addr->sa_family != AF_INET) {
      continue;
    }
    if (!(item->ifa_flags & IFF_UP) || (item->ifa_flags & IFF_LOOPBACK)) {
      continue;
    }

    char buffer[INET_ADDRSTRLEN] = {};
    const auto* addr = reinterpret_cast<sockaddr_in*>(item->ifa_addr);
    if (inet_ntop(AF_INET, &addr->sin_addr, buffer, sizeof(buffer))) {
      addresses.emplace_back(buffer);
    }
  }

  freeifaddrs(interfaces);
  return addresses;
}

std::set<std::string> activeIPv4InterfaceNames() {
  std::set<std::string> names;
  ifaddrs* interfaces = nullptr;
  if (getifaddrs(&interfaces) != 0) {
    return names;
  }

  for (ifaddrs* item = interfaces; item != nullptr; item = item->ifa_next) {
    if (!item->ifa_addr || item->ifa_addr->sa_family != AF_INET) {
      continue;
    }
    if (!(item->ifa_flags & IFF_UP) || (item->ifa_flags & IFF_LOOPBACK)) {
      continue;
    }
    names.insert(item->ifa_name);
  }

  freeifaddrs(interfaces);
  return names;
}

std::string trim(std::string text) {
  const auto first = text.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return {};
  }
  const auto last = text.find_last_not_of(" \t\r\n");
  return text.substr(first, last - first + 1);
}

uint64_t readNetworkBytes(const std::set<std::string>& interfaces) {
  std::ifstream input("/proc/net/dev");
  if (!input) {
    return 0;
  }

  std::string line;
  std::getline(input, line);
  std::getline(input, line);

  uint64_t total_bytes = 0;
  while (std::getline(input, line)) {
    const auto colon = line.find(':');
    if (colon == std::string::npos) {
      continue;
    }

    const std::string name = trim(line.substr(0, colon));
    if (!interfaces.empty() && interfaces.count(name) == 0) {
      continue;
    }

    std::istringstream stats(line.substr(colon + 1));
    uint64_t rx_bytes = 0;
    uint64_t tx_bytes = 0;
    uint64_t ignored = 0;

    if (!(stats >> rx_bytes)) {
      continue;
    }
    for (int i = 0; i < 7; ++i) {
      stats >> ignored;
    }
    if (!(stats >> tx_bytes)) {
      continue;
    }

    total_bytes += rx_bytes + tx_bytes;
  }

  return total_bytes;
}

double configuredTotalBandwidthBps() {
  const char* value = std::getenv("WBC_TOTAL_BANDWIDTH_MBPS");
  if (!value || !*value) {
    return 0.0;
  }

  char* end = nullptr;
  const double mbps = std::strtod(value, &end);
  if (end == value || mbps <= 0.0) {
    return 0.0;
  }
  return mbps * 1000.0 * 1000.0;
}

double readInterfaceSpeedBps(const std::string& interface) {
  std::ifstream input("/sys/class/net/" + interface + "/speed");
  double mbps = 0.0;
  if (!(input >> mbps) || mbps <= 0.0 || mbps > 10000000.0) {
    return 0.0;
  }
  return mbps * 1000.0 * 1000.0;
}

double totalNetworkBandwidthBps(const std::set<std::string>& interfaces) {
  const double configured = configuredTotalBandwidthBps();
  if (configured > 0.0) {
    return configured;
  }

  double total = 0.0;
  for (const auto& interface : interfaces) {
    total += readInterfaceSpeedBps(interface);
  }
  if (total > 0.0) {
    return total;
  }

  return kFallbackTotalBandwidthMbps * 1000.0 * 1000.0;
}

std::string formatBitsPerSecond(double bps) {
  static constexpr const char* units[] = {"bps", "Kbps", "Mbps", "Gbps", "Tbps"};
  static constexpr size_t unit_count = sizeof(units) / sizeof(units[0]);
  double value = std::max(0.0, bps);
  size_t unit = 0;
  while (value >= 1000.0 && unit + 1 < unit_count) {
    value /= 1000.0;
    ++unit;
  }

  const int precision = value >= 100.0 ? 0 : (value >= 10.0 ? 1 : 2);
  std::ostringstream output;
  output << std::fixed << std::setprecision(precision) << value << " " << units[unit];
  return output.str();
}

struct BandwidthSample {
  double used_bps = 0.0;
  double total_bps = 0.0;
  double percent = 0.0;
  std::string used_text;
  std::string total_text;
};

class BandwidthMeter {
 public:
  BandwidthSample sample() {
    const auto interfaces = activeIPv4InterfaceNames();
    const uint64_t bytes = readNetworkBytes(interfaces);
    const double total_bps = totalNetworkBandwidthBps(interfaces);
    const auto now = std::chrono::steady_clock::now();

    double used_bps = 0.0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (has_previous_ && bytes >= previous_bytes_) {
        const double seconds = std::chrono::duration<double>(now - previous_time_).count();
        if (seconds > 0.0) {
          used_bps = static_cast<double>(bytes - previous_bytes_) * 8.0 / seconds;
        }
      }
      previous_bytes_ = bytes;
      previous_time_ = now;
      has_previous_ = true;
    }

    BandwidthSample result;
    result.used_bps = used_bps;
    result.total_bps = total_bps;
    result.percent = total_bps > 0.0 ? std::min(100.0, used_bps * 100.0 / total_bps) : 0.0;
    result.used_text = formatBitsPerSecond(used_bps);
    result.total_text = total_bps > 0.0 ? formatBitsPerSecond(total_bps) : "--";
    return result;
  }

 private:
  std::mutex mutex_;
  bool has_previous_ = false;
  uint64_t previous_bytes_ = 0;
  std::chrono::steady_clock::time_point previous_time_{};
};

std::string bandwidthSampleJson(const BandwidthSample& sample) {
  std::ostringstream output;
  output << std::fixed << std::setprecision(2) << "{\"used_bps\":" << sample.used_bps
         << ",\"total_bps\":" << sample.total_bps << ",\"percent\":" << sample.percent
         << ",\"used_text\":\"" << sample.used_text << "\",\"total_text\":\"" << sample.total_text
         << "\"}";
  return output.str();
}

std::string formatBytes(uint64_t bytes) {
  static constexpr const char* units[] = {"B", "KB", "MB", "GB", "TB", "PB"};
  static constexpr size_t unit_count = sizeof(units) / sizeof(units[0]);

  double value = static_cast<double>(bytes);
  size_t unit = 0;
  while (value >= 1024.0 && unit + 1 < unit_count) {
    value /= 1024.0;
    ++unit;
  }

  const int precision = value >= 100.0 || unit == 0 ? 0 : (value >= 10.0 ? 1 : 2);
  std::ostringstream output;
  output << std::fixed << std::setprecision(precision) << value << " " << units[unit];
  return output.str();
}

struct DiskSample {
  bool ok = false;
  uint64_t used_bytes = 0;
  uint64_t total_bytes = 0;
  uint64_t free_bytes = 0;
  double percent = 0.0;
  std::string used_text;
  std::string total_text;
  std::string free_text;
};

DiskSample rootDiskSample() {
  struct statvfs stats {};
  DiskSample result;
  if (statvfs("/", &stats) != 0 || stats.f_blocks == 0 || stats.f_frsize == 0) {
    return result;
  }

  const uint64_t block_size = static_cast<uint64_t>(stats.f_frsize);
  result.total_bytes = static_cast<uint64_t>(stats.f_blocks) * block_size;
  result.used_bytes = static_cast<uint64_t>(stats.f_blocks - stats.f_bfree) * block_size;
  result.free_bytes = static_cast<uint64_t>(stats.f_bavail) * block_size;
  result.percent = result.total_bytes > 0
                       ? std::min(100.0, static_cast<double>(result.used_bytes) * 100.0 /
                                             static_cast<double>(result.total_bytes))
                       : 0.0;
  result.used_text = formatBytes(result.used_bytes);
  result.total_text = formatBytes(result.total_bytes);
  result.free_text = formatBytes(result.free_bytes);
  result.ok = true;
  return result;
}

std::string diskSampleJson(const DiskSample& sample) {
  if (!sample.ok) {
    return R"({"ok":false})";
  }

  std::ostringstream output;
  output << std::fixed << std::setprecision(2) << "{\"ok\":true"
         << ",\"used_bytes\":" << sample.used_bytes << ",\"total_bytes\":" << sample.total_bytes
         << ",\"free_bytes\":" << sample.free_bytes << ",\"percent\":" << sample.percent
         << ",\"used_text\":\"" << sample.used_text << "\",\"total_text\":\"" << sample.total_text
         << "\",\"free_text\":\"" << sample.free_text << "\"}";
  return output.str();
}

struct WbcApiResponse {
  int status = 502;
  std::string body = R"({"error":"wbc api request failed"})";
  std::string content_type = "application/json; charset=utf-8";
};

httplib::Client makeWbcApiClient() {
  httplib::Client client(gWbcApiHost, kWbcApiPort);
  client.set_connection_timeout(1, 0);
  client.set_read_timeout(2, 0);
  client.set_write_timeout(2, 0);
  return client;
}

std::string wbcApiPath(const std::string& endpoint) {
  return std::string(kWbcApiPathPrefix) + "/" + endpoint;
}

WbcApiResponse proxyWbcGet(const std::string& endpoint) {
  auto client = makeWbcApiClient();
  const auto result = client.Get(wbcApiPath(endpoint));
  if (!result) {
    return {};
  }

  WbcApiResponse response;
  response.status = result->status;
  response.body = result->body;
  response.content_type =
      result->get_header_value("Content-Type", "application/json; charset=utf-8");
  return response;
}

WbcApiResponse proxyWbcPost(const std::string& endpoint, const std::string& body = std::string(),
                            const std::string& content_type = "application/json") {
  auto client = makeWbcApiClient();
  const auto path = wbcApiPath(endpoint);
  httplib::Result result;
  if (body.empty()) {
    result = client.Post(path);
  } else {
    result = client.Post(path, body, content_type);
  }

  if (!result) {
    return {};
  }

  WbcApiResponse response;
  response.status = result->status;
  response.body = result->body;
  response.content_type =
      result->get_header_value("Content-Type", "application/json; charset=utf-8");
  return response;
}

void setWbcApiResponse(const WbcApiResponse& api_response, httplib::Response& res) {
  res.status = api_response.status;
  res.set_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
  res.set_header("Pragma", "no-cache");
  res.set_content(api_response.body, api_response.content_type);
}

// Proxied response from image_server /api/camera/*.
struct CameraApiResponse {
  int status = 502;
  std::string body = R"({"ok":false,"error":"image_server camera api request failed"})";
  std::string content_type = "application/json; charset=utf-8";
  // Forwarded response headers (depth preview frame metadata).
  std::vector<std::pair<std::string, std::string>> extra_headers;
};

httplib::Client makeCameraApiClient() {
  httplib::Client client(gCameraApiHost, gCameraApiPort);
  client.set_connection_timeout(1, 0);
  // Allow extra time for capture pipeline rebuilds during camera mode switches.
  client.set_read_timeout(20, 0);
  client.set_write_timeout(5, 0);
  return client;
}

CameraApiResponse forwardCameraApi(
    bool post, const std::string& target, const std::string& body = std::string(),
    const std::string& content_type = "application/json") {
  auto client = makeCameraApiClient();
  httplib::Result result;
  if (post) {
    result = body.empty() ? client.Post(target) : client.Post(target, body, content_type);
  } else {
    result = client.Get(target);
  }
  if (!result) {
    return {};
  }

  CameraApiResponse response;
  response.status = result->status;
  response.body = result->body;
  response.content_type =
      result->get_header_value("Content-Type", "application/json; charset=utf-8");
  for (const char* key : {"X-Capture-Ns", "X-Device-Timestamp-Ms", "X-Frame-Number"}) {
    const std::string value = result->get_header_value(key, "");
    if (!value.empty()) {
      response.extra_headers.emplace_back(key, value);
    }
  }
  return response;
}

void setCameraApiResponse(const CameraApiResponse& api_response, httplib::Response& res) {
  res.status = api_response.status;
  res.set_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
  res.set_header("Pragma", "no-cache");
  for (const auto& [key, value] : api_response.extra_headers) {
    res.set_header(key, value);
  }
  res.set_content(api_response.body, api_response.content_type);
}

class AsyncExecutor {
 public:
  explicit AsyncExecutor(std::string name) : name_(std::move(name)) {
    worker_ = std::thread(&AsyncExecutor::run, this);
  }

  ~AsyncExecutor() {
    stop();
  }

  AsyncExecutor(const AsyncExecutor&) = delete;
  AsyncExecutor& operator=(const AsyncExecutor&) = delete;

  template <typename F>
  auto call(F&& function) -> decltype(function()) {
    using Result = decltype(function());
    auto task = std::make_shared<std::packaged_task<Result()>>(std::forward<F>(function));
    auto future = task->get_future();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (stopped_) {
        throw std::runtime_error(name_ + " executor stopped");
      }
      tasks_.emplace_back([task] { (*task)(); });
    }
    cv_.notify_one();
    return future.get();
  }

  void stop() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (stopped_) {
        return;
      }
      stopped_ = true;
    }
    cv_.notify_all();
    if (worker_.joinable()) {
      worker_.join();
    }
  }

 private:
  void run() {
    while (true) {
      std::function<void()> task;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [&] { return stopped_ || !tasks_.empty(); });
        if (stopped_ && tasks_.empty()) {
          return;
        }
        task = std::move(tasks_.front());
        tasks_.pop_front();
      }
      try {
        task();
      } catch (const std::exception& e) {
        std::cerr << "[" << name_ << "] task failed: " << e.what() << std::endl;
      } catch (...) {
        std::cerr << "[" << name_ << "] task failed: unknown exception" << std::endl;
      }
    }
  }

  std::string name_;
  std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<std::function<void()>> tasks_;
  bool stopped_ = false;
  std::thread worker_;
};

std::string readSmallFile(const std::string& path) {
  std::ifstream input(path, std::ios::binary);
  if (!input) {
    return {};
  }
  std::ostringstream buffer;
  buffer << input.rdbuf();
  return buffer.str();
}

bool isNumericText(const char* text) {
  if (!text || !*text) {
    return false;
  }
  for (const char* p = text; *p; ++p) {
    if (!std::isdigit(static_cast<unsigned char>(*p))) {
      return false;
    }
  }
  return true;
}

std::string basenameOfPath(const std::string& path) {
  const auto pos = path.find_last_of('/');
  return pos == std::string::npos ? path : path.substr(pos + 1);
}

bool processExecutableNameContains(pid_t pid, const std::string& needle) {
  const std::string comm = trim(readSmallFile("/proc/" + std::to_string(pid) + "/comm"));
  if (comm.find(needle) != std::string::npos) {
    return true;
  }

  const std::string cmdline = readSmallFile("/proc/" + std::to_string(pid) + "/cmdline");
  const auto end = cmdline.find('\0');
  const std::string first_arg = end == std::string::npos ? cmdline : cmdline.substr(0, end);
  return basenameOfPath(first_arg).find(needle) != std::string::npos;
}

std::vector<pid_t> findPidsContaining(const std::string& needle) {
  std::vector<pid_t> pids;
  DIR* proc = opendir("/proc");
  if (!proc) {
    return pids;
  }

  const pid_t self = getpid();
  while (dirent* entry = readdir(proc)) {
    if (!isNumericText(entry->d_name)) {
      continue;
    }
    const pid_t pid = static_cast<pid_t>(std::strtol(entry->d_name, nullptr, 10));
    if (pid <= 0 || pid == self) {
      continue;
    }
    if (processExecutableNameContains(pid, needle)) {
      pids.push_back(pid);
    }
  }

  closedir(proc);
  return pids;
}

void killPidsForce(const std::vector<pid_t>& pids) {
  for (const pid_t pid : pids) {
    if (pid > 0) {
      kill(pid, SIGKILL);
    }
  }
}

void stopPidsGraceful(const std::vector<pid_t>& pids, int wait_ms = 2000) {
  std::vector<pid_t> alive;
  for (const pid_t pid : pids) {
    if (pid > 0 && kill(pid, SIGTERM) == 0) {
      alive.push_back(pid);
    }
  }
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(wait_ms);
  while (!alive.empty() && std::chrono::steady_clock::now() < deadline) {
    std::vector<pid_t> next;
    for (const pid_t pid : alive) {
      if (kill(pid, 0) == 0) {
        next.push_back(pid);
      }
    }
    alive.swap(next);
    if (!alive.empty()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }
  if (!alive.empty()) {
    std::cerr << "[wbc_web] residual process did not exit after SIGTERM, sending SIGKILL"
              << std::endl;
    killPidsForce(alive);
  }
}

std::string jsonEscape(const std::string& text) {
  std::ostringstream output;
  for (const char c : text) {
    switch (c) {
      case '\\':
        output << "\\\\";
        break;
      case '"':
        output << "\\\"";
        break;
      case '\n':
        output << "\\n";
        break;
      case '\r':
        output << "\\r";
        break;
      case '\t':
        output << "\\t";
        break;
      default:
        output << c;
        break;
    }
  }
  return output.str();
}

std::string extractJsonStringField(const std::string& body, const std::string& field) {
  const std::string key = "\"" + field + "\"";
  const auto key_pos = body.find(key);
  if (key_pos == std::string::npos) {
    return {};
  }
  const auto colon_pos = body.find(':', key_pos + key.size());
  if (colon_pos == std::string::npos) {
    return {};
  }
  const auto quote_pos = body.find('"', colon_pos + 1);
  if (quote_pos == std::string::npos) {
    return {};
  }

  std::string value;
  bool escaped = false;
  for (size_t i = quote_pos + 1; i < body.size(); ++i) {
    const char c = body[i];
    if (escaped) {
      value.push_back(c);
      escaped = false;
    } else if (c == '\\') {
      escaped = true;
    } else if (c == '"') {
      return value;
    } else {
      value.push_back(c);
    }
  }
  return {};
}

// Allowed --eef values (see src/common/config.cpp parseEefType); "inspire" aliases to inspire_ftp.
bool isValidEef(const std::string& eef) {
  return eef == "none" || eef == "dex1" || eef == "dex1_internal" || eef == "dex3" ||
         eef == "brainco" || eef == "inspire_ftp" || eef == "inspire_dfx" || eef == "inspire_h1" ||
         eef == "inspire";
}

bool fileExecutable(const std::string& path) {
  struct stat info {};
  return stat(path.c_str(), &info) == 0 && S_ISREG(info.st_mode) && access(path.c_str(), X_OK) == 0;
}

bool directoryExists(const std::string& path) {
  struct stat info {};
  return stat(path.c_str(), &info) == 0 && S_ISDIR(info.st_mode);
}

// wbc_web binary directory and its parent (handles wbc_install/ and nested layouts).
std::vector<std::string> selfDirCandidates() {
  std::vector<std::string> dirs;
  char exe[4096];
  const ssize_t n = readlink("/proc/self/exe", exe, sizeof(exe) - 1);
  if (n <= 0) {
    return dirs;
  }
  exe[n] = '\0';
  const std::string self(exe);
  const size_t slash = self.find_last_of('/');
  if (slash == std::string::npos) {
    return dirs;
  }
  dirs.push_back(self.substr(0, slash));
  const size_t parent_slash = self.find_last_of('/', slash - 1);
  if (parent_slash != std::string::npos) {
    dirs.push_back(self.substr(0, parent_slash));
  }
  // WBC-Toolbox layout: <root>/wbc_web/release/wbc_web, pico in <root>/release/,
  // image_server in <root>/image_server/release/.
  dirs.push_back(self.substr(0, slash) + "/..");
  dirs.push_back(self.substr(0, slash) + "/../..");
  dirs.push_back(self.substr(0, slash) + "/../../release");
  dirs.push_back(self.substr(0, slash) + "/../../image_server");
  dirs.push_back(self.substr(0, slash) + "/../../image_server/release");
  return dirs;
}

// Find the first candidate directory containing the executable <binary_name>.
std::string resolveServiceDir(const std::string& override_dir, const std::string& binary_name,
                              const std::vector<std::string>& candidates, bool image_server_layout) {
  if (!override_dir.empty()) {
    return override_dir;
  }
  for (const auto& dir : candidates) {
    if (fileExecutable(dir + "/" + binary_name)) {
      return dir;
    }
    if (image_server_layout && fileExecutable(dir + "/image_server/" + binary_name)) {
      return dir + "/image_server";
    }
  }
  return candidates.empty() ? std::string() : candidates.front();
}

std::string resolvePicoDir() {
  // Prefer the current deployment tree (~/wbc_nx) before falling back to legacy install dirs.
  std::vector<std::string> candidates;
  for (const auto& dir : selfDirCandidates()) candidates.push_back(dir);
  candidates.push_back(kDefaultInstallDir);
  candidates.push_back(kLegacyInstallDir);
  return resolveServiceDir(gPicoDirOverride, kPicoBinaryName, candidates, false);
}

std::string resolveImageServerDir() {
  std::vector<std::string> candidates;
  for (const auto& dir : selfDirCandidates()) candidates.push_back(dir);
  candidates.push_back(kDefaultImageServerDir);
  candidates.push_back(kLegacyImageServerDir);
  return resolveServiceDir(gImageServerDirOverride, kImageServerBinaryName, candidates, true);
}

// Parse CLI arguments (with env vars as defaults):
//   --pico_dir DIR            Directory containing wbc_pico_teleop_cpp
//   --image_server_dir DIR    Directory containing image_server
//   --image_server_api H[:P]  image_server camera API address (default 127.0.0.1:8824)
bool parseArguments(int argc, char** argv, std::string& error) {
  auto env_or_empty = [](const char* name) {
    const char* value = std::getenv(name);
    return value != nullptr ? std::string(value) : std::string();
  };
  gPicoDirOverride = env_or_empty("WBC_WEB_PICO_DIR");
  gImageServerDirOverride = env_or_empty("WBC_WEB_IMAGE_SERVER_DIR");
  if (const std::string value = env_or_empty("WBC_WEB_STREAM_HOST"); !value.empty()) {
    gStreamHost = value;
  }
  if (const std::string value = env_or_empty("WBC_WEB_API_HOST"); !value.empty()) {
    gWbcApiHost = value;
  }
  if (const std::string value = env_or_empty("WBC_NETWORK_INTERFACE"); !value.empty()) {
    gNetworkInterface = value;
  } else if (const std::string value = env_or_empty("WBC_NET_INTERFACE"); !value.empty()) {
    gNetworkInterface = value;
  }
  if (const std::string value = env_or_empty("WBC_WEB_TELEOP_NAME"); !value.empty()) {
    if (!wbc::web::isValidTeleopName(value)) {
      error = "WBC_WEB_TELEOP_NAME must be _arm_loco | _robot | _smpl_stable | _smpl_fast";
      return false;
    }
    gTeleopName = value;
  }
  const std::string api_env = env_or_empty("WBC_WEB_IMAGE_SERVER_API");
  if (!api_env.empty()) {
    const size_t colon = api_env.find(':');
    const std::string port_text = colon == std::string::npos ? std::string() : api_env.substr(colon + 1);
    if (colon != std::string::npos) {
      gCameraApiHost = api_env.substr(0, colon);
    } else {
      gCameraApiHost = api_env;
    }
    if (!port_text.empty()) {
      char* end = nullptr;
      const long port = std::strtol(port_text.c_str(), &end, 10);
      if (end == port_text.c_str() || *end != '\0' || port < 1 || port > 65535) {
        error = "WBC_WEB_IMAGE_SERVER_API port must be 1..65535";
        return false;
      }
      gCameraApiPort = static_cast<int>(port);
    }
  }

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto next = [&](std::string& out) {
      if (i + 1 >= argc) {
        error = arg + " requires a value";
        return false;
      }
      out = argv[++i];
      return true;
    };
    std::string value;
    if (arg == "--pico_dir") {
      if (!next(value)) return false;
      gPicoDirOverride = value;
    } else if (arg == "--image_server_dir") {
      if (!next(value)) return false;
      gImageServerDirOverride = value;
    } else if (arg == "--network_interface" || arg == "--net") {
      if (!next(value)) return false;
      gNetworkInterface = value;
    } else if (arg == "--name") {
      if (!next(value)) return false;
      if (!wbc::web::isValidTeleopName(value)) {
        error = "--name must be _arm_loco | _robot | _smpl_stable | _smpl_fast";
        return false;
      }
      gTeleopName = value;
    } else if (arg == "--image_server_api") {
      if (!next(value)) return false;
      const size_t colon = value.find(':');
      const std::string port_text = colon == std::string::npos ? std::string() : value.substr(colon + 1);
      gCameraApiHost = colon == std::string::npos ? value : value.substr(0, colon);
      if (!port_text.empty()) {
        char* end = nullptr;
        const long port = std::strtol(port_text.c_str(), &end, 10);
        if (end == port_text.c_str() || *end != '\0' || port < 1 || port > 65535) {
          error = "--image_server_api port must be 1..65535";
          return false;
        }
        gCameraApiPort = static_cast<int>(port);
      }
    } else if (arg == "--help" || arg == "-h") {
      std::cout << "用法: wbc_web [--pico_dir DIR] [--image_server_dir DIR] "
                   "[--image_server_api HOST[:PORT]] [--network_interface IFACE] "
                   "[--name _arm_loco|_robot|_smpl_stable|_smpl_fast]\n"
                   "环境变量: WBC_WEB_PICO_DIR, WBC_WEB_IMAGE_SERVER_DIR, "
                   "WBC_WEB_IMAGE_SERVER_API, WBC_WEB_STREAM_HOST, WBC_WEB_API_HOST, "
                   "WBC_NETWORK_INTERFACE, WBC_WEB_TELEOP_NAME\n";
      std::exit(0);
    } else {
      error = "unknown argument: " + arg;
      return false;
    }
    if (gCameraApiHost.empty()) {
      error = "image_server api host must not be empty";
      return false;
    }
  }
  return true;
}

void lowerCurrentThreadPriority(const std::string& name, int nice_value = 5) {
  if (nice_value <= 0) {
    return;
  }
  const auto tid = static_cast<id_t>(syscall(SYS_gettid));
  if (setpriority(PRIO_PROCESS, tid, nice_value) != 0) {
    std::cerr << name << ": setpriority failed: " << std::strerror(errno) << std::endl;
  }
}

using wbc::web::ManagedProcess;
using wbc::web::ManagedProcessConfig;
using wbc::web::ManagedProcessState;

struct ServiceState {
  bool running = false;
  bool image_server_running = false;
  pid_t pico_pid = -1;
  pid_t image_server_pid = -1;
  std::string pico_dir;          // Last directory used to launch pico, for UI/log inspection
  std::string image_server_dir;
  std::string last_command;
  std::string last_error;
  std::string pico_log;
  std::string image_server_log;
};

struct ServiceActionResult {
  bool ok = false;
  std::string message;
  ServiceState state;
};

std::string serviceStateJson(const ServiceState& state) {
  std::ostringstream output;
  output << "{\"running\":" << (state.running ? "true" : "false")
         << ",\"image_server_running\":" << (state.image_server_running ? "true" : "false")
         << ",\"pico_pid\":" << state.pico_pid
         << ",\"image_server_pid\":" << state.image_server_pid
         << ",\"pico_dir\":\"" << jsonEscape(state.pico_dir)
         << "\",\"image_server_dir\":\"" << jsonEscape(state.image_server_dir)
         << "\",\"last_command\":\"" << jsonEscape(state.last_command)
         << "\",\"last_error\":\"" << jsonEscape(state.last_error)
         << "\",\"pico_log\":\"" << jsonEscape(state.pico_log)
         << "\",\"image_server_log\":\"" << jsonEscape(state.image_server_log) << "\"}";
  return output.str();
}

std::string serviceJson(const ServiceActionResult& result) {
  std::ostringstream output;
  output << "{\"ok\":" << (result.ok ? "true" : "false")
         << ",\"running\":" << (result.state.running ? "true" : "false")
         << ",\"image_server_running\":" << (result.state.image_server_running ? "true" : "false")
         << ",\"pico_pid\":" << result.state.pico_pid
         << ",\"image_server_pid\":" << result.state.image_server_pid
         << ",\"pico_dir\":\"" << jsonEscape(result.state.pico_dir)
         << "\",\"last_command\":\"" << jsonEscape(result.state.last_command)
         << "\",\"last_error\":\"" << jsonEscape(result.state.last_error)
         << "\",\"message\":\"" << jsonEscape(result.message) << "\"}";
  return output.str();
}

class ServiceManager {
 public:
  ServiceManager()
      : pico_process_("wbc_pico_teleop_cpp"),
        image_server_process_("image_server"),
        network_interface_(gNetworkInterface),
        teleop_name_(gTeleopName) {}

  ServiceActionResult start(const std::string& eef, const std::string& teleop_name = {}) {
    std::lock_guard<std::mutex> lock(mutex_);
    stopLocked();
    // Gracefully stop residual pico processes first (allows DEX1 to release and return to 801).
    const auto residual_pico = findPidsContaining(kPicoProcessNeedle);
    if (!residual_pico.empty()) {
      std::cerr << "[wbc_web] stopping " << residual_pico.size()
                << " residual wbc_pico_teleop_cpp process(es)" << std::endl;
      stopPidsGraceful(residual_pico, 2000);
    }

    if (wbc::web::isLocalPortListening(kWbcApiPort, 100)) {
      last_error_ = "端口 " + std::to_string(kWbcApiPort) +
                    " 仍被占用，请先停止旧的遥操作进程后重试";
      std::cerr << "[wbc_web] " << last_error_ << std::endl;
      return {false, last_error_, stateLocked()};
    }

    const std::string effective_name = teleop_name.empty() ? teleop_name_ : teleop_name;
    const std::string pico_dir = resolvePicoDir();
    const std::string image_server_dir = resolveImageServerDir();
    last_pico_dir_ = pico_dir;
    last_image_server_dir_ = image_server_dir;
    last_error_.clear();

    std::string error;
    const std::string pico_path = pico_dir + "/" + kPicoBinaryName;
    const std::vector<std::string> pico_args =
        wbc::web::buildPicoArgs(eef, network_interface_, effective_name);
    last_command_ = wbc::web::formatCommand(pico_path, pico_args);

    std::vector<std::pair<std::string, std::string>> env;
    if (!network_interface_.empty()) {
      env.emplace_back("WBC_NET_INTERFACE", network_interface_);
      env.emplace_back("WBC_NETWORK_INTERFACE", network_interface_);
    }
    if (!pico_process_.start({pico_path, pico_dir, kPicoLogPath, pico_args, 0, env, 250},
                             error)) {
      last_error_ = error;
      stopLocked();
      return {false, error, stateLocked()};
    }

    // Avoid reusing residual image_server instances (may hold stale args or USB nodes).
    const auto residual_image = findPidsContaining(kImageServerBinaryName);
    if (!residual_image.empty()) {
      std::cerr << "[wbc_web] stopping " << residual_image.size()
                << " residual image_server process(es)" << std::endl;
      stopPidsGraceful(residual_image, 2000);
    }

    std::vector<std::pair<std::string, std::string>> image_env;
    if (!network_interface_.empty()) {
      image_env.emplace_back("WBC_NETWORK_INTERFACE", network_interface_);
    }
    const std::string image_server_path = image_server_dir + "/" + kImageServerBinaryName;
    std::cerr << "[wbc_web] launching image_server: cwd=" << image_server_dir
              << " path=" << image_server_path
              << " net=" << (network_interface_.empty() ? "(auto)" : network_interface_)
              << " (independent of eef=" << eef << ")" << std::endl;
    std::string image_error;
    if (!image_server_process_.start({image_server_path,
                                      image_server_dir, kImageServerLogPath, {}, 5, image_env, 250},
                                     image_error)) {
      // Keep pico running if image_server fails to start; report warning instead.
      last_error_ = "image_server 未启动：" + image_error;
      std::cerr << "[wbc_web] warning: " << last_error_ << std::endl;
      const auto st = stateLocked();
      return {true,
              "遥操作已启动 (PID " + std::to_string(st.pico_pid) + ")，但 " + last_error_,
              st};
    }

    const auto st = stateLocked();
    return {true,
            "遥操作已启动 (PID " + std::to_string(st.pico_pid) + ", 命令: " + st.last_command + ")",
            st};
  }

  ServiceActionResult stop() {
    std::lock_guard<std::mutex> lock(mutex_);
    stopLocked();
    last_error_.clear();
    return {true, "服务已停止", stateLocked()};
  }

  ServiceState state() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stateLocked();
  }

 private:
  void stopLocked() {
    // Stop pico before image_server on shutdown.
    pico_process_.stop();
    image_server_process_.stop();
  }

  ServiceState stateLocked() const {
    const auto pico = pico_process_.state();
    const auto image_server = image_server_process_.state();
    return {pico.running,
            image_server.running,
            pico.pid,
            image_server.pid,
            last_pico_dir_,
            last_image_server_dir_,
            last_command_,
            last_error_,
            pico.last_log_path.empty() ? std::string(kPicoLogPath) : pico.last_log_path,
            image_server.last_log_path.empty() ? std::string(kImageServerLogPath)
                                               : image_server.last_log_path};
  }

  mutable std::mutex mutex_;
  ManagedProcess pico_process_;
  ManagedProcess image_server_process_;
  std::string network_interface_;
  std::string teleop_name_;
  std::string last_pico_dir_;
  std::string last_image_server_dir_;
  std::string last_command_;
  std::string last_error_;
};

bool encodeJpeg(const cv::Mat& image, std::vector<unsigned char>& output, int quality = 85) {
  if (image.empty()) {
    return false;
  }

  const std::vector<int> params{cv::IMWRITE_JPEG_QUALITY, quality};
  try {
    return cv::imencode(".jpg", image, output, params);
  } catch (const cv::Exception& e) {
    std::cerr << "JPEG encode failed: " << e.what() << std::endl;
    return false;
  }
}

std::vector<unsigned char> makePlaceholder(int width, int height, const std::string& title) {
  cv::Mat image(height, width, CV_8UC3, cv::Scalar(34, 38, 45));
  cv::rectangle(image, cv::Rect(0, 0, width, height), cv::Scalar(70, 78, 92), 6);

  const std::string line1 = title;
  const std::string line2 = "waiting for stream";
  const int font = cv::FONT_HERSHEY_SIMPLEX;
  const double scale1 = 1.0;
  const double scale2 = 0.75;
  const int thickness = 2;

  int baseline = 0;
  const auto size1 = cv::getTextSize(line1, font, scale1, thickness, &baseline);
  const auto size2 = cv::getTextSize(line2, font, scale2, thickness, &baseline);
  const int y1 = height / 2 - 20;
  const int y2 = height / 2 + 28;

  cv::putText(image, line1, cv::Point((width - size1.width) / 2, y1), font, scale1,
              cv::Scalar(238, 242, 247), thickness, cv::LINE_AA);
  cv::putText(image, line2, cv::Point((width - size2.width) / 2, y2), font, scale2,
              cv::Scalar(156, 166, 180), thickness, cv::LINE_AA);

  std::vector<unsigned char> encoded;
  encodeJpeg(image, encoded, 82);
  return encoded;
}

class FrameSlot {
 public:
  enum class WaitResult {
    NewFrame,
    TimeoutNoFrame,
    TimeoutStale,
    Stopped,
  };

  void update(std::vector<unsigned char> frame) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      frame_ = std::move(frame);
      ++version_;
      last_update_ = std::chrono::steady_clock::now();
    }
    cv_.notify_all();
  }

  WaitResult waitNext(uint64_t& seen_version, std::vector<unsigned char>& output,
                      std::chrono::milliseconds timeout) {
    std::unique_lock<std::mutex> lock(mutex_);
    cv_.wait_for(lock, timeout, [&] { return !g_running.load() || version_ != seen_version; });

    if (!g_running.load()) {
      return WaitResult::Stopped;
    }
    if (version_ != seen_version) {
      if (frame_.empty()) {
        // Cleared by clear(): prompt caller to show placeholder instead of stale frame.
        seen_version = version_;
        return WaitResult::TimeoutNoFrame;
      }
      output = frame_;
      seen_version = version_;
      return WaitResult::NewFrame;
    }
    return version_ == 0 ? WaitResult::TimeoutNoFrame : WaitResult::TimeoutStale;
  }

  // Drop current frame (e.g., stream disabled or head switched from stereo to single D435i).
  void clear() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      frame_.clear();
      ++version_;
      last_update_ = std::chrono::steady_clock::now();
    }
    cv_.notify_all();
  }

  void notifyStop() {
    cv_.notify_all();
  }

  // True if a new frame arrived within `age`.
  bool updatedWithin(std::chrono::milliseconds age) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return version_ != 0 && std::chrono::steady_clock::now() - last_update_ < age;
  }

 private:
  mutable std::mutex mutex_;
  std::condition_variable cv_;
  std::vector<unsigned char> frame_;
  uint64_t version_ = 0;
  std::chrono::steady_clock::time_point last_update_{};
};

// Preview-relevant fields from image_server /api/camera/status.
// head_type: stereo (USB stereo on 5556, split L/R) / d435i (single RGB on 5562) / none
// wrist_type: d405 / rgb (both on 5557/5558) / none
struct CameraLayoutInfo {
  bool reachable = false;  // True when image_server exposes the camera management API
  std::string head_type;
  std::string wrist_type;
  std::string mode;
};

// Active camera layout updated by CameraLayoutMonitor; ZMQ subscribers check it to gate ports.
// reachable=false indicates legacy image_server without the API, so all ports stay enabled.
class CameraLayoutState {
 public:
  void set(const CameraLayoutInfo& info) {
    std::lock_guard<std::mutex> lock(mutex_);
    info_ = info;
  }

  CameraLayoutInfo get() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return info_;
  }

 private:
  mutable std::mutex mutex_;
  CameraLayoutInfo info_;
};

// Polls image_server camera layout and clears frame slots inactive in the current mode:
//   head=d435i uses single frame (5562) and clears head_right; head=none clears both;
//   wrist=none clears both wrist slots; mode changes clear stale frames first.
// Keeps legacy multi-port behavior when the camera API is unreachable.
class CameraLayoutMonitor {
 public:
  CameraLayoutMonitor(CameraLayoutState& layout, FrameSlot& head_left, FrameSlot& head_right,
                      FrameSlot& wrist_left, FrameSlot& wrist_right, FrameSlot& head_depth,
                      FrameSlot& left_depth, FrameSlot& right_depth)
      : layout_(layout),
        head_left_(head_left),
        head_right_(head_right),
        wrist_left_(wrist_left),
        wrist_right_(wrist_right),
        head_depth_(head_depth),
        left_depth_(left_depth),
        right_depth_(right_depth) {}

  ~CameraLayoutMonitor() { stop(); }

  void start() { thread_ = std::thread(&CameraLayoutMonitor::run, this); }

  void stop() { running_.store(false); }

  void join() {
    if (thread_.joinable()) {
      thread_.join();
    }
  }

  // Query and apply immediately (called after switching camera mode via wbc_web).
  void refresh() {
    std::lock_guard<std::mutex> lock(refresh_mutex_);
    apply(queryLayout());
  }

 private:
  static CameraLayoutInfo queryLayout() {
    CameraLayoutInfo info;
    httplib::Client client(gCameraApiHost, gCameraApiPort);
    client.set_connection_timeout(1, 0);
    client.set_read_timeout(3, 0);
    const auto result = client.Get("/api/camera/status");
    if (!result || result->status != 200) {
      return info;
    }
    try {
      const auto json = nlohmann::json::parse(result->body);
      info.reachable = true;
      info.head_type = json.value("head_type", std::string());
      info.wrist_type = json.value("wrist_type", std::string());
      info.mode = json.value("mode", std::string());
    } catch (const std::exception&) {
      info.reachable = false;
    }
    return info;
  }

  void apply(const CameraLayoutInfo& layout) {
    const CameraLayoutInfo previous = layout_.get();
    layout_.set(layout);
    if (!layout.reachable) {
      // Legacy image_server without camera API: keep multi-port behavior and do not clear slots.
      return;
    }

    // Also clear once on first successful fetch to drop any stale startup frames.
    const bool head_changed = !previous.reachable || layout.head_type != previous.head_type;
    const bool wrist_changed = !previous.reachable || layout.wrist_type != previous.wrist_type;

    if (head_changed) {
      // Head source changed (5556 stereo / 5562 single / none): clear stale frames.
      head_left_.clear();
      head_right_.clear();
    }
    if (layout.head_type == "none") {
      // No head camera: keep both slots cleared so placeholders are shown.
      head_left_.clear();
      head_right_.clear();
    } else if (layout.head_type == "d435i") {
      // Single-view D435i head (5562 feeds head_left); no head_right stream.
      head_right_.clear();
    }

    if (wrist_changed || layout.wrist_type == "none") {
      wrist_left_.clear();
      wrist_right_.clear();
    }

    // Depth previews (5559/5560/5561) exist only for D435i head / D405 wrists; clear on mode switch.
    if (head_changed || layout.head_type != "d435i") {
      head_depth_.clear();
    }
    if (wrist_changed || layout.wrist_type != "d405") {
      left_depth_.clear();
      right_depth_.clear();
    }
  }

  void run() {
    lowerCurrentThreadPriority("camera-layout");
    // Avoid polling too fast: /api/camera/status re-enumerates cameras via get_realsense.
    constexpr int kPollSteps = 25;  // 25 × 200 ms = 5 s
    while (g_running.load() && running_.load()) {
      refresh();
      for (int i = 0; i < kPollSteps && g_running.load() && running_.load(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
      }
    }
  }

  CameraLayoutState& layout_;
  FrameSlot& head_left_;
  FrameSlot& head_right_;
  FrameSlot& wrist_left_;
  FrameSlot& wrist_right_;
  FrameSlot& head_depth_;
  FrameSlot& left_depth_;
  FrameSlot& right_depth_;
  std::mutex refresh_mutex_;
  std::atomic<bool> running_{true};
  std::thread thread_;
};

class ZmqSubscriber {
 public:
  enum class Mode {
    DirectJpeg,
    SplitHead,
    SplitCombined,
  };

  // Empty accept means unconditional; returning false drops frames inactive in the current camera mode.
  ZmqSubscriber(void* context, std::string name, std::string endpoint, Mode mode,
                FrameSlot& primary, FrameSlot* secondary = nullptr, FrameSlot* tertiary = nullptr,
                FrameSlot* quaternary = nullptr, std::function<bool()> accept = {})
      : context_(context),
        name_(std::move(name)),
        endpoint_(std::move(endpoint)),
        mode_(mode),
        primary_(primary),
        secondary_(secondary),
        tertiary_(tertiary),
        quaternary_(quaternary),
        accept_(std::move(accept)) {}

  void start() {
    thread_ = std::thread(&ZmqSubscriber::run, this);
  }

  void stop() {
    running_.store(false);
  }

  void join() {
    if (thread_.joinable()) {
      thread_.join();
    }
  }

 private:
  void run() {
    lowerCurrentThreadPriority(name_);
    void* socket = zmq_socket(context_, ZMQ_SUB);
    if (!socket) {
      std::cerr << name_ << ": create SUB socket failed: " << zmqError() << std::endl;
      return;
    }

    setZmqIntOpt(socket, ZMQ_CONFLATE, 1);
    setZmqIntOpt(socket, ZMQ_RCVHWM, 1);
    setZmqIntOpt(socket, ZMQ_LINGER, 0);

    if (zmq_setsockopt(socket, ZMQ_SUBSCRIBE, "", 0) != 0) {
      std::cerr << name_ << ": subscribe failed: " << zmqError() << std::endl;
      zmq_close(socket);
      return;
    }

    if (zmq_connect(socket, endpoint_.c_str()) != 0) {
      std::cerr << name_ << ": connect " << endpoint_ << " failed: " << zmqError() << std::endl;
      zmq_close(socket);
      return;
    }

    std::cout << name_ << ": connected to " << endpoint_ << std::endl;

    int frame_count = 0;
    int dropped_frame_count = 0;
    auto last_report = std::chrono::steady_clock::now();

    while (g_running.load() && running_.load()) {
      zmq_pollitem_t item{socket, 0, ZMQ_POLLIN, 0};
      const int poll_rc = zmq_poll(&item, 1, 100);
      if (poll_rc < 0) {
        if (zmq_errno() == ETERM) {
          break;
        }
        std::cerr << name_ << ": zmq_poll failed: " << zmqError() << std::endl;
        continue;
      }
      if (!(item.revents & ZMQ_POLLIN)) {
        continue;
      }

      std::vector<unsigned char> buffer;
      if (!receivePayload(socket, buffer)) {
        if (zmq_errno() == ETERM) {
          break;
        }
        continue;
      }
      if (buffer.empty()) {
        ++dropped_frame_count;
        continue;
      }

      if (processFrame(std::move(buffer))) {
        ++frame_count;
      } else {
        ++dropped_frame_count;
      }

      const auto now = std::chrono::steady_clock::now();
      if (now - last_report >= std::chrono::seconds(5)) {
        std::cout << name_ << ": received " << frame_count << " frames" << std::endl;
        if (dropped_frame_count > 0) {
          std::cout << name_ << ": dropped " << dropped_frame_count << " empty/invalid frames"
                    << std::endl;
        }
        last_report = now;
      }
    }

    zmq_close(socket);
    std::cout << name_ << ": stopped" << std::endl;
  }

  bool receivePayload(void* socket, std::vector<unsigned char>& payload) {
    payload.clear();
    bool received_any_part = false;

    while (g_running.load() && running_.load()) {
      zmq_msg_t msg;
      zmq_msg_init(&msg);
      const int recv_rc = zmq_msg_recv(&msg, socket, ZMQ_DONTWAIT);
      if (recv_rc < 0) {
        zmq_msg_close(&msg);
        if (zmq_errno() == EAGAIN && received_any_part) {
          return !payload.empty();
        }
        if (zmq_errno() != EAGAIN && zmq_errno() != ETERM) {
          std::cerr << name_ << ": recv failed: " << zmqError() << std::endl;
        }
        return false;
      }

      received_any_part = true;
      const size_t size = zmq_msg_size(&msg);
      const bool more = zmq_msg_more(&msg) != 0;
      if (size > 0) {
        std::vector<unsigned char> part(size);
        std::memcpy(part.data(), zmq_msg_data(&msg), size);
        if (payload.empty() || looksLikeJpeg(part) || !looksLikeJpeg(payload)) {
          payload = std::move(part);
        }
      }
      zmq_msg_close(&msg);

      if (!more) {
        break;
      }
    }

    return received_any_part;
  }

  static bool looksLikeJpeg(const std::vector<unsigned char>& data) {
    return data.size() >= 2 && data[0] == 0xff && data[1] == 0xd8;
  }

  bool processFrame(std::vector<unsigned char> jpeg) {
    if (jpeg.empty()) {
      return false;
    }
    if (accept_ && !accept_()) {
      return false;
    }

    if (mode_ == Mode::DirectJpeg) {
      primary_.update(std::move(jpeg));
      return true;
    }

    cv::Mat image;
    try {
      image = cv::imdecode(jpeg, cv::IMREAD_COLOR);
    } catch (const cv::Exception& e) {
      std::cerr << name_ << ": JPEG decode exception, bytes=" << jpeg.size()
                << ", error=" << e.what() << std::endl;
      return false;
    }

    if (image.empty()) {
      std::cerr << name_ << ": JPEG decode failed, bytes=" << jpeg.size() << std::endl;
      return false;
    }
    if (image.cols < 2 || image.rows < 1) {
      std::cerr << name_ << ": invalid image size " << image.cols << "x" << image.rows << std::endl;
      return false;
    }

    if (mode_ == Mode::SplitHead) {
      return processHeadFrame(image);
    }
    return processCombinedFrame(image);
  }

  bool processHeadFrame(const cv::Mat& image) {
    const int half_width = image.cols / 2;
    const cv::Rect left_roi(0, 0, half_width, image.rows);
    const cv::Rect right_roi(half_width, 0, image.cols - half_width, image.rows);

    std::vector<unsigned char> left_jpeg;
    std::vector<unsigned char> right_jpeg;
    if (!encodeJpeg(image(left_roi), left_jpeg) || !encodeJpeg(image(right_roi), right_jpeg)) {
      std::cerr << name_ << ": split JPEG encode failed" << std::endl;
      return false;
    }

    primary_.update(std::move(left_jpeg));
    if (secondary_) {
      secondary_->update(std::move(right_jpeg));
    }
    return true;
  }

  bool processCombinedFrame(const cv::Mat& image) {
    if (!secondary_ || !tertiary_ || !quaternary_) {
      std::cerr << name_ << ": combined stream slots are not configured" << std::endl;
      return false;
    }
    if (image.cols < 4 || image.rows < 1) {
      std::cerr << name_ << ": invalid combined image size " << image.cols << "x" << image.rows
                << std::endl;
      return false;
    }

    const int quarter_width = image.cols / 4;
    const cv::Rect head_left_roi(0, 0, quarter_width, image.rows);
    const cv::Rect head_right_roi(quarter_width, 0, quarter_width, image.rows);
    const cv::Rect wrist_left_roi(quarter_width * 2, 0, quarter_width, image.rows);
    const cv::Rect wrist_right_roi(quarter_width * 3, 0, image.cols - quarter_width * 3,
                                   image.rows);

    std::vector<unsigned char> head_left_jpeg;
    std::vector<unsigned char> head_right_jpeg;
    std::vector<unsigned char> wrist_left_jpeg;
    std::vector<unsigned char> wrist_right_jpeg;
    if (!encodeJpeg(image(head_left_roi), head_left_jpeg) ||
        !encodeJpeg(image(head_right_roi), head_right_jpeg) ||
        !encodeJpeg(image(wrist_left_roi), wrist_left_jpeg) ||
        !encodeJpeg(image(wrist_right_roi), wrist_right_jpeg)) {
      std::cerr << name_ << ": combined JPEG split encode failed" << std::endl;
      return false;
    }

    primary_.update(std::move(head_left_jpeg));
    secondary_->update(std::move(head_right_jpeg));
    tertiary_->update(std::move(wrist_left_jpeg));
    quaternary_->update(std::move(wrist_right_jpeg));
    return true;
  }

  void* context_ = nullptr;
  std::string name_;
  std::string endpoint_;
  Mode mode_;
  FrameSlot& primary_;
  FrameSlot* secondary_ = nullptr;
  FrameSlot* tertiary_ = nullptr;
  FrameSlot* quaternary_ = nullptr;
  std::function<bool()> accept_;
  std::atomic<bool> running_{true};
  std::thread thread_;
};

template <typename T, void (*FreeFunc)(T*)>
using OpenSslPtr = std::unique_ptr<T, decltype(FreeFunc)>;

void addExtension(X509* cert, int nid, const std::string& value) {
  X509V3_CTX ctx;
  X509V3_set_ctx_nodb(&ctx);
  X509V3_set_ctx(&ctx, cert, cert, nullptr, nullptr, 0);
  X509_EXTENSION* ext = X509V3_EXT_conf_nid(nullptr, &ctx, nid, value.c_str());
  if (!ext) {
    throw std::runtime_error("failed to create X509 extension");
  }
  X509_add_ext(cert, ext, -1);
  X509_EXTENSION_free(ext);
}

std::string bioToString(BIO* bio) {
  BUF_MEM* mem = nullptr;
  BIO_get_mem_ptr(bio, &mem);
  if (!mem || !mem->data || mem->length == 0) {
    return {};
  }
  return std::string(mem->data, mem->length);
}

struct PemBundle {
  std::string cert;
  std::string key;
};

PemBundle createSelfSignedCertificate() {
  OpenSslPtr<EVP_PKEY, EVP_PKEY_free> pkey(nullptr, EVP_PKEY_free);
  OpenSslPtr<EVP_PKEY_CTX, EVP_PKEY_CTX_free> pkey_ctx(EVP_PKEY_CTX_new_id(EVP_PKEY_RSA, nullptr),
                                                       EVP_PKEY_CTX_free);
  if (!pkey_ctx || EVP_PKEY_keygen_init(pkey_ctx.get()) <= 0 ||
      EVP_PKEY_CTX_set_rsa_keygen_bits(pkey_ctx.get(), 2048) <= 0) {
    throw std::runtime_error("failed to initialize RSA key generation");
  }

  EVP_PKEY* raw_key = nullptr;
  if (EVP_PKEY_keygen(pkey_ctx.get(), &raw_key) <= 0) {
    throw std::runtime_error("failed to generate RSA key");
  }
  pkey.reset(raw_key);

  OpenSslPtr<X509, X509_free> cert(X509_new(), X509_free);
  if (!cert) {
    throw std::runtime_error("failed to allocate X509 certificate");
  }

  X509_set_version(cert.get(), 2);
  ASN1_INTEGER_set(
      X509_get_serialNumber(cert.get()),
      static_cast<long>(std::chrono::system_clock::now().time_since_epoch().count() & 0x7fffffff));
  X509_gmtime_adj(X509_get_notBefore(cert.get()), 0);
  X509_gmtime_adj(X509_get_notAfter(cert.get()), 365L * 24L * 60L * 60L);
  X509_set_pubkey(cert.get(), pkey.get());

  X509_NAME* name = X509_get_subject_name(cert.get());
  X509_NAME_add_entry_by_txt(name, "C", MBSTRING_ASC, reinterpret_cast<const unsigned char*>("CN"),
                             -1, -1, 0);
  X509_NAME_add_entry_by_txt(name, "O", MBSTRING_ASC,
                             reinterpret_cast<const unsigned char*>("Unitree"), -1, -1, 0);
  X509_NAME_add_entry_by_txt(name, "CN", MBSTRING_ASC,
                             reinterpret_cast<const unsigned char*>("Unitree WBC Web"), -1, -1, 0);
  X509_set_issuer_name(cert.get(), name);

  std::set<std::string> san_items{"DNS:localhost", "IP:127.0.0.1"};
  for (const auto& ip : localIPv4Addresses()) {
    san_items.insert("IP:" + ip);
  }

  std::ostringstream san;
  bool first = true;
  for (const auto& item : san_items) {
    if (!first) {
      san << ",";
    }
    first = false;
    san << item;
  }

  addExtension(cert.get(), NID_basic_constraints, "CA:FALSE");
  addExtension(cert.get(), NID_key_usage, "digitalSignature,keyEncipherment");
  addExtension(cert.get(), NID_ext_key_usage, "serverAuth");
  addExtension(cert.get(), NID_subject_alt_name, san.str());

  if (X509_sign(cert.get(), pkey.get(), EVP_sha256()) <= 0) {
    throw std::runtime_error("failed to sign X509 certificate");
  }

  std::unique_ptr<BIO, decltype(&BIO_free)> cert_bio(BIO_new(BIO_s_mem()), BIO_free);
  std::unique_ptr<BIO, decltype(&BIO_free)> key_bio(BIO_new(BIO_s_mem()), BIO_free);
  if (!cert_bio || !key_bio || PEM_write_bio_X509(cert_bio.get(), cert.get()) != 1 ||
      PEM_write_bio_PrivateKey(key_bio.get(), pkey.get(), nullptr, nullptr, 0, nullptr, nullptr) !=
          1) {
    throw std::runtime_error("failed to serialize certificate");
  }

  return {bioToString(cert_bio.get()), bioToString(key_bio.get())};
}

bool writeMjpegFrame(httplib::DataSink& sink, const std::vector<unsigned char>& jpeg) {
  if (jpeg.empty()) {
    return true;
  }

  std::ostringstream header;
  header << "--" << kMjpegBoundary << "\r\n"
         << "Content-Type: image/jpeg\r\n"
         << "Content-Length: " << jpeg.size() << "\r\n"
         << "Cache-Control: no-cache\r\n\r\n";
  const std::string header_text = header.str();

  return sink.write(header_text.data(), header_text.size()) &&
         sink.write(reinterpret_cast<const char*>(jpeg.data()), jpeg.size()) &&
         sink.write("\r\n", 2);
}

template <typename ServerT>
void addStreamRoute(ServerT& server, const std::string& path, FrameSlot& slot,
                    std::vector<unsigned char> placeholder) {
  server.Get(path, [&slot, placeholder = std::move(placeholder)](const httplib::Request&,
                                                                 httplib::Response& res) {
    res.set_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
    res.set_header("Pragma", "no-cache");
    res.set_chunked_content_provider(
        std::string("multipart/x-mixed-replace; boundary=") + kMjpegBoundary,
        [&slot, placeholder](size_t, httplib::DataSink& sink) mutable {
          uint64_t seen_version = 0;
          while (g_running.load()) {
            std::vector<unsigned char> jpeg;
            const auto result = slot.waitNext(seen_version, jpeg, std::chrono::milliseconds(1000));
            if (result == FrameSlot::WaitResult::Stopped) {
              break;
            }
            if (result == FrameSlot::WaitResult::NewFrame) {
              if (!writeMjpegFrame(sink, jpeg)) {
                return false;
              }
            } else if (result == FrameSlot::WaitResult::TimeoutNoFrame) {
              if (!writeMjpegFrame(sink, placeholder)) {
                return false;
              }
            }
          }
          sink.done();
          return true;
        });
  });
}

const char* indexHtml() { return wbc::web::kIndexHtml; }

void printAccessUrls() {
  std::cout << "HTTPS server listening on port " << kWebPort << std::endl;
  std::cout << "Open this page from LAN browsers:" << std::endl;
  for (const auto& ip : localIPv4Addresses()) {
    std::cout << "  https://" << ip << ":" << kWebPort << std::endl;
  }
  std::cout << "  https://127.0.0.1:" << kWebPort << std::endl;
}

}  // namespace

int main(int argc, char** argv) {
  std::signal(SIGINT, handleSignal);
  std::signal(SIGTERM, handleSignal);
  cv::setNumThreads(1);

  std::string startup_error;
  if (!parseArguments(argc, argv, startup_error)) {
    std::cerr << startup_error << std::endl;
    return 2;
  }

  FrameSlot head_left;
  FrameSlot head_right;
  FrameSlot wrist_left;
  FrameSlot wrist_right;
  FrameSlot head_depth;
  FrameSlot wrist_left_depth;
  FrameSlot wrist_right_depth;
  CameraLayoutState camera_layout;
  BandwidthMeter bandwidth_meter;
  ServiceManager service_manager;
  AsyncExecutor status_executor("status");
  AsyncExecutor wbc_status_executor("wbc-status-api");
  AsyncExecutor wbc_command_executor("wbc-command-api");
  AsyncExecutor service_executor("service");

  void* zmq_context = zmq_ctx_new();
  if (!zmq_context) {
    std::cerr << "zmq_ctx_new failed: " << zmqError() << std::endl;
    return 1;
  }

  // Gate ports using image_server /api/camera/status; accept all when API is unreachable (legacy).
  auto head_is_stereo = [&camera_layout] {
    const auto layout = camera_layout.get();
    return !layout.reachable || layout.head_type == "stereo";
  };
  auto head_is_d435i = [&camera_layout] {
    const auto layout = camera_layout.get();
    return !layout.reachable || layout.head_type == "d435i";
  };
  auto wrist_present = [&camera_layout] {
    const auto layout = camera_layout.get();
    return !layout.reachable || layout.wrist_type != "none";
  };
  auto wrist_is_d405 = [&camera_layout] {
    const auto layout = camera_layout.get();
    return !layout.reachable || layout.wrist_type == "d405";
  };

  std::vector<std::unique_ptr<ZmqSubscriber>> subscribers;
  // 5555 legacy combined strip: only used on old devices without single-stream 5556.
  subscribers.emplace_back(std::make_unique<ZmqSubscriber>(
      zmq_context, "combined", endpointFor(kCombinedPort), ZmqSubscriber::Mode::SplitCombined,
      head_left, &head_right, &wrist_left, &wrist_right, head_is_stereo));
  // 5556 stereo head: split into head_left / head_right.
  subscribers.emplace_back(std::make_unique<ZmqSubscriber>(
      zmq_context, "head", endpointFor(kHeadPort), ZmqSubscriber::Mode::SplitHead, head_left,
      &head_right, nullptr, nullptr, head_is_stereo));
  // 5562 D435i single head RGB: feeds head_left directly (head_right cleared by monitor).
  subscribers.emplace_back(std::make_unique<ZmqSubscriber>(
      zmq_context, "head_single", endpointFor(kHeadSinglePort), ZmqSubscriber::Mode::DirectJpeg,
      head_left, nullptr, nullptr, nullptr, head_is_d435i));
  subscribers.emplace_back(std::make_unique<ZmqSubscriber>(
      zmq_context, "wrist_left", endpointFor(kWristLeftPort), ZmqSubscriber::Mode::DirectJpeg,
      wrist_left, nullptr, nullptr, nullptr, wrist_present));
  subscribers.emplace_back(std::make_unique<ZmqSubscriber>(
      zmq_context, "wrist_right", endpointFor(kWristRightPort), ZmqSubscriber::Mode::DirectJpeg,
      wrist_right, nullptr, nullptr, nullptr, wrist_present));
  // Depth visualizations (preview only): 5559 head D435i, 5560/5561 left/right wrist D405.
  subscribers.emplace_back(std::make_unique<ZmqSubscriber>(
      zmq_context, "head_depth", endpointFor(kHeadDepthPort), ZmqSubscriber::Mode::DirectJpeg,
      head_depth, nullptr, nullptr, nullptr, head_is_d435i));
  subscribers.emplace_back(std::make_unique<ZmqSubscriber>(
      zmq_context, "left_depth", endpointFor(kWristLeftDepthPort), ZmqSubscriber::Mode::DirectJpeg,
      wrist_left_depth, nullptr, nullptr, nullptr, wrist_is_d405));
  subscribers.emplace_back(std::make_unique<ZmqSubscriber>(
      zmq_context, "right_depth", endpointFor(kWristRightDepthPort), ZmqSubscriber::Mode::DirectJpeg,
      wrist_right_depth, nullptr, nullptr, nullptr, wrist_is_d405));

  for (auto& subscriber : subscribers) {
    subscriber->start();
  }

  CameraLayoutMonitor camera_layout_monitor(camera_layout, head_left, head_right, wrist_left,
                                            wrist_right, head_depth, wrist_left_depth,
                                            wrist_right_depth);
  camera_layout_monitor.start();

  bool startup_ok = true;
  PemBundle pem;
  try {
    pem = createSelfSignedCertificate();
  } catch (const std::exception& e) {
    std::cerr << "failed to create HTTPS certificate: " << e.what() << std::endl;
    startup_ok = false;
    g_running.store(false);
  }

  httplib::SSLServer server(httplib::SSLServer::PemMemory{
      pem.cert.c_str(),
      pem.cert.size(),
      pem.key.c_str(),
      pem.key.size(),
      nullptr,
      0,
      nullptr,
  });

  if (!server.is_valid()) {
    std::cerr << "failed to initialize HTTPS server" << std::endl;
    startup_ok = false;
    g_running.store(false);
  }

  // Raise thread pool limit so concurrent MJPEG streams do not starve status/stop endpoints.
  server.new_task_queue = [] { return new httplib::ThreadPool(32); };

  if (g_running.load()) {
    server.set_tcp_nodelay(true);
    server.set_read_timeout(5, 0);
    server.set_write_timeout(5, 0);
    server.set_idle_interval(0, 100000);

    server.Get("/", [](const httplib::Request&, httplib::Response& res) {
      res.set_content(indexHtml(), "text/html; charset=utf-8");
    });

    server.Get("/api/bandwidth", [&bandwidth_meter, &status_executor](const httplib::Request&,
                                                                      httplib::Response& res) {
      res.set_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
      res.set_header("Pragma", "no-cache");
      try {
        const auto body = status_executor.call(
            [&bandwidth_meter] { return bandwidthSampleJson(bandwidth_meter.sample()); });
        res.set_content(body, "application/json; charset=utf-8");
      } catch (const std::exception& e) {
        res.status = 500;
        res.set_content(std::string("{\"error\":\"") + jsonEscape(e.what()) + "\"}",
                        "application/json; charset=utf-8");
      }
    });

    server.Get("/api/disk", [&status_executor](const httplib::Request&, httplib::Response& res) {
      res.set_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
      res.set_header("Pragma", "no-cache");
      try {
        const auto body = status_executor.call([] { return diskSampleJson(rootDiskSample()); });
        res.set_content(body, "application/json; charset=utf-8");
      } catch (const std::exception& e) {
        res.status = 500;
        res.set_content(std::string("{\"error\":\"") + jsonEscape(e.what()) + "\"}",
                        "application/json; charset=utf-8");
      }
    });

    server.Get("/api/service/status", [&service_executor, &service_manager](
                                          const httplib::Request&, httplib::Response& res) {
      res.set_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
      res.set_header("Pragma", "no-cache");
      try {
        const auto body = service_executor.call(
            [&service_manager] { return serviceStateJson(service_manager.state()); });
        res.set_content(body, "application/json; charset=utf-8");
      } catch (const std::exception& e) {
        res.status = 500;
        res.set_content(std::string("{\"error\":\"") + jsonEscape(e.what()) + "\"}",
                        "application/json; charset=utf-8");
      }
    });

    server.Post("/api/service/start", [&service_executor, &service_manager](
                                          const httplib::Request& req, httplib::Response& res) {
      std::string eef = extractJsonStringField(req.body, "eef");
      if (eef.empty()) {
        eef = "brainco";
      }
      const std::string teleop_name = extractJsonStringField(req.body, "name");
      if (!isValidEef(eef)) {
        ServiceActionResult result;
        result.ok = false;
        result.message = "不支持的末端类型: " + eef;
        result.state = service_manager.state();
        res.status = 400;
        res.set_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
        res.set_header("Pragma", "no-cache");
        res.set_content(serviceJson(result), "application/json; charset=utf-8");
        return;
      }
      if (!wbc::web::isValidTeleopName(teleop_name)) {
        ServiceActionResult result;
        result.ok = false;
        result.message = "不支持的遥操模式 --name: " + teleop_name;
        result.state = service_manager.state();
        res.status = 400;
        res.set_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
        res.set_header("Pragma", "no-cache");
        res.set_content(serviceJson(result), "application/json; charset=utf-8");
        return;
      }

      res.set_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
      res.set_header("Pragma", "no-cache");
      try {
        const auto result = service_executor.call(
            [&service_manager, eef, teleop_name] { return service_manager.start(eef, teleop_name); });
        res.status = result.ok ? 200 : 500;
        res.set_content(serviceJson(result), "application/json; charset=utf-8");
      } catch (const std::exception& e) {
        res.status = 500;
        res.set_content(std::string("{\"ok\":false,\"message\":\"") + jsonEscape(e.what()) + "\"}",
                        "application/json; charset=utf-8");
      }
    });

    server.Post("/api/service/stop", [&service_executor, &service_manager](const httplib::Request&,
                                                                           httplib::Response& res) {
      res.set_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
      res.set_header("Pragma", "no-cache");
      try {
        const auto result =
            service_executor.call([&service_manager] { return service_manager.stop(); });
        res.status = result.ok ? 200 : 500;
        res.set_content(serviceJson(result), "application/json; charset=utf-8");
      } catch (const std::exception& e) {
        res.status = 500;
        res.set_content(std::string("{\"ok\":false,\"message\":\"") + jsonEscape(e.what()) + "\"}",
                        "application/json; charset=utf-8");
      }
    });

    server.Get("/api/wbc/get_fsm", [&wbc_status_executor](const httplib::Request&,
                                                          httplib::Response& res) {
      setWbcApiResponse(wbc_status_executor.call([] { return proxyWbcGet("get_fsm"); }), res);
    });

    server.Get("/api/wbc/get_record_state",
               [&wbc_status_executor](const httplib::Request&, httplib::Response& res) {
                 setWbcApiResponse(
                     wbc_status_executor.call([] { return proxyWbcGet("get_record_state"); }), res);
               });

    server.Post("/api/wbc/switch_fsm",
                [&wbc_command_executor](const httplib::Request& req, httplib::Response& res) {
                  const std::string body = req.body;
                  setWbcApiResponse(wbc_command_executor.call([body] {
                    return proxyWbcPost("switch_fsm", body, "application/json");
                  }),
                                    res);
                });

    server.Post(
        "/api/wbc/pause", [&wbc_command_executor](const httplib::Request&, httplib::Response& res) {
          setWbcApiResponse(wbc_command_executor.call([] { return proxyWbcPost("pause"); }), res);
        });

    server.Post("/api/wbc/record", [&wbc_command_executor](const httplib::Request&,
                                                           httplib::Response& res) {
      setWbcApiResponse(wbc_command_executor.call([] { return proxyWbcPost("record"); }), res);
    });

    addStreamRoute(server, "/stream/head_left", head_left, makePlaceholder(640, 480, "head left"));
    addStreamRoute(server, "/stream/head_right", head_right,
                   makePlaceholder(640, 480, "head right"));
    addStreamRoute(server, "/stream/wrist_left", wrist_left,
                   makePlaceholder(640, 480, "wrist left"));
    addStreamRoute(server, "/stream/wrist_right", wrist_right,
                   makePlaceholder(640, 480, "wrist right"));
    // Depth visualizations (preview only, not recorded); shows placeholder if depth_preview is disabled.
    addStreamRoute(server, "/stream/head_depth", head_depth,
                   makePlaceholder(640, 480, "head depth"));
    addStreamRoute(server, "/stream/wrist_left_depth", wrist_left_depth,
                   makePlaceholder(640, 480, "wrist left depth"));
    addStreamRoute(server, "/stream/wrist_right_depth", wrist_right_depth,
                   makePlaceholder(640, 480, "wrist right depth"));

    // Proxy image_server /api/camera/* verbatim (including query string and body).
    server.Get("/api/camera/status", [&status_executor](const httplib::Request&,
                                                        httplib::Response& res) {
      setCameraApiResponse(status_executor.call([] { return forwardCameraApi(false, "/api/camera/status"); }),
                           res);
    });
    server.Get("/api/camera/modes", [&status_executor](const httplib::Request&,
                                                       httplib::Response& res) {
      setCameraApiResponse(status_executor.call([] { return forwardCameraApi(false, "/api/camera/modes"); }),
                           res);
    });
    server.Get("/api/camera/rotation", [&status_executor](const httplib::Request&,
                                                          httplib::Response& res) {
      setCameraApiResponse(
          status_executor.call([] { return forwardCameraApi(false, "/api/camera/rotation"); }), res);
    });
    // Read-only endpoint with query string (camera=head|left|right, kind=rgb|depth).
    server.Get("/api/camera/depth.meta", [&status_executor](const httplib::Request& req,
                                                            httplib::Response& res) {
      const std::string target = req.target;
      setCameraApiResponse(
          status_executor.call([target] { return forwardCameraApi(false, target); }), res);
    });
    // /api/camera/preview returns binary JPEG; forward raw bytes instead of using the text proxy.
    server.Get("/api/camera/preview", [](const httplib::Request& req, httplib::Response& res) {
      auto client = makeCameraApiClient();
      const auto result = client.Get(req.target);
      res.set_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
      res.set_header("Pragma", "no-cache");
      if (!result) {
        res.status = 502;
        res.set_content(R"({"ok":false,"error":"image_server camera api request failed"})",
                        "application/json; charset=utf-8");
        return;
      }
      res.status = result->status;
      for (const char* key : {"X-Capture-Ns", "X-Device-Timestamp-Ms", "X-Frame-Number"}) {
        const std::string value = result->get_header_value(key, "");
        if (!value.empty()) {
          res.set_header(key, value);
        }
      }
      res.set_content(result->body,
                      result->get_header_value("Content-Type", "image/jpeg"));
    });
    server.Post("/api/camera/mode", [&wbc_command_executor, &camera_layout_monitor](
                                        const httplib::Request& req, httplib::Response& res) {
      const std::string body = req.body;
      const CameraApiResponse api_response = wbc_command_executor.call([body] {
        return forwardCameraApi(true, "/api/camera/mode", body, "application/json");
      });
      setCameraApiResponse(api_response, res);
      if (api_response.status == 200) {
        // Refresh layout immediately after a successful camera mode switch.
        camera_layout_monitor.refresh();
      }
    });
    server.Post("/api/camera/swap", [&wbc_command_executor, &camera_layout_monitor](
                                        const httplib::Request&, httplib::Response& res) {
      setCameraApiResponse(
          wbc_command_executor.call([] { return forwardCameraApi(true, "/api/camera/swap"); }), res);
      camera_layout_monitor.refresh();
    });
    server.Post("/api/camera/rotation", [&wbc_command_executor](const httplib::Request& req,
                                                               httplib::Response& res) {
      const std::string body = req.body;
      setCameraApiResponse(
          wbc_command_executor.call([body] {
            return forwardCameraApi(true, "/api/camera/rotation", body, "application/json");
          }),
          res);
    });
    server.Post("/api/camera/rotation_mode", [&wbc_command_executor](const httplib::Request& req,
                                                                    httplib::Response& res) {
      const std::string body = req.body;
      setCameraApiResponse(
          wbc_command_executor.call([body] {
            return forwardCameraApi(true, "/api/camera/rotation_mode", body, "application/json");
          }),
          res);
    });
  }

  std::atomic<bool> listen_finished{false};
  std::atomic<bool> listen_ok{false};
  std::thread server_thread;

  if (g_running.load()) {
    server_thread = std::thread([&] {
      printAccessUrls();
      listen_ok.store(server.listen(kBindHost, kWebPort));
      listen_finished.store(true);
      if (g_running.load()) {
        std::cerr << "HTTPS server stopped or failed to listen on port " << kWebPort << std::endl;
      }
    });
  }

  std::this_thread::sleep_for(std::chrono::milliseconds(250));
  if (listen_finished.load() && !listen_ok.load()) {
    g_running.store(false);
  }

  while (g_running.load()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  server.stop();
  camera_layout_monitor.stop();
  head_left.notifyStop();
  head_right.notifyStop();
  wrist_left.notifyStop();
  wrist_right.notifyStop();
  head_depth.notifyStop();
  wrist_left_depth.notifyStop();
  wrist_right_depth.notifyStop();

  camera_layout_monitor.join();

  for (auto& subscriber : subscribers) {
    subscriber->stop();
  }
  zmq_ctx_shutdown(zmq_context);
  for (auto& subscriber : subscribers) {
    subscriber->join();
  }
  zmq_ctx_term(zmq_context);

  if (server_thread.joinable()) {
    server_thread.join();
  }

  service_manager.stop();
  service_executor.stop();
  wbc_command_executor.stop();
  wbc_status_executor.stop();
  status_executor.stop();

  std::cout << "wbc_web exited" << std::endl;
  const bool listen_failed = !listen_ok.load();
  return startup_ok && !listen_failed ? 0 : 1;
}
