// Polls image_server /api/camera/status in the background and caches the latest JSON.

#include "record/camera_info.h"

#include <chrono>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

#include <httplib.h>

#include "common/logging.h"

namespace wbc::record {
namespace {

constexpr const char* kLogTag = "record";
constexpr int kPollIntervalMs = 1000;
constexpr int kTimeoutSeconds = 1;
constexpr size_t kMaxStatusBytes = 4 * 1024 * 1024;

}  // namespace

struct CameraInfoClient::Impl {
  bool enabled = false;
  std::string host;
  int port = 8824;
  std::atomic<bool> stop{false};
  std::thread thread;
  mutable std::mutex mutex;
  std::string status;
  bool failed = false;  // Tracks consecutive failures to log only on state transitions.

  Impl(bool in_enabled, std::string in_host, int in_port)
      : enabled(in_enabled), host(std::move(in_host)), port(in_port) {}

  void start() {
    if (!enabled) {
      return;
    }
    stop.store(false);
    thread = std::thread(&Impl::loop, this);
  }

  void stopThread() {
    stop.store(true);
    if (thread.joinable()) {
      thread.join();
    }
  }

  void loop() {
    while (!stop.load()) {
      query();
      // Sleep in short slices so stop() returns promptly.
      for (int i = 0; i < kPollIntervalMs / 50 && !stop.load(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
    }
  }

  void query() {
    try {
      httplib::Client client(host, port);
      client.set_connection_timeout(kTimeoutSeconds, 0);
      client.set_read_timeout(kTimeoutSeconds, 0);
      auto response = client.Get("/api/camera/status");
      const bool ok = response && response->status == 200 &&
                      response->body.size() <= kMaxStatusBytes;
      if (!ok) {
        noteFailure(response ? "HTTP " + std::to_string(response->status) : "连接失败");
        return;
      }
      {
        std::lock_guard<std::mutex> lock(mutex);
        status = response->body;
      }
      if (failed) {
        failed = false;
        WBC_LOG_INFO(kLogTag, "相机管理接口 {}:{} 已恢复，采集元数据包含相机内参与 depth_scale",
                     host, port);
      }
    } catch (const std::exception& e) {
      noteFailure(e.what());
    }
  }

  void noteFailure(const std::string& reason) {
    if (!failed) {
      failed = true;
      WBC_LOG_WARN(kLogTag,
                   "无法读取相机管理接口 {}:{}/api/camera/status（{}），"
                   "录制仍继续，episode 元数据暂不含相机内参与 depth_scale",
                   host, port, reason);
    }
  }
};

CameraInfoClient::CameraInfoClient(bool enabled, std::string host, int port)
    : impl_(std::make_unique<Impl>(enabled, std::move(host), port)) {}

CameraInfoClient::~CameraInfoClient() { stop(); }

void CameraInfoClient::start() { impl_->start(); }

void CameraInfoClient::stop() { impl_->stopThread(); }

std::string CameraInfoClient::statusJson() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->status;
}

}  // namespace wbc::record
