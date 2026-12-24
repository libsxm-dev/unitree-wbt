#include "video_hub_control.h"

#include <fcntl.h>
#include <signal.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <thread>

#include <unitree/common/error.hpp>
#include <unitree/robot/b2/robot_state/robot_state_client.hpp>
#include <unitree/robot/b2/robot_state/robot_state_error.hpp>
#include <unitree/robot/channel/channel_factory.hpp>

#include "common.h"

namespace nxis {
namespace {

using Client = unitree::robot::b2::RobotStateClient;
using ServiceState = unitree::robot::b2::ServiceState;

const char* describeRet(int32_t ret) {
    if (ret == 0) return "ok";
    if (ret == 5201) return "SERVICE_SWITCH_ERROR (5201)";
    if (ret == 5202) return "SERVICE_PROTECTED (5202)";
    if (ret == 1012) return "RPC_TIMEOUT (1012)";
    return "RPC_ERROR";
}

}  // namespace

namespace {

std::string currentBootId() {
    std::ifstream in("/proc/sys/kernel/random/boot_id");
    std::string id;
    if (!std::getline(in, id)) return {};
    while (!id.empty() && (id.back() == '\n' || id.back() == '\r' || id.back() == ' ')) id.pop_back();
    return id;
}

long long processStartTicks(int pid) {
    std::ifstream in("/proc/" + std::to_string(pid) + "/stat");
    std::string line;
    if (!std::getline(in, line)) return 0;
    const size_t close_paren = line.find_last_of(')');
    if (close_paren == std::string::npos) return 0;
    std::istringstream rest(line.substr(close_paren + 1));
    std::string token;
    for (int field = 3; field <= 22; ++field) {
        if (!(rest >> token)) return 0;
        if (field == 22) {
            try {
                return std::stoll(token);
            } catch (const std::exception&) {
                return 0;
            }
        }
    }
    return 0;
}

}  // namespace

bool readVideoHubOwnershipRecord(const std::string& path, VideoHubOwnershipRecord& record) {
    std::ifstream in(path);
    if (!in) return false;
    VideoHubOwnershipRecord parsed;
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty()) continue;
        const size_t eq = line.find('=');
        if (eq == std::string::npos) {
            // Legacy format: single line containing only the service name.
            parsed.service = line;
            continue;
        }
        const std::string key = line.substr(0, eq);
        const std::string value = line.substr(eq + 1);
        try {
            if (key == "service") parsed.service = value;
            else if (key == "pid") parsed.pid = std::stoi(value);
            else if (key == "start_ticks") parsed.startTicks = std::stoll(value);
            else if (key == "instance") parsed.instance = value;
            else if (key == "boot_id") parsed.bootId = value;
        } catch (const std::exception&) {
            return false;
        }
    }
    if (parsed.service.empty()) return false;
    record = std::move(parsed);
    return true;
}

bool writeVideoHubOwnershipRecord(const std::string& path, const VideoHubOwnershipRecord& record) {
    std::error_code ec;
    std::filesystem::create_directories(std::filesystem::path(path).parent_path(), ec);
    if (ec) return false;
    const std::string tmp = path + ".tmp." + std::to_string(static_cast<long>(::getpid()));
    {
        std::ofstream out(tmp, std::ios::trunc);
        if (!out) return false;
        out << "service=" << record.service << "\n"
            << "pid=" << record.pid << "\n"
            << "start_ticks=" << record.startTicks << "\n"
            << "instance=" << record.instance << "\n"
            << "boot_id=" << record.bootId << "\n";
        out.flush();
        if (!out) {
            std::filesystem::remove(tmp, ec);
            return false;
        }
    }
    std::filesystem::rename(tmp, path, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        return false;
    }
    return true;
}

bool clearVideoHubOwnershipRecord(const std::string& path) {
    std::error_code ec;
    std::filesystem::remove(path, ec);
    return !ec || ec == std::errc::no_such_file_or_directory;
}

bool videoHubOwnerAlive(int pid, long long startTicks) {
    if (pid <= 0) return false;
    if (startTicks <= 0) {
        if (::kill(pid, 0) == 0) return true;
        return errno != ESRCH;
    }
    const long long actual = processStartTicks(pid);
    if (actual <= 0) return false;  // Unreadable /proc or missing process: treat as dead so takeover is allowed.
    return actual == startTicks;
}

VideoHubControl::VideoHubControl(VideoHubControlConfig config, VideoHubBackend backend)
    : config_(std::move(config)), backend_(std::move(backend)) {
    instance_ = std::to_string(static_cast<long>(::getpid())) + "-" +
                std::to_string(processStartTicks(static_cast<int>(::getpid())));
}

VideoHubControl::~VideoHubControl() {
    // Fallback in destructor; normal exit path in main calls restore() explicitly.
    restore();
}

bool VideoHubControl::ensureClient(std::string& err) {
    if (initialized_) return true;
    if (backend_.list || backend_.switchService) {
        initialized_ = true;
        return true;
    }
    if (config_.network_interface.empty()) {
        err = "video_hub control: network_interface is empty";
        return false;
    }
    if (config_.rpc_timeout_ms <= 0) {
        err = "video_hub control: rpc_timeout_ms must be positive";
        return false;
    }
    try {
        unitree::robot::ChannelFactory::Instance()->Init(0, config_.network_interface);
        // RobotStateClient lives in the b2 namespace in SDK2 and uses the robot_state RPC service.
        client_.reset(new Client());
        client_->SetTimeout(static_cast<float>(config_.rpc_timeout_ms) / 1000.0f);
        client_->Init();
        initialized_ = true;
        NXIS_LOGI("video_hub control: SDK2 initialized on interface %s, service %s",
                  config_.network_interface.c_str(), config_.service.c_str());
        return true;
    } catch (const std::exception& e) {
        err = "video_hub control: SDK2 init failed on " + config_.network_interface + ": " + e.what();
        return false;
    } catch (...) {
        err = "video_hub control: SDK2 init failed (unknown exception)";
        return false;
    }
}

bool VideoHubControl::queryStatus(bool& present, int32_t& status, std::string& err) {
    present = false;
    status = -1;
    if (backend_.list) {
        int32_t ret = -1;
        if (!backend_.list(config_.service, present, status, ret, err)) {
            last_ret_ = ret;
            return false;
        }
        last_ret_ = ret;
        if (ret != 0) {
            err = "video_hub control: ServiceList failed ret=" + std::to_string(ret) + " (" + describeRet(ret) + ")";
            return false;
        }
        if (present && status != 0 && status != 1) {
            err = "video_hub control: unknown status " + std::to_string(status) + " for " + config_.service;
            return false;
        }
        return true;
    }
    std::vector<ServiceState> services;
    int32_t ret = -1;
    try {
        ret = client_->ServiceList(services);
    } catch (const std::exception& e) {
        err = std::string("video_hub control: ServiceList exception: ") + e.what();
        return false;
    }
    last_ret_ = ret;
    if (ret != 0) {
        err = "video_hub control: ServiceList failed ret=" + std::to_string(ret) + " (" + describeRet(ret) + ")";
        return false;
    }
    for (const auto& item : services) {
        if (item.name == config_.service) {
            present = true;
            status = item.status;
            // 0 = running, 1 = stopped (matches ServiceSwitch status semantics).
            if (status != 0 && status != 1) {
                err = "video_hub control: unknown status " + std::to_string(status) + " for " + config_.service;
                return false;
            }
            return true;
        }
    }
    return true;
}

bool VideoHubControl::setService(bool enable, std::string& err) {
    int32_t status = -1;
    int32_t ret = -1;
    if (backend_.switchService) {
        if (!backend_.switchService(config_.service, enable, status, ret, err)) {
            last_ret_ = ret;
            last_status_ = status;
            return false;
        }
        last_ret_ = ret;
        last_status_ = status;
        const bool expected = enable ? (ret == 0 && status == 0) : (ret == 0 && status == 1);
        if (!expected) {
            err = std::string("video_hub control: ServiceSwitch(") + config_.service + ", " +
                  (enable ? "1" : "0") + ") failed ret=" + std::to_string(ret) + " (" + describeRet(ret) +
                  ") status=" + std::to_string(status) + " (expected " + (enable ? "0" : "1") + ")";
            return false;
        }
        return true;
    }
    try {
        ret = client_->ServiceSwitch(config_.service, enable ? 1 : 0, status);
    } catch (const std::exception& e) {
        err = std::string("video_hub control: ServiceSwitch exception: ") + e.what();
        return false;
    }
    last_ret_ = ret;
    last_status_ = status;
    const bool expected = enable ? (ret == 0 && status == 0) : (ret == 0 && status == 1);
    if (!expected) {
        err = std::string("video_hub control: ServiceSwitch(") + config_.service + ", " + (enable ? "1" : "0") +
              ") failed ret=" + std::to_string(ret) + " (" + describeRet(ret) + ") status=" +
              std::to_string(status) + " (expected " + (enable ? "0" : "1") + ")";
        return false;
    }
    return true;
}

bool VideoHubControl::waitForHeadReleased(const std::string& device, std::string& err) const {
    if (device.empty()) return true;
    const int timeoutMs = config_.release_timeout_ms;
    if (backend_.waitOpen) return backend_.waitOpen(device, timeoutMs, err);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    std::string lastErr = "unknown";
    for (;;) {
        const int fd = ::open(device.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
        if (fd >= 0) {
            ::close(fd);
            return true;
        }
        lastErr = errnoString(errno);
        if (std::chrono::steady_clock::now() >= deadline) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    err = "video_hub control: head camera " + device + " still unavailable after service stop: " + lastErr;
    return false;
}

bool VideoHubControl::prepareForCapture(bool need_head_camera, const std::string& head_device, std::string& err) {
    if (config_.mode == "disabled") return true;
    if (foreignOwner_) {
        NXIS_LOGI("video_hub control: another live image_server instance owns %s; skipping control",
                  config_.service.c_str());
        return true;
    }
    if (!need_head_camera) {
        if (owned_) {
            restore();
            if (owned_) {
                err = "video_hub control: failed to restore the original image service after head was disabled";
                return false;
            }
            return true;
        }
        if (!pendingRecord_) return true;
        // Stale record from an unclean exit while head is disabled: verify actual service state
        // before restoring so a service that was already stopped is not started inadvertently.
        if (!ensureClient(err)) {
            if (config_.mode == "auto") {
                NXIS_LOGW("%s; keeping ownership record for a later attempt", err.c_str());
                err.clear();
                return true;
            }
            return false;
        }
        bool present = false;
        int32_t status = -1;
        if (!queryStatus(present, status, err)) {
            if (config_.mode == "auto") {
                NXIS_LOGW("%s; keeping ownership record for a later attempt", err.c_str());
                err.clear();
                return true;
            }
            return false;
        }
        if (!present || status == 0) {
            NXIS_LOGI("video_hub control: previous-run record is stale (%s is %s); clearing without restore",
                      config_.service.c_str(), present ? "running" : "not reported");
            clearOwnershipRecord();
            pendingRecord_ = false;
            return true;
        }
        // Service is still stopped: take over the unfinished restore.
        owned_ = true;
        pendingRecord_ = false;
        writeOwnershipRecord();
        restore();
        if (owned_) {
            err = "video_hub control: failed to restore the original image service recorded by a previous run";
            return false;
        }
        return true;
    }

    if (!ensureClient(err)) {
        if (config_.mode == "auto") {
            NXIS_LOGW("%s; video_hub control skipped (auto mode)", err.c_str());
            err.clear();
            return true;
        }
        return false;
    }
    bool present = false;
    int32_t status = -1;
    std::string listErr;
    if (!queryStatus(present, status, listErr)) {
        if (config_.mode == "auto") {
            NXIS_LOGW("%s; video_hub control skipped (auto mode)", listErr.c_str());
            err.clear();
            return true;
        }
        err = listErr;
        return false;
    }
    if (!present) {
        NXIS_LOGI("video_hub control: service %s not reported by robot_state; nothing to stop",
                  config_.service.c_str());
        if (pendingRecord_) {
            clearOwnershipRecord();
            pendingRecord_ = false;
        }
        return true;
    }
    if (status == 1) {
        if (pendingRecord_ && !owned_) {
            // Stopped state left by a previous unclean exit: take ownership and update PID/start ticks.
            owned_ = true;
            pendingRecord_ = false;
            writeOwnershipRecord();
            NXIS_LOGI("video_hub control: taking ownership of already stopped %s from a previous run",
                      config_.service.c_str());
        } else if (!owned_) {
            NXIS_LOGI("video_hub control: %s is already stopped; will not take ownership",
                      config_.service.c_str());
            return true;
        }
    } else {
        if (pendingRecord_) {
            NXIS_LOGI("video_hub control: previous-run record says stopped but %s is running; clearing stale record",
                      config_.service.c_str());
            clearOwnershipRecord();
            pendingRecord_ = false;
        }
        // Stop the service only if it is currently running, and record ownership.
        // If stopping a reported service fails (5201/5202/timeout), abort capture in both auto and
        // enabled modes rather than failing to open the camera or treating black frames as success.
        std::string stopErr;
        if (!setService(false, stopErr)) {
            err = stopErr;
            return false;
        }
        owned_ = true;
        pendingRecord_ = false;
        writeOwnershipRecord();
        NXIS_LOGI("video_hub control: stopped %s (ret=%d status=%d)", config_.service.c_str(), last_ret_,
                  last_status_);
    }
    // A successful ServiceSwitch does not guarantee the camera is released; verify the USB head node
    // can be opened before starting capture (D435i release is verified by pipeline open).
    if (!head_device.empty()) {
        std::string releaseErr;
        if (!waitForHeadReleased(head_device, releaseErr)) {
            NXIS_LOGW("%s", releaseErr.c_str());
            if (config_.mode != "auto") {
                err = releaseErr;
                return false;
            }
        } else {
            NXIS_LOGI("video_hub control: head camera %s is openable after stopping %s", head_device.c_str(),
                      config_.service.c_str());
        }
    }
    return true;
}

void VideoHubControl::restore() {
    if (!owned_) return;
    // On restart after a crash, only the ownership record may be loaded; SDK may not be initialized yet.
    if (!initialized_) {
        std::string err;
        if (!ensureClient(err)) {
            NXIS_LOGE("video_hub control: cannot init SDK2 to restore %s: %s", config_.service.c_str(), err.c_str());
            return;
        }
    }
    if (config_.mode == "disabled") {
        NXIS_LOGW("video_hub control: %s was stopped by a previous run, but control is disabled now; "
                  "restarting the original image service is not possible", config_.service.c_str());
        return;
    }
    std::string err;
    for (int attempt = 0; attempt <= config_.restore_retries; ++attempt) {
        if (setService(true, err)) {
            owned_ = false;
            pendingRecord_ = false;
            clearOwnershipRecord();
            NXIS_LOGI("video_hub control: restored %s (ret=%d status=%d)", config_.service.c_str(), last_ret_,
                      last_status_);
            return;
        }
        NXIS_LOGW("video_hub control: restore attempt %d/%d failed: %s", attempt + 1, config_.restore_retries + 1,
                  err.c_str());
    }
    NXIS_LOGE("video_hub control: failed to restore %s; original image service may remain stopped",
              config_.service.c_str());
}

std::string VideoHubControl::ownershipRecordPath() {
    const char* env = std::getenv("WBC_VIDEO_HUB_RECORD");
    if (env != nullptr && env[0] != '\0') return env;
    const char* xdg = std::getenv("XDG_RUNTIME_DIR");
    if (xdg != nullptr && xdg[0] != '\0' && ::access(xdg, W_OK) == 0) {
        return std::string(xdg) + "/unitree_wbt_video_hub_stopped";
    }
    return "/tmp/unitree_wbt_video_hub_stopped_" + std::to_string(static_cast<unsigned long>(::getuid()));
}

void VideoHubControl::writeOwnershipRecord() const {
    const std::string path = ownershipRecordPath();
    VideoHubOwnershipRecord record;
    record.service = config_.service;
    record.pid = static_cast<int>(::getpid());
    record.startTicks = processStartTicks(record.pid);
    record.instance = instance_;
    record.bootId = currentBootId();
    if (writeVideoHubOwnershipRecord(path, record)) {
        NXIS_LOGI("video_hub control: recorded stopped service in %s (pid=%d)", path.c_str(), record.pid);
        return;
    }
    // Failure to persist only risks leaving the service stopped on a hard kill.
    NXIS_LOGW("video_hub control: cannot write %s; service %s restore will only be attempted on clean exit",
              path.c_str(), config_.service.c_str());
}

void VideoHubControl::clearOwnershipRecord() const {
    const std::string path = ownershipRecordPath();
    if (!clearVideoHubOwnershipRecord(path)) {
        NXIS_LOGW("video_hub control: cannot remove %s", path.c_str());
    }
}

void VideoHubControl::loadOwnershipRecord() {
    if (config_.mode == "disabled") return;
    const std::string path = ownershipRecordPath();
    VideoHubOwnershipRecord record;
    if (!readVideoHubOwnershipRecord(path, record)) return;
    if (record.service != config_.service) {
        NXIS_LOGW("video_hub control: stale ownership record for '%s' ignored (current service %s)",
                  record.service.c_str(), config_.service.c_str());
        return;
    }
    const std::string boot = currentBootId();
    if (!record.bootId.empty() && !boot.empty() && record.bootId != boot) {
        NXIS_LOGW("video_hub control: ownership record is from a previous boot; clearing without restoring %s",
                  config_.service.c_str());
        clearOwnershipRecord();
        return;
    }
    if (record.pid > 0 && record.pid != static_cast<int>(::getpid()) &&
        videoHubOwnerAlive(record.pid, record.startTicks)) {
        foreignOwner_ = true;
        NXIS_LOGI("video_hub control: %s is owned by another live instance pid=%d; not taking over or restoring",
                  config_.service.c_str(), record.pid);
        return;
    }
    // Record exists but owner PID is gone; verify actual service state before acting.
    pendingRecord_ = true;
    NXIS_LOGI("video_hub control: found previous-run record for %s (pid=%d); will verify current service state",
              config_.service.c_str(), record.pid);
}

}  // namespace nxis
