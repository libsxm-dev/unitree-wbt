// SDK2 RPC control for the stock video service (G1+ video_hub_pc4).
//
// On G1+, video_hub_pc4 occupies the head camera. Uses official SDK2
// RobotStateClient::ServiceSwitch semantics:
//   ServiceSwitch("video_hub_pc4", 0, status) -> ret == 0 && status == 1 (stopped)
//   ServiceSwitch("video_hub_pc4", 1, status) -> ret == 0 && status == 0 (restored)
// Restores only services stopped by this process; checks ServiceList first so an already-stopped
// service is not claimed. Never kills processes or modifies stock startup scripts.
//
// Initializes SDK2 on the configured NIC (G1: eth0, G1+: eth10) and handles return codes 5201
// (switch failed), 5202 (protected), and 1012 (timeout). In default mode (auto), skips if the
// service is absent from ServiceList; in enabled mode, failure aborts startup.
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace unitree::robot::b2 { class RobotStateClient; }

namespace nxis {

// Ownership record written only after this process stops the stock service.
// PID + start ticks detect stale records and prevent taking over from another live instance.
struct VideoHubOwnershipRecord {
    std::string service;
    int pid = 0;
    long long startTicks = 0;
    std::string instance;
    std::string bootId;
};

struct VideoHubControlConfig {
    std::string mode = "auto";       // auto | enabled | disabled
    std::string service = "video_hub_pc4";
    std::string network_interface = "eth0";
    int rpc_timeout_ms = 1500;
    int release_timeout_ms = 800;
    int restore_retries = 2;
};

// Injectable RPC and camera-node callbacks (empty uses SDK2 and local device probing).
struct VideoHubBackend {
    // Returns true if the RPC succeeded; outputs present/status/ret from ServiceList.
    std::function<bool(const std::string& service, bool& present, int32_t& status, int32_t& ret,
                       std::string& err)> list;
    // Returns true if the RPC succeeded; outputs status/ret from ServiceSwitch.
    std::function<bool(const std::string& service, bool enable, int32_t& status, int32_t& ret,
                       std::string& err)> switchService;
    // Wait until the head camera node can be reopened; sets err on failure.
    std::function<bool(const std::string& device, int timeoutMs, std::string& err)> waitOpen;
};

class VideoHubControl {
public:
    explicit VideoHubControl(VideoHubControlConfig config, VideoHubBackend backend = {});
    ~VideoHubControl();
    VideoHubControl(const VideoHubControl&) = delete;
    VideoHubControl& operator=(const VideoHubControl&) = delete;

    // Call before capture starts: stops the stock service if head capture is needed and waits for release.
    // Returns false with err set if capture must not start.
    bool prepareForCapture(bool need_head_camera, const std::string& head_device, std::string& err);
    // Load any ownership record left behind by a previous abnormal exit / SIGKILL so recovery is preserved.
    void loadOwnershipRecord();
    // Call on stop/exit: restores the stock service (with retries) only if stopped by this process.
    void restore();
    // True if this process stopped the service and has not yet restored it.
    bool ownsStoppedService() const { return owned_; }
    // Last RPC return code and status (for status API and logs).
    int lastRet() const { return last_ret_; }
    int lastStatus() const { return last_status_; }
    const std::string& service() const { return config_.service; }
    bool enabled() const { return config_.mode != "disabled"; }

private:
    bool ensureClient(std::string& err);
    bool queryStatus(bool& present, int32_t& status, std::string& err);
    bool setService(bool enable, std::string& err);
    bool waitForHeadReleased(const std::string& device, std::string& err) const;
    static std::string ownershipRecordPath();
    void writeOwnershipRecord() const;
    void clearOwnershipRecord() const;

    VideoHubControlConfig config_;
    VideoHubBackend backend_;
    bool initialized_ = false;
    bool owned_ = false;          // Stopped and owned by this instance
    bool pendingRecord_ = false;  // Unverified record left by a previous process
    bool foreignOwner_ = false;   // Owned by another live instance (do not take over)
    std::string instance_;
    int last_ret_ = 0;
    int last_status_ = -1;
    std::unique_ptr<unitree::robot::b2::RobotStateClient> client_;
};

// Ownership record I/O and liveness check helpers:
bool readVideoHubOwnershipRecord(const std::string& path, VideoHubOwnershipRecord& record);
bool writeVideoHubOwnershipRecord(const std::string& path, const VideoHubOwnershipRecord& record);
bool videoHubOwnerAlive(int pid, long long startTicks);
// Delete ownership record; returns false on failure (caller logs without altering service state).
bool clearVideoHubOwnershipRecord(const std::string& path);

}  // namespace nxis
