// Camera management HTTP API (default 127.0.0.1:8824, accessed via SSH tunnel).
//
// Endpoints (JSON unless noted):
//   GET  /api/camera/status         Current mode, detection, stream states, RealSense info
//   GET  /api/camera/modes          Supported head/wrist modes
//   POST /api/camera/mode           Set head_type + wrist_type (with optional serials/devices)
//   POST /api/camera/swap           Swap left/right wrists (source mapping only, keeps rotation)
//   GET  /api/camera/rotation       Per-camera preview rotations + rotation_mode
//   POST /api/camera/rotation       Set absolute rotations (0/90/180/270)
//   POST /api/camera/rotation_mode  Set "preview" or "service"
//   GET  /api/camera/preview        Latest frame JPEG (?camera=head|left|right&kind=rgb|depth)
//   GET  /api/camera/depth.meta     Latest depth metadata (timestamp/width/height/scale)
//
// On success, rotations take effect immediately without restarting cameras, while
// mode/swap requests trigger a capture pipeline rebuild via ServiceController.
#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "camera_control.h"
#include "config.h"
#include "stream_server.h"

namespace nxis {

class CameraApi {
public:
    // Rebuilds the capture pipeline (updates effectiveConfig and restarts StreamServer).
    // Returning false fails the request and keeps the existing pipeline.
    using RebuildCallback = std::function<bool(const AppConfig& cfg, std::string& err)>;
    // Returns the current StreamServer (pointer changes across rebuilds); may be null.
    using ServerGetter = std::function<std::shared_ptr<StreamServer>()>;

    using RotationCallback = std::function<void(const CameraRotations& rot, bool headStereo)>;

    CameraApi(const AppConfig& baseCfg, CameraControl& control,
              ServerGetter getServer, RebuildCallback rebuild, RotationCallback onRotation = {});
    ~CameraApi();

    // Starts the HTTP listener on a background thread. Returns true immediately if api_enabled=false.
    bool start(std::string& err);
    void stop();

private:
    void serve();
    void registerRoutes();

    struct Impl;
    std::unique_ptr<Impl> impl_;
    std::thread thread_;
    std::atomic<bool> running_{false};
};

}  // namespace nxis
