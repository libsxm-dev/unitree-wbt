// Camera management: merges camera.config (defaults), camera_state.json (user overrides),
// and realsense.config (legacy D405 left/right order) into the effective config.
// Provides detection, persistence, left/right swap (source mapping only), and absolute rotation.
//
// Head and wrist are configured independently of end-effector type:
//   head:  usb (stereo USB) / realsense (D435i, RGB + depth) / none
//   wrist: rgb (dual USB RGB) / d405 (dual RealSense D405, RGB + depth) / none
#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "camera_state.h"
#include "config.h"

namespace nxis {

struct CameraDetection {
    std::vector<std::pair<std::string, std::string>> devices;  // (/dev/videoX, serial)
    std::vector<std::string> deviceModels;  // Aligned with devices: USB model name (udev ID_MODEL)
    std::vector<std::pair<std::string, std::string>> rsDevices;  // (rs serial, model)
    bool head = false;             // Stereo USB head camera detected
    bool headRealsense = false;    // RealSense D435i head camera detected
    bool hasWristPair = false;
    std::pair<std::string, std::string> wristPair;
    std::vector<std::string> d405Serials;
    std::vector<std::string> d435Serials;
    std::string mode;
    std::string error;
};

enum class ConfigChangeKind { None, Rotations, Cameras };

struct CameraConfigResult {
    bool ok = false;
    int httpStatus = 200;
    std::string error;
    CameraDetection detection;
    ConfigChangeKind kind = ConfigChangeKind::None;
};

class CameraControl {
public:
    // legacyMode=true when launched via legacy WBC-Toolbox flags (--head / --realsense):
    // mode, devices, and head 180° rotation come from CLI flags instead of camera_state.json.
    CameraControl(AppConfig base, std::string statePath, std::string realsenseConfigPath,
                  bool legacyMode = false, bool legacyHeadRotate180 = false);

    // Call before startup: loads saved state and legacy realsense.config to compute effective config.
    bool initialize(std::string& err);

    // Effective config (merged state, rotations, and mode flags).
    AppConfig effectiveConfig() const;

    // Detect connected cameras. mode accepts legacy none/rgb/d405 or head:wrist pairs.
    CameraDetection detect(const std::string& mode) const;

    // Configure head/wrist types and optional serials (empty auto-selects from detection).
    // On success returns kind=Cameras; caller must rebuild capture pipelines.
    CameraConfigResult configure(const std::string& headType, const std::string& wristType,
                                 const std::optional<std::string>& headSerial,
                                 const std::optional<std::string>& wristLeft,
                                 const std::optional<std::string>& wristRight,
                                 const std::optional<std::vector<std::string>>& d405Serials);

    // Legacy overload: mode is none/rgb/d405/custom.
    CameraConfigResult configure(const std::string& mode, const std::optional<std::string>& wristLeft,
                                 const std::optional<std::string>& wristRight,
                                 const std::optional<std::vector<std::string>>& d405Serials);

    // Swap left/right wrist source mappings without altering rotations. Returns kind=Cameras.
    CameraConfigResult swapWrists();

    // Set absolute rotations (0/90/180/270) for the given channels only.
    // Returns kind=Rotations (applied immediately by the preview thread without camera restart).
    CameraConfigResult setRotations(const std::vector<std::pair<std::string, int>>& angles);
    CameraRotations rotations() const;
    std::string rotationMode() const;

    void setPreviewRotationMode(const std::string& mode);
    std::string previewRotationMode() const;

    // Persist state and rotations in raw config format; returns false on failure.
    bool saveState(std::string& err) const;

    // Snapshot/restore full state (used to roll back when pipeline rebuild fails).
    CameraState stateSnapshot() const;
    bool restoreState(const CameraState& state, std::string& err);

    // Current mode (none/rgb/d405/custom).
    std::string mode() const;

    std::string headType() const;
    std::string wristType() const;
    std::string headSerial() const;
    // Write full udev rules for current wrist serials (preserves existing head rules). Self-locking.
    bool ensureUdevRules(std::string& err) const;
    std::string wristLeftSerial() const;
    std::string wristRightSerial() const;
    std::vector<std::string> d405Serials() const;

private:
    struct Resolved {
        std::string headType;  // usb / realsense / none
        std::string wristType; // rgb / d405 / none
        std::string headSerial;
        std::string wristLeftSerial;
        std::string wristRightSerial;
        std::string wristLeftDevice;
        std::string wristRightDevice;
        std::vector<std::string> d405Serials;
        bool hasD405Serials = false;
    };

    Resolved resolve() const;
    AppConfig applyToConfig(const AppConfig& base) const;
    bool loadRealsenseSerials(std::vector<std::string>& serials) const;
    bool writeRealsenseSerials(const std::vector<std::string>& serials, std::string& err) const;
    bool swapUdevMappings(const std::string& oldLeft, const std::string& oldRight, std::string& err) const;
    // Caller must hold mutex_.
    bool persistUdevRules(const std::string& path, std::string& err) const;


    AppConfig base_;
    std::string statePath_;
    std::string realsenseConfigPath_;
    mutable std::mutex mutex_;
    CameraState state_;
    bool stateExists_ = false;
    bool legacyMode_ = false;
    bool legacyHeadRotate180_ = false;
    std::string previewRotationMode_ = "service";
};

}  // namespace nxis
