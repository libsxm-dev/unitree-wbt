// Configuration loading and validation for configs/camera.config.
// No CLI arguments are required; legacy flags (--head / --realsense, etc.) remain
// supported for WBC-Toolbox compatibility (see parseLegacyArgs in main.cpp).
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace nxis {

// Settings for a single camera.
struct CameraSettings {
    std::string type = "usb";  // "usb" (V4L2 + MJPEG), "realsense" (D405 / D435i), or "none"
    std::string device;        // usb: device node; realsense: serial number; none: ignored
    int width = 640;           // RGB / stereo width
    int height = 480;          // RGB / stereo height
    int fps = 30;              // RGB / stereo FPS
    // Used only when type == "realsense":
    int depthWidth = 640;      // Depth width
    int depthHeight = 480;     // Depth height
    int depthFps = 30;         // Depth FPS
};

// Absolute clockwise rotation (0/90/180/270) for ZMQ preview only.
// UDP capture and recording always keep the raw camera orientation.
struct CameraRotations {
    int headLeft = 0;
    int headRight = 0;
    int wristLeft = 0;
    int wristRight = 0;
};

struct AppConfig {
    // UDP targets: "IP", "IP:port", or "auto" (multiple allowed). Defaults to local unicast.
    std::vector<std::string> targets{"127.0.0.1"};
    uint16_t port = 8823;
    // Restrict targets to directly connected interfaces (no default route).
    // True only for the legacy link-local broadcast target (192.168.123.255).
    bool targetsOnLinkOnly = false;

    int fps = 0;              // Output FPS cap; 0 follows each camera's native FPS
    int depthOutputFps = 0;   // Extra output FPS cap for depth without changing capture settings
    int jpegQuality = 100;    // JPEG quality for re-encoding (does not affect raw head MJPEG passthrough)
    int depthZstdLevel = 0;   // 0: raw Z16 (legacy protocol), 1..5: lossless Zstd compression
    int staleMs = 500;        // Send black frame if a stream has no update for this duration
    // Health check: at least one decoded, non-black frame and valid FPS >= min_fps within the window.
    // Process liveness, open ports, black frames, and NO SIGNAL do not count as healthy.
    int healthWindowMs = 3000;
    int healthMinFps = 5;
    // Freeze detection: triggers when content is unchanged and source seq/timestamp stalls for this duration.
    // Normal static scenes keep advancing seq/timestamp and do not trigger. 0 disables.
    int freezeTimeoutMs = 5000;
    int statsIntervalSec = 5; // Stats print interval in seconds; 0 disables

    CameraSettings head;   // Head camera (USB stereo or RealSense D435i)
    CameraSettings left;   // Left wrist camera
    CameraSettings right;  // Right wrist camera

    // Preview rotation: rotationKeysPresent is true if any *_rotation key appears in config.
    // Overrides legacy --head 180-degree rotation when explicitly configured.
    CameraRotations rotation;
    bool rotationKeysPresent = false;
    // "service": server rotates ZMQ preview frames (RGB and depth together); viewer must not rotate again.
    // "preview": rotation value is metadata only; viewer rotates locally. Neither alters UDP streams or intrinsics.
    std::string rotationMode = "service";

    // Camera modes. Head and wrist are independent of end-effector type:
    //   headMode:  "stereo" (USB stereo) / "d435i" (RealSense D435i) / "none"
    //   wristMode: "d405" (dual RealSense D405) / "rgb" (dual USB RGB) / "none"
    // cameraMode is the legacy combined value (none / rgb / d405 / custom) for older toolboxes.
    std::string headMode = "stereo";
    std::string wristMode = "d405";
    std::string cameraMode = "custom";
    bool headEnabled = true;
    bool leftEnabled = true;
    bool rightEnabled = true;

    // Local wbc_web / WBC-Toolbox ZMQ preview. Port bind failures do not affect UDP streaming.
    std::string previewHost = "127.0.0.1";
    int previewFps = 15;
    int previewJpegQuality = 80;
    bool previewCombined = true;
    bool previewIndividual = true;
    int previewCombinedPort = 5555;
    int previewHeadPort = 5556;
    int previewHeadSinglePort = 5562;
    int previewLeftPort = 5557;
    int previewRightPort = 5558;
    // Depth visualization preview ports (ZMQ only; does not alter UDP depth). 0 disables.
    bool depthPreview = false;
    int previewHeadDepthPort = 5559;
    int previewLeftDepthPort = 5560;
    int previewRightDepthPort = 5561;

    // Legacy wbc_nx PICO XRobotoolkit streaming (TCP 13579 control + reverse TCP H.264).
    // Enabled by default; shares the head camera capture with UDP recording and ZMQ preview.
    bool picoEnabled = true;
    std::string picoHost = "0.0.0.0";
    int picoPort = 13579;
    std::string picoCameraName = "VR";

    // Camera management HTTP API (localhost by default, accessed via SSH tunnel).
    bool apiEnabled = true;
    std::string apiHost = "127.0.0.1";
    int apiPort = 8824;

    std::string configPath;  // Populated by loadConfig; used to locate camera_state.json
    // Legacy D405 left/right ordering file written by old toolboxes (default $HOME/realsense.config).
    std::string realsenseConfigPath;
    // udev rules path; empty disables writing udev rules (e.g. containers/unprivileged runs).
    // Defaults to /etc/udev/rules.d/99-usb-cameras.rules.
    std::string udevRulesPath = "/etc/udev/rules.d/99-usb-cameras.rules";
    // Stock video service control (G1+ video_hub_pc4). auto: switch only if present in service list;
    // enabled: fail startup if switching fails; disabled: skip SDK2 entirely.
    std::string videoHubControl = "auto";
    std::string videoHubService = "video_hub_pc4";
    std::string networkInterface = "eth0";
    int videoHubRpcTimeoutMs = 1500;
    int videoHubReleaseTimeoutMs = 800;
    int videoHubRestoreRetries = 2;
};

// Load and validate config file (JSON-like with # or // comments). Unknown keys emit warnings only.
bool loadConfig(const std::string& path, AppConfig& cfg, std::string& err);

// Locate config file: install-root configs/camera.config first (persists across upgrades/rollbacks),
// then ./configs/camera.config, then adjacent/parent configs relative to the executable.
// Returns "configs/camera.config" if none is found.
std::string findConfigPath();
// Persistent config path under the install root; empty for dev builds or unrecognized layouts.
std::string persistentConfigPath();
// Copy source template to the persistent path if absent. Sets chosen to the active config path.
// On write failure returns false and leaves chosen as source without blocking startup.
bool seedPersistentConfig(const std::string& source, std::string& chosen, std::string& err);

// Legacy WBC-Toolbox / wbc_nx CLI flags:
// --head (stereo head, 180° rotation), --realsense (wrist D405), --realsense-config PATH,
// --no-pico / --pico-host / --pico-port / --pico-camera-name.
// Unknown flags return an error instead of being ignored.
// Returns false on invalid arguments (err set) or when help is requested (help=true).
struct LegacyArgs {
    bool legacyLaunch = false;   // Set when --head, --realsense, or --realsense-config was passed
    bool head = false;
    bool realsense = false;
    std::string realsenseConfigPath;
    bool hasPicoEnabled = false;
    bool picoEnabled = true;
    bool hasPicoHost = false;
    std::string picoHost;
    bool hasPicoPort = false;
    int picoPort = 13579;
    bool hasPicoCameraName = false;
    std::string picoCameraName;
    bool help = false;
};
bool parseLegacyArgs(int argc, char** argv, LegacyArgs& args, std::string& err);

}  // namespace nxis
