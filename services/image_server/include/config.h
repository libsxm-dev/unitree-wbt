// Configuration loading and validation for configs/camera.config.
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

// Clockwise rotation (0/90/180/270) applied server-side to the PICO H.264 stream.
// UDP capture and recording always keep the raw camera orientation.
struct CameraRotations {
    int headLeft = 0;
    int headRight = 0;
};

struct AppConfig {
    // UDP targets: "IP", "IP:port", or "auto" (multiple allowed). Defaults to local unicast.
    std::vector<std::string> targets{"127.0.0.1"};
    uint16_t port = 8823;
    // Restrict targets to directly connected interfaces (no default route).
    // True only for the link-local broadcast target (192.168.123.255).
    bool targetsOnLinkOnly = false;

    int fps = 0;              // Output FPS cap; 0 follows each camera's native FPS
    int depthOutputFps = 0;   // Extra output FPS cap for depth without changing capture settings
    int jpegQuality = 100;    // JPEG quality for re-encoding (does not affect raw head MJPEG passthrough)
    int depthZstdLevel = 1;   // 0: raw Z16, 1..5: lossless Zstd compression (falls back to raw Z16 without Zstd)
    int staleMs = 500;        // Send black frame if a stream has no update for this duration
    int statsIntervalSec = 5; // Stats print interval in seconds; 0 disables

    CameraSettings head;   // Head camera (USB stereo or RealSense D435i)
    CameraSettings left;   // Left wrist camera
    CameraSettings right;  // Right wrist camera

    CameraRotations rotation;

    // Camera modes. Head and wrist are independent of end-effector type:
    //   headMode:  "stereo" (USB stereo) / "d435i" (RealSense D435i) / "none"
    //   wristMode: "d405" (dual RealSense D405) / "rgb" (dual USB RGB) / "none"
    std::string headMode = "stereo";
    std::string wristMode = "d405";
    bool headEnabled = true;
    bool leftEnabled = true;
    bool rightEnabled = true;

    // PICO XRoboToolkit compatible streaming (TCP 13579 control + reverse TCP H.264).
    // Enabled by default when built with FFmpeg; shares head camera capture with UDP recording.
    bool picoEnabled = true;
    std::string picoHost = "0.0.0.0";
    int picoPort = 13579;
    std::string picoCameraName = "VR";

    // Stock video service control (G1+ video_hub_pc4). auto: switch only if present in service list;
    // enabled: fail startup if switching fails; disabled: skip SDK2 entirely.
    std::string videoHubControl = "auto";
    std::string videoHubService = "video_hub_pc4";
    std::string networkInterface = "eth0";
    int videoHubRpcTimeoutMs = 1500;
    int videoHubReleaseTimeoutMs = 800;
    int videoHubRestoreRetries = 2;

    std::string configPath;
};

struct CliOptions {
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

// Load and validate config file (JSON-like with # or // comments). Unknown keys emit warnings only.
bool loadConfig(const std::string& path, AppConfig& cfg, std::string& err);

// Locate configs/camera.config from current directory, executable-relative configs/, or source tree.
std::string findConfigPath();

// Parse command-line flags. Unknown flags return false with err set.
bool parseCliArgs(int argc, char** argv, CliOptions& opts, std::string& err);

}  // namespace nxis
