// image_server: captures camera streams, encodes them, and serves UDP broadcast,
// ZMQ preview, and HTTP camera management.
//
// Each stream is sent with a distinct image_id header (see include/image_id.h):
//   0x01  head_camera (USB stereo)   JPEG
//   0x02  left_camera RGB            JPEG
//   0x03  left_camera depth          Z16, optional Zstd (RealSense only)
//   0x04  right_camera RGB           JPEG
//   0x05  right_camera depth         Z16, optional Zstd (RealSense only)
//   0x06  head_camera (D435i) RGB    JPEG
//   0x07  head_camera (D435i) depth  Z16, optional Zstd
//
// Head and wrist cameras are configured independently (see camera_control.h).
// Config defaults to configs/camera.config; legacy args (--head, --realsense,
// --realsense-config PATH) remain supported for WBC-Toolbox compatibility.
// Runtime mode, serial, and rotation changes are persisted to camera_state.json.
// Missing or stalled cameras emit black frames (all-zero for depth) and retry automatically.

#include <arpa/inet.h>
#include <csignal>
#include <cstdlib>
#include <ifaddrs.h>
#include <netinet/in.h>
#include <unistd.h>

#include <net/if.h>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "camera_api.h"
#include "camera_control.h"
#include "camera_state.h"
#include "common.h"
#include "config.h"
#include "pico_server.h"
#include "preview_publisher.h"
#include "stream_server.h"
#include "video_hub_control.h"

namespace {

bool interfaceExists(const std::string& name) {
    if (name.empty()) return false;
    struct ifaddrs* list = nullptr;
    if (getifaddrs(&list) != 0) return false;
    bool found = false;
    for (const auto* it = list; it != nullptr; it = it->ifa_next) {
        if (it->ifa_name != nullptr && name == it->ifa_name) {
            found = true;
            break;
        }
    }
    freeifaddrs(list);
    return found;
}

// Fallback for SDK2 DDS init: pick an interface on 192.168.123.0/24 (e.g. eth0 on G1, eth10 on G1+).
bool interfaceHasRobotAddress(const std::string& name) {
    if (name.empty()) return false;
    struct ifaddrs* list = nullptr;
    if (getifaddrs(&list) != 0) return false;
    bool found = false;
    for (const auto* it = list; it != nullptr; it = it->ifa_next) {
        if (it->ifa_name == nullptr || name != it->ifa_name) continue;
        if (it->ifa_addr == nullptr || it->ifa_addr->sa_family != AF_INET) continue;
        const auto* addr = reinterpret_cast<const sockaddr_in*>(it->ifa_addr);
        const uint32_t host = ntohl(addr->sin_addr.s_addr);
        if ((host & 0xffffff00u) == (192u << 24 | 168u << 16 | 123u << 8)) {
            found = true;
            break;
        }
    }
    freeifaddrs(list);
    return found;
}

std::string detectRobotInterface() {
    struct ifaddrs* list = nullptr;
    if (getifaddrs(&list) != 0) return {};
    std::string result;
    for (const auto* it = list; it != nullptr; it = it->ifa_next) {
        if (it->ifa_addr == nullptr || it->ifa_addr->sa_family != AF_INET) continue;
        const auto* addr = reinterpret_cast<const sockaddr_in*>(it->ifa_addr);
        const uint32_t host = ntohl(addr->sin_addr.s_addr);
        if ((host & 0xffffff00u) == (192u << 24 | 168u << 16 | 123u << 8)) {
            result = it->ifa_name;
            if (result == "eth0") break;  // Prefer default eth0 on legacy hardware
        }
    }
    freeifaddrs(list);
    return result;
}

volatile std::sig_atomic_t g_stop = 0;

void onSignal(int) { g_stop = 1; }

void describeCamera(const char* label, const nxis::CameraSettings& cam) {
    if (cam.type == "none") {
        NXIS_LOGI("%s camera: none", label);
    } else if (cam.type == "realsense") {
        NXIS_LOGI("%s camera: realsense %s, color %dx%d @ %d fps, depth %dx%d @ %d fps", label, cam.device.c_str(),
                  cam.width, cam.height, cam.fps, cam.depthWidth, cam.depthHeight, cam.depthFps);
    } else {
        NXIS_LOGI("%s camera: usb %s, %dx%d @ %d fps", label, cam.device.c_str(), cam.width, cam.height, cam.fps);
    }
}

nxis::PreviewOptions previewOptionsFrom(const nxis::AppConfig& cfg) {
    nxis::PreviewOptions opts;
    opts.bindHost = cfg.previewHost;
    opts.fps = cfg.previewFps;
    opts.combined = cfg.previewCombined;
    opts.individual = cfg.previewIndividual;
    opts.combinedPort = cfg.previewCombinedPort;
    opts.headPort = cfg.previewHeadPort;
    opts.headSinglePort = cfg.previewHeadSinglePort;
    opts.leftPort = cfg.previewLeftPort;
    opts.rightPort = cfg.previewRightPort;
    opts.jpegQuality = cfg.previewJpegQuality;
    opts.headStereo = cfg.headMode != "d435i";
    opts.depthPreview = cfg.depthPreview;
    opts.headDepthPort = cfg.previewHeadDepthPort;
    opts.leftDepthPort = cfg.previewLeftDepthPort;
    opts.rightDepthPort = cfg.previewRightDepthPort;
    return opts;
}

}  // namespace

int main(int argc, char** argv) {
    struct sigaction sa;
    std::memset(&sa, 0, sizeof(sa));
    sa.sa_handler = onSignal;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);
    sigaction(SIGHUP, &sa, nullptr);
    std::signal(SIGPIPE, SIG_IGN);

    nxis::LegacyArgs legacy;
    std::string legacyErr;
    if (!nxis::parseLegacyArgs(argc, argv, legacy, legacyErr)) {
        NXIS_LOGE("%s", legacyErr.c_str());
        NXIS_LOGE("usage: image_server [--head] [--realsense] [--realsense-config PATH]");
        return 1;
    }
    if (legacy.help) {
        std::printf("usage: image_server [--head] [--realsense] [--realsense-config PATH]\n"
                    "                    [--no-pico] [--pico-host HOST] [--pico-port N] [--pico-camera-name NAME]\n"
                    "  --head               legacy: rotate USB stereo head 180 degrees\n"
                    "  --realsense          legacy: use D405 wrist cameras\n"
                    "  --realsense-config   legacy: two-line D405 serial file\n"
                    "  --no-pico            disable PICO4U/VR TCP control and H.264 stream\n"
                    "  --pico-host HOST     PICO control TCP listen host (default 0.0.0.0)\n"
                    "  --pico-port N        PICO control TCP port (default 13579)\n"
                    "  --pico-camera-name   accepted camera id (default VR for XRobotoolkit PICO4U)\n");
        return 0;
    }

    std::string configPath = nxis::findConfigPath();
    // On first launch, seed <root>/configs/camera.config from <root>/configs.default/camera.config so user edits survive upgrades.
    {
        std::string seeded;
        std::string seedErr;
        const std::string persistent = nxis::persistentConfigPath();
        const bool envOverride = std::getenv("WBC_CAMERA_CONFIG") != nullptr &&
                                 std::getenv("WBC_CAMERA_CONFIG")[0] != '\0';
        if (!envOverride && !persistent.empty() && access(persistent.c_str(), F_OK) != 0) {
            const std::string root = std::filesystem::path(persistent).parent_path().parent_path().string();
            const std::string source = root + "/configs.default/camera.config";
            if (nxis::seedPersistentConfig(source, seeded, seedErr)) {
                NXIS_LOGI("initialized persistent camera config: %s", seeded.c_str());
            } else {
                NXIS_LOGW("cannot initialize persistent camera config: %s", seedErr.c_str());
            }
        }
        if (!envOverride && !persistent.empty() && access(persistent.c_str(), F_OK) == 0) {
            configPath = persistent;
        }
    }
    nxis::AppConfig baseCfg;
    std::string err;
    if (!nxis::loadConfig(configPath, baseCfg, err)) {
        NXIS_LOGE("invalid configuration: %s", err.c_str());
        return 1;
    }
    if (legacy.legacyLaunch) {
        // Legacy WBC-Toolbox flags: --head rotates stereo head 180 deg, --realsense selects D405 wrists.
        // CameraControl::initialize() still honors existing camera_state.json head_type/wrist_type.
        baseCfg.headMode = "stereo";
        baseCfg.headEnabled = true;
        baseCfg.head.type = "usb";
        if (baseCfg.head.device.empty()) baseCfg.head.device = "/dev/cam_head";
        baseCfg.wristMode = legacy.realsense ? "d405" : "rgb";
        baseCfg.leftEnabled = true;
        baseCfg.rightEnabled = true;
        if (legacy.realsense) {
            baseCfg.left.type = "realsense";
            baseCfg.right.type = "realsense";
        } else {
            baseCfg.left.type = "usb";
            baseCfg.right.type = "usb";
            baseCfg.left.device = "/dev/cam_wrist_left";
            baseCfg.right.device = "/dev/cam_wrist_right";
        }
        if (!legacy.realsenseConfigPath.empty()) baseCfg.realsenseConfigPath = legacy.realsenseConfigPath;
        if (!baseCfg.rotationKeysPresent) {
            baseCfg.rotation.headLeft = legacy.head ? 180 : 0;
            baseCfg.rotation.headRight = legacy.head ? 180 : 0;
            baseCfg.rotation.wristLeft = 0;
            baseCfg.rotation.wristRight = 0;
        }
        NXIS_LOGI("legacy args: head=%d realsense=%d realsense_config='%s'",
                  legacy.head ? 1 : 0, legacy.realsense ? 1 : 0,
                  legacy.realsenseConfigPath.c_str());
    }
    if (legacy.hasPicoEnabled) baseCfg.picoEnabled = legacy.picoEnabled;
    if (legacy.hasPicoHost) baseCfg.picoHost = legacy.picoHost;
    if (legacy.hasPicoPort) baseCfg.picoPort = legacy.picoPort;
    if (legacy.hasPicoCameraName) baseCfg.picoCameraName = legacy.picoCameraName;

    // Allow callers to override the robot network interface via env var.
    if (const char* iface = std::getenv("WBC_NETWORK_INTERFACE"); iface != nullptr && iface[0] != '\0') {
        baseCfg.networkInterface = iface;
    } else if (baseCfg.networkInterface.empty() || baseCfg.networkInterface == "auto" ||
               !interfaceExists(baseCfg.networkInterface) ||
               // Fall back to an interface on 192.168.123.x if eth0 lacks a robot address (e.g. eth10 on G1+).
               (baseCfg.networkInterface == "eth0" && !interfaceHasRobotAddress("eth0"))) {
        const std::string detected = detectRobotInterface();
        if (!detected.empty() && detected != baseCfg.networkInterface) {
            NXIS_LOGW("configured DDS interface '%s' is unavailable or has no 192.168.123.x address; using '%s'",
                      baseCfg.networkInterface.c_str(), detected.c_str());
            baseCfg.networkInterface = detected;
        }
    }
    NXIS_LOGI("DDS interface for SDK2 service control: %s (set network_interface or "
              "WBC_NETWORK_INTERFACE to override)", baseCfg.networkInterface.c_str());
    NXIS_LOGI("config: %s", configPath.c_str());

    const std::string statePath = nxis::defaultCameraStatePath();
    const std::string realsenseConfigPath = baseCfg.realsenseConfigPath;
    nxis::CameraControl control(baseCfg, statePath, realsenseConfigPath, legacy.legacyLaunch, legacy.head);
    if (!control.initialize(err)) {
        NXIS_LOGE("failed to load camera state: %s", err.c_str());
        return 1;
    }
    // Refresh wrist RGB udev rules on startup in case they were cleared or devices re-enumerated.
    if (control.wristType() == "rgb") {
        std::string udevErr;
        if (!control.ensureUdevRules(udevErr)) {
            NXIS_LOGW("ensure udev rules failed: %s", udevErr.c_str());
        }
    }

    nxis::PreviewPublisher preview;
    preview.setOptions(previewOptionsFrom(control.effectiveConfig()));
    preview.setRotations(control.rotations(), control.previewRotationMode());

    nxis::PicoServer pico;
    auto picoOptionsFrom = [](const nxis::AppConfig& cfg) {
        nxis::PicoOptions opts;
        opts.enabled = cfg.picoEnabled;
        opts.host = cfg.picoHost;
        opts.port = cfg.picoPort;
        opts.cameraName = cfg.picoCameraName;
        opts.headStereo = cfg.headMode != "d435i";
        opts.statsIntervalSec = cfg.statsIntervalSec;
        return opts;
    };
    pico.setOptions(picoOptionsFrom(control.effectiveConfig()));
    pico.setRotations(control.rotations(), control.effectiveConfig().headMode != "d435i");
    preview.setRotationCallback([&pico](const nxis::CameraRotations& rot, bool headStereo) {
        pico.setRotations(rot, headStereo);
    });

    // Hold StreamServer in shared_ptr so concurrent API queries keep the old instance alive during rebuild.
    // Control stock video_hub_pc4: stop it via SDK2 ServiceSwitch when head capture is needed,
    // and restore on exit only if we stopped it.
    nxis::VideoHubControlConfig hubCfg;
    hubCfg.mode = baseCfg.videoHubControl;
    hubCfg.service = baseCfg.videoHubService;
    hubCfg.network_interface = baseCfg.networkInterface;
    hubCfg.rpc_timeout_ms = baseCfg.videoHubRpcTimeoutMs;
    hubCfg.release_timeout_ms = baseCfg.videoHubReleaseTimeoutMs;
    hubCfg.restore_retries = baseCfg.videoHubRestoreRetries;
    nxis::VideoHubControl hub(hubCfg);
    hub.loadOwnershipRecord();
    {
        const nxis::AppConfig& cfg = control.effectiveConfig();
        const bool need_head = cfg.head.type != "none";
        const std::string head_device = cfg.head.type == "usb" ? cfg.head.device : std::string();
        std::string hubErr;
        if (!hub.prepareForCapture(need_head, head_device, hubErr)) {
            NXIS_LOGE("cannot prepare head camera: %s", hubErr.c_str());
            hub.restore();
            return 1;
        }
    }

    auto server = std::make_shared<nxis::StreamServer>(control.effectiveConfig(), &preview, &pico);
    std::mutex serverMutex;
    std::mutex hubMutex;  // Serialize SDK2 ServiceSwitch RPCs

    // Rebuild StreamServer with new config while reusing PreviewPublisher and PicoServer.
    std::mutex rebuildMutex;  // Serialize API-triggered rebuilds
    auto rebuild = [&](const nxis::AppConfig& cfg, std::string& rebuildErr) -> bool {
        std::lock_guard<std::mutex> rebuildLock(rebuildMutex);
        const bool need_head = cfg.head.type != "none";
        // Stop old pipeline first to release the head camera before updating or restoring video_hub.
        {
            std::lock_guard<std::mutex> lock(serverMutex);
            if (server) server->stop();
        }
        // Allow the head camera device node to finish closing before checking video_hub.
        if (need_head && cfg.head.type == "usb") {
            std::this_thread::sleep_for(std::chrono::milliseconds(150));
        }
        {
            std::lock_guard<std::mutex> hubLock(hubMutex);
            std::string hubErr;
            if (!hub.prepareForCapture(need_head, cfg.head.type == "usb" ? cfg.head.device : std::string(), hubErr)) {
                rebuildErr = "cannot prepare head camera: " + hubErr;
                std::lock_guard<std::mutex> lock(serverMutex);
                server.reset();
                return false;
            }
        }
        std::lock_guard<std::mutex> lock(serverMutex);
        preview.setOptions(previewOptionsFrom(cfg));
        preview.setRotations(control.rotations(), control.previewRotationMode());
        pico.setRotations(control.rotations(), cfg.headMode != "d435i");
        auto next = std::make_shared<nxis::StreamServer>(cfg, &preview, &pico);
        if (!next->start(rebuildErr)) {
            // On failure, caller rolls back state and invokes rebuild again to restore the previous config.
            server.reset();
            return false;
        }
        server = std::move(next);
        return true;
    };

    auto describeEffective = [&]() {
        const nxis::AppConfig eff = control.effectiveConfig();
        NXIS_LOGI("effective camera modes: head_mode=%s wrist_mode=%s rotation_mode=%s "
                  "rot=(hl=%d,hr=%d,wl=%d,wr=%d) state=%s",
                  eff.headMode.c_str(), eff.wristMode.c_str(), control.rotationMode().c_str(),
                  eff.rotation.headLeft, eff.rotation.headRight,
                  eff.rotation.wristLeft, eff.rotation.wristRight, statePath.c_str());
        describeCamera("head ", eff.head);
        describeCamera("left ", eff.left);
        describeCamera("right", eff.right);
    };
    describeEffective();

    // ZMQ preview publisher; failure is non-fatal for UDP capture.
    if (baseCfg.previewCombined || baseCfg.previewIndividual || baseCfg.depthPreview) {
        std::string previewErr;
        if (!preview.start(previewErr)) NXIS_LOGW("preview publisher not started: %s", previewErr.c_str());
    }

    // PICO XRobotoolkit TCP control and H.264 stream (enabled by default).
    if (baseCfg.picoEnabled) {
        std::string picoErr;
        if (!pico.start(picoErr)) {
            NXIS_LOGW("PICO stream server not started: %s", picoErr.c_str());
        }
    } else {
        NXIS_LOGI("[pico] disabled (pico_enabled=0 or --no-pico)");
    }

    if (!server || !server->start(err)) {
        NXIS_LOGE("failed to start: %s", err.c_str());
        pico.stop();
        preview.stop();
        hub.restore();
        return 1;
    }

    // HTTP camera management API; accesses current StreamServer via callback.
    nxis::CameraApi api(baseCfg, control, preview,
                        [&]() -> std::shared_ptr<nxis::StreamServer> {
                            std::lock_guard<std::mutex> lock(serverMutex);
                            return server;
                        },
                        rebuild);
    std::string apiErr;
    if (!api.start(apiErr)) {
        NXIS_LOGE("failed to start camera api: %s", apiErr.c_str());
        server->stop();
        pico.stop();
        preview.stop();
        hub.restore();
        return 1;
    }

    // Keep lock hold brief so API threads can rebuild the pipeline.
    while (!g_stop) {
        struct timespec ts {0, 100 * 1000 * 1000};
        nanosleep(&ts, nullptr);
        std::lock_guard<std::mutex> lock(serverMutex);
        if (server) server->printStatsIfDue();
    }

    NXIS_LOGI("stopping...");
    api.stop();
    pico.stop();
    preview.stop();
    {
        std::lock_guard<std::mutex> lock(serverMutex);
        if (server) server->stop();
    }
    // Restore stock video_hub only if we stopped it, after capture stops; restore() is bounded by retries/timeouts.
    hub.restore();
    NXIS_LOGI("bye");
    return 0;
}
