// image_server: captures camera streams, encodes them, and serves UDP 8823 recording streams
// alongside optional PICO XRoboToolkit H.264 streaming.
//
// Each UDP stream is sent with an upstream-compatible image_id header (see include/image_id.h):
//   0x01  head_camera (USB stereo 1280x480, or D435i RGB padded to 1280x480 left half)  JPEG
//   0x02  left_camera RGB                                                               JPEG
//   0x03  left_camera depth                                                             Z16, optional Zstd
//   0x04  right_camera RGB                                                              JPEG
//   0x05  right_camera depth (or D435i head depth in d435i mode)                        Z16, optional Zstd
//
// Configuration is loaded solely from configs/camera.config.
// Missing or disconnected cameras emit black/zero frames and retry automatically.

#include <arpa/inet.h>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ifaddrs.h>
#include <netinet/in.h>
#include <string>

#include "camera_slots.h"
#include "common.h"
#include "config.h"
#include "pico_server.h"
#include "realsense_pipeline.h"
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
            if (result == "eth0") break;
        }
    }
    freeifaddrs(list);
    return result;
}

volatile std::sig_atomic_t g_stop = 0;

void onSignal(int) { g_stop = 1; }

void describeCamera(const char* label, bool enabled, const nxis::CameraSettings& cam) {
    if (!enabled || cam.type == "none") {
        NXIS_LOGI("%s camera: none", label);
    } else if (cam.type == "realsense") {
        NXIS_LOGI("%s camera: realsense %s, color %dx%d @ %d fps, depth %dx%d @ %d fps", label, cam.device.c_str(),
                  cam.width, cam.height, cam.fps, cam.depthWidth, cam.depthHeight, cam.depthFps);
    } else {
        NXIS_LOGI("%s camera: usb %s, %dx%d @ %d fps", label, cam.device.c_str(), cam.width, cam.height, cam.fps);
    }
}

}  // namespace

int main(int argc, char** argv) {
    struct sigaction sa{};
    sa.sa_handler = onSignal;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);
    sigaction(SIGHUP, &sa, nullptr);
    std::signal(SIGPIPE, SIG_IGN);

    nxis::CliOptions cli;
    std::string err;
    if (!nxis::parseCliArgs(argc, argv, cli, err)) {
        NXIS_LOGE("%s", err.c_str());
        NXIS_LOGE("usage: image_server [--no-pico] [--pico-host HOST] [--pico-port N] [--pico-camera-name NAME]");
        return 1;
    }
    if (cli.help) {
        std::printf("usage: image_server [--no-pico] [--pico-host HOST] [--pico-port N] [--pico-camera-name NAME]\n"
                    "  --no-pico            disable PICO4U/VR TCP control and H.264 stream\n"
                    "  --pico-host HOST     PICO control TCP listen host (default 0.0.0.0)\n"
                    "  --pico-port N        PICO control TCP port (default 13579)\n"
                    "  --pico-camera-name   accepted camera id (default VR for XRoboToolkit PICO4U)\n");
        return 0;
    }

    const std::string configPath = nxis::findConfigPath();
    nxis::AppConfig cfg;
    if (!nxis::loadConfig(configPath, cfg, err)) {
        NXIS_LOGE("invalid configuration: %s", err.c_str());
        return 1;
    }
    if (cli.hasPicoEnabled) cfg.picoEnabled = cli.picoEnabled;
    if (cli.hasPicoHost) cfg.picoHost = cli.picoHost;
    if (cli.hasPicoPort) cfg.picoPort = cli.picoPort;
    if (cli.hasPicoCameraName) cfg.picoCameraName = cli.picoCameraName;

    if (const char* iface = std::getenv("WBC_NETWORK_INTERFACE"); iface != nullptr && iface[0] != '\0') {
        cfg.networkInterface = iface;
    } else if (cfg.networkInterface.empty() || cfg.networkInterface == "auto" ||
               !interfaceExists(cfg.networkInterface) ||
               (cfg.networkInterface == "eth0" && !interfaceHasRobotAddress("eth0"))) {
        const std::string detected = detectRobotInterface();
        if (!detected.empty() && detected != cfg.networkInterface) {
            NXIS_LOGW("configured DDS interface '%s' is unavailable or has no 192.168.123.x address; using '%s'",
                      cfg.networkInterface.c_str(), detected.c_str());
            cfg.networkInterface = detected;
        }
    }

    NXIS_LOGI("config: %s", configPath.c_str());
    NXIS_LOGI("camera modes: head_mode=%s wrist_mode=%s pico_rot=(l=%d,r=%d)",
              cfg.headMode.c_str(), cfg.wristMode.c_str(), cfg.rotation.headLeft, cfg.rotation.headRight);
    // Verify the configured USB camera nodes against the runtime USB/V4L2 identity before any
    // capture starts: a slot must never be bound to the wrong camera (head stereo vs. the front
    // camera that reports the same serial, wrist RGB vs. head, capture node vs. metadata node).
    // RealSense slots and disabled slots are not touched.
    {
        const nxis::SlotResolveResult slots = nxis::resolveCameraSlots(cfg);
        for (const std::string& warning : slots.warnings) {
            NXIS_LOGW("camera identity: %s", warning.c_str());
        }
        for (const nxis::SlotReport& report : slots.reports) {
            if (report.refused) {
                NXIS_LOGE("camera slot %s refused (no stream): %s", report.slot.c_str(), report.note.c_str());
            } else if (report.changed) {
                NXIS_LOGW("camera slot %s: %s -> %s (%s)", report.slot.c_str(), report.configured.c_str(),
                          report.device.c_str(), report.note.c_str());
            } else if (report.verified) {
                NXIS_LOGI("camera slot %s verified: %s", report.slot.c_str(), report.identity.c_str());
            } else {
                NXIS_LOGW("camera slot %s unverified: %s", report.slot.c_str(), report.note.c_str());
            }
        }
    }

    describeCamera("head ", cfg.headEnabled, cfg.head);
    describeCamera("left ", cfg.leftEnabled, cfg.left);
    describeCamera("right", cfg.rightEnabled, cfg.right);

    // Enumerate connected RealSense cameras directly via librealsense2 SDK when any RealSense camera is enabled.
    const bool usesRealsense = (cfg.headEnabled && cfg.head.type == "realsense") ||
                               (cfg.leftEnabled && cfg.left.type == "realsense") ||
                               (cfg.rightEnabled && cfg.right.type == "realsense");
    if (usesRealsense) {
        const auto devices = nxis::enumerateRealsenseDevices();
        if (devices.empty()) {
            NXIS_LOGW("RealSense SDK enumeration: 0 devices currently connected");
        } else {
            for (const auto& [serial, model] : devices) {
                NXIS_LOGI("RealSense SDK detected: serial=%s model=%s", serial.c_str(), model.c_str());
            }
        }
    }

    nxis::VideoHubControlConfig hubCfg;
    hubCfg.mode = cfg.videoHubControl;
    hubCfg.service = cfg.videoHubService;
    hubCfg.network_interface = cfg.networkInterface;
    hubCfg.rpc_timeout_ms = cfg.videoHubRpcTimeoutMs;
    hubCfg.release_timeout_ms = cfg.videoHubReleaseTimeoutMs;
    hubCfg.restore_retries = cfg.videoHubRestoreRetries;
    nxis::VideoHubControl hub(hubCfg);
    if (hubCfg.mode != "disabled") {
        NXIS_LOGI("DDS interface for SDK2 service control: %s", cfg.networkInterface.c_str());
    }
    hub.loadOwnershipRecord();
    {
        const bool need_head = cfg.headEnabled && cfg.head.type != "none";
        const std::string head_device = (need_head && cfg.head.type == "usb") ? cfg.head.device : std::string();
        std::string hubErr;
        if (!hub.prepareForCapture(need_head, head_device, hubErr)) {
            NXIS_LOGE("cannot prepare head camera: %s", hubErr.c_str());
            hub.restore();
            return 1;
        }
    }

    nxis::PicoServer pico;
    nxis::PicoOptions picoOpts;
    picoOpts.enabled = cfg.picoEnabled;
    picoOpts.host = cfg.picoHost;
    picoOpts.port = cfg.picoPort;
    picoOpts.cameraName = cfg.picoCameraName;
    picoOpts.headStereo = cfg.headMode != "d435i";
    picoOpts.statsIntervalSec = cfg.statsIntervalSec;
    pico.setOptions(picoOpts);
    pico.setRotations(cfg.rotation, cfg.headMode != "d435i");

    if (cfg.picoEnabled) {
        std::string picoErr;
        if (!pico.start(picoErr)) {
            NXIS_LOGW("PICO stream server not started: %s", picoErr.c_str());
        }
    } else {
        NXIS_LOGI("[pico] disabled (pico_enabled=0 or --no-pico)");
    }

    nxis::StreamServer server(cfg, &pico);
    if (!server.start(err)) {
        NXIS_LOGE("failed to start stream server: %s", err.c_str());
        pico.stop();
        hub.restore();
        return 1;
    }

    server.run(&g_stop);

    NXIS_LOGI("stopping...");
    pico.stop();
    server.stop();
    hub.restore();
    NXIS_LOGI("bye");
    return 0;
}
