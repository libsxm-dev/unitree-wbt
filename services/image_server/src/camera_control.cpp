// Camera management: merges camera.config (defaults), camera_state.json (user overrides),
// and realsense.config (legacy D405 left/right order) into the effective config, and
// provides detection, persistence, wrist swapping, and absolute rotation.
//
// Head and wrist cameras are configured independently of the end-effector type:
//   head:  stereo (USB stereo) / d435i (RealSense D435i RGB + depth) / none
//   wrist: d405 (dual RealSense D405) / rgb (dual USB RGB) / none
//
// Rotation only affects display/PICO streams, not UDP capture. Swapping updates source mapping only.
// Persistence writes to a temp file and atomically renames; in-memory state is unchanged on failure.
#include "camera_control.h"

#include <dirent.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
#include <unordered_map>

#include "common.h"
#include "udev_rules.h"

namespace nxis {
namespace {

bool validSerial(const std::string& serial) {
    if (serial.empty() || serial.size() > 64) return false;
    for (char c : serial) {
        if (!(std::isalnum(static_cast<unsigned char>(c)) || c == '.' || c == '_' || c == '-')) return false;
    }
    return true;
}

std::string trim(std::string text) {
    const auto first = text.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) return {};
    const auto last = text.find_last_not_of(" \t\r\n");
    return text.substr(first, last - first + 1);
}

// Read ID_SERIAL_SHORT and ID_MODEL via udevadm.
struct UsbIdentity {
    std::string serial;
    std::string model;
};

UsbIdentity identityOfDevice(const std::string& device) {
    UsbIdentity out;
    const std::string command = "udevadm info --query=property --name=" + device + " 2>/dev/null";
    FILE* pipe = popen(command.c_str(), "r");
    if (!pipe) return out;
    char buffer[512];
    while (fgets(buffer, sizeof(buffer), pipe)) {
        const std::string line(buffer);
        const std::string serialPrefix = "ID_SERIAL_SHORT=";
        const std::string modelPrefix = "ID_MODEL=";
        if (line.compare(0, serialPrefix.size(), serialPrefix) == 0) out.serial = trim(line.substr(serialPrefix.size()));
        else if (line.compare(0, modelPrefix.size(), modelPrefix) == 0) out.model = trim(line.substr(modelPrefix.size()));
        if (!out.serial.empty() && !out.model.empty()) break;
    }
    pclose(pipe);
    return out;
}

struct UdevMapping {
    std::string left;
    std::string right;
    bool found = false;
};

UdevMapping readUdevMappings(const std::string& path = "/etc/udev/rules.d/99-usb-cameras.rules") {
    UdevMapping mapping;
    std::ifstream in(path);
    if (!in) return mapping;
    std::string line;
    while (std::getline(in, line)) {
        const bool isLeft = line.find("cam_wrist_left") != std::string::npos;
        const bool isRight = line.find("cam_wrist_right") != std::string::npos;
        if (!isLeft && !isRight) continue;
        const auto attrPos = line.find("ATTRS{serial}==");
        if (attrPos == std::string::npos) continue;
        const auto open = line.find('"', attrPos);
        const auto close = open == std::string::npos ? std::string::npos : line.find('"', open + 1);
        if (open == std::string::npos || close == std::string::npos) continue;
        const std::string serial = line.substr(open + 1, close - open - 1);
        if (isLeft) mapping.left = serial;
        else mapping.right = serial;
        mapping.found = true;
    }
    return mapping;
}

// Replace only the serial numbers for wrist symlinks; preserve all other lines.
bool rewriteUdevSerials(const std::string& path, const std::string& left, const std::string& right,
                        std::string& err) {
    std::ifstream in(path);
    if (!in) {
        err = "cannot open " + path + ": " + errnoString(errno);
        return false;
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    const std::string content = ss.str();
    std::string output;
    std::istringstream lines(content);
    std::string line;
    bool sawLeft = false;
    bool sawRight = false;
    while (std::getline(lines, line)) {
        const bool isLeft = line.find("cam_wrist_left") != std::string::npos;
        const bool isRight = line.find("cam_wrist_right") != std::string::npos;
        if (isLeft || isRight) {
            const std::string& target = isLeft ? left : right;
            const auto attrPos = line.find("ATTRS{serial}==");
            if (attrPos != std::string::npos) {
                const auto open = line.find('"', attrPos);
                const auto close = open == std::string::npos ? std::string::npos : line.find('"', open + 1);
                if (open != std::string::npos && close != std::string::npos)
                    line.replace(open + 1, close - open - 1, target);
            }
            if (isLeft) sawLeft = true;
            else sawRight = true;
        }
        output += line;
        output += '\n';
    }
    if (!sawLeft || !sawRight) {
        err = "udev rules file has no wrist camera mappings: " + path;
        return false;
    }
    const std::string tmp = path + ".wbctmp";
    {
        std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
        if (!out) {
            err = "cannot write " + tmp + ": " + errnoString(errno);
            return false;
        }
        out << output;
    }
    if (::rename(tmp.c_str(), path.c_str()) != 0) {
        err = "cannot replace " + path + ": " + errnoString(errno);
        std::remove(tmp.c_str());
        return false;
    }
    const int rc = std::system("udevadm control --reload-rules >/dev/null 2>&1; udevadm trigger >/dev/null 2>&1");
    (void)rc;
    return true;
}

// List RealSense devices as (serial, model) via the bundled get_realsense helper.
std::vector<std::pair<std::string, std::string>> queryRealsenseDevices() {
    std::vector<std::pair<std::string, std::string>> out;
    std::string tool = "get_realsense";
    if (access(tool.c_str(), X_OK) != 0) {
        // Resolve get_realsense relative to /proc/self/exe.
        char exe[PATH_MAX];
        const ssize_t n = readlink("/proc/self/exe", exe, sizeof(exe) - 1);
        if (n > 0) {
            exe[n] = '\0';
            const std::string path(exe);
            const size_t slash = path.find_last_of('/');
            if (slash != std::string::npos) {
                const std::string candidate = path.substr(0, slash + 1) + "get_realsense";
                if (access(candidate.c_str(), X_OK) == 0) tool = candidate;
            }
        }
    }
    FILE* pipe = popen((tool + " 2>/dev/null").c_str(), "r");
    if (!pipe) return out;
    char buffer[512];
    std::string output;
    while (fgets(buffer, sizeof(buffer), pipe)) output += buffer;
    pclose(pipe);
    std::ifstream lines(output);
    std::string line;
    while (std::getline(lines, line)) {
        line = trim(line);
        if (line.empty()) continue;
        if (line.find("Found") != std::string::npos || line.find("No RealSense") != std::string::npos) continue;
        // Format: serial<TAB>model (also accepts legacy serial-only lines).
        const auto tab = line.find('\t');
        const std::string serial = trim(line.substr(0, tab));
        const std::string model = tab == std::string::npos ? std::string() : trim(line.substr(tab + 1));
        if (!serial.empty()) out.emplace_back(serial, model.empty() ? "realsense" : model);
    }
    return out;
}

}  // namespace

CameraControl::CameraControl(AppConfig base, std::string statePath, std::string realsenseConfigPath,
                             bool legacyMode, bool legacyHeadRotate180)
    : base_(std::move(base)), statePath_(std::move(statePath)), realsenseConfigPath_(std::move(realsenseConfigPath)),
      legacyMode_(legacyMode), legacyHeadRotate180_(legacyHeadRotate180),
      previewRotationMode_(base_.rotationMode) {}

bool CameraControl::initialize(std::string& err) {
    CameraStateStore store(statePath_);
    bool exists = false;
    CameraState loaded;
    if (!store.load(loaded, exists, err)) {
        // Move corrupt state file aside and fall back to defaults so startup succeeds.
        std::string qerr;
        if (!quarantineCorruptState(statePath_, qerr)) {
            err += "; " + qerr;
            return false;
        }
        NXIS_LOGW("camera state file is corrupt, moved aside (%s); starting with defaults", qerr.c_str());
        err.clear();
        exists = false;
        loaded = CameraState();
    }
    stateExists_ = exists;
    state_ = loaded;

    // Migrate legacy state files that only contain mode.
    if (state_.headType.empty() && state_.wristType.empty()) {
        if (state_.mode == "none") { state_.headType = "none"; state_.wristType = "none"; }
        else if (state_.mode == "rgb") { state_.headType = "stereo"; state_.wristType = "rgb"; }
        else if (state_.mode == "d405") { state_.headType = "stereo"; state_.wristType = "d405"; }
    }
    if (!legacyMode_) {
        if (!state_.headType.empty()) base_.headMode = state_.headType;
        if (!state_.wristType.empty()) base_.wristMode = state_.wristType;
    }

    // rotation_mode precedence: state file > camera.config > "service".
    if (state_.hasRotationMode && (state_.rotationMode == "preview" || state_.rotationMode == "service")) {
        previewRotationMode_ = state_.rotationMode;
    } else if (base_.rotationMode == "preview" || base_.rotationMode == "service") {
        previewRotationMode_ = base_.rotationMode;
    } else {
        previewRotationMode_ = "service";
    }

    // Fall back to camera.config rotation when state has none; default to 0.
    if (!state_.hasRotation && base_.rotationKeysPresent) {
        state_.hasRotation = true;
        state_.rotation = base_.rotation;
    }
    if (!state_.hasRotation) state_.rotation = base_.rotation;

    // camera_state.json head_type/wrist_type take precedence over legacy launch args
    // so existing modes are not overwritten when only --head is passed.
    if (legacyMode_) {
        if (state_.headType.empty()) {
            state_.headType = base_.headMode;
        }
        if (state_.wristType.empty()) {
            state_.wristType = base_.wristMode;
        }
        // Clear incompatible device/serial mappings for the active wrist type.
        if (state_.wristType == "d405") {
            state_.wristLeftDevice.clear();
            state_.wristRightDevice.clear();
        } else if (state_.wristType == "rgb") {
            state_.d405Serials.clear();
        }
        // Preserve user rotation settings; apply legacy defaults only if neither state nor config defines rotation.
        if (!state_.hasRotation && !base_.rotationKeysPresent) {
            state_.hasRotation = true;
            state_.rotation.headLeft = legacyHeadRotate180_ ? 180 : 0;
            state_.rotation.headRight = legacyHeadRotate180_ ? 180 : 0;
            state_.rotation.wristLeft = 0;
            state_.rotation.wristRight = 0;
        }
        NXIS_LOGI("legacy launch resolved: head_type=%s wrist_type=%s (state_exists=%d)",
                  state_.headType.c_str(), state_.wristType.c_str(), stateExists_ ? 1 : 0);
    }
    return true;
}

CameraControl::Resolved CameraControl::resolve() const {
    Resolved result;
    result.headType = state_.headType.empty() ? base_.headMode : state_.headType;
    result.wristType = state_.wristType.empty() ? base_.wristMode : state_.wristType;
    if (result.headType.empty()) result.headType = base_.head.type == "realsense" ? "d435i" : "stereo";
    if (result.wristType.empty()) result.wristType = base_.left.type == "realsense" ? "d405" : "rgb";

    // Legacy ~/realsense.config defines D405 left/right order.
    if (result.wristType == "d405") {
        if (!loadRealsenseSerials(result.d405Serials)) result.d405Serials = state_.d405Serials;
        result.hasD405Serials = result.d405Serials.size() == 2;
        if (result.d405Serials.size() != 2 && !base_.left.device.empty() && !base_.right.device.empty()) {
            // Fall back to camera.config serials.
            if (base_.left.type == "realsense" && base_.right.type == "realsense") {
                result.d405Serials = {base_.left.device, base_.right.device};
                result.hasD405Serials = true;
            }
        }
    }
    result.wristLeftSerial = !state_.wristLeftSerial.empty()
                                 ? state_.wristLeftSerial
                                 : ((result.wristType == "d405" && base_.left.type == "realsense") ||
                                            (result.wristType == "rgb" && base_.left.type == "usb")
                                        ? base_.left.device
                                        : std::string());
    result.wristRightSerial = !state_.wristRightSerial.empty()
                                  ? state_.wristRightSerial
                                  : ((result.wristType == "d405" && base_.right.type == "realsense") ||
                                             (result.wristType == "rgb" && base_.right.type == "usb")
                                         ? base_.right.device
                                         : std::string());
    // USB RGB wrists use fixed udev device nodes; precedence: state > camera.config > detect().
    result.wristLeftDevice = !state_.wristLeftDevice.empty()
                                 ? state_.wristLeftDevice
                                 : (base_.left.type == "usb" ? base_.left.device : std::string());
    result.wristRightDevice = !state_.wristRightDevice.empty()
                                  ? state_.wristRightDevice
                                  : (base_.right.type == "usb" ? base_.right.device : std::string());
    if (result.wristType == "d405" && result.hasD405Serials) {
        result.wristLeftSerial = result.d405Serials[0];
        result.wristRightSerial = result.d405Serials[1];
    }
    if (result.wristType == "rgb") {
        // Prefer existing /dev/cam_wrist_* nodes before falling back to detect("rgb").
        if (result.wristLeftDevice.empty()) {
            struct stat st {};
            if (::stat("/dev/cam_wrist_left", &st) == 0 && S_ISCHR(st.st_mode)) {
                result.wristLeftDevice = "/dev/cam_wrist_left";
            }
        }
        if (result.wristRightDevice.empty()) {
            struct stat st {};
            if (::stat("/dev/cam_wrist_right", &st) == 0 && S_ISCHR(st.st_mode)) {
                result.wristRightDevice = "/dev/cam_wrist_right";
            }
        }
        if (result.wristLeftDevice.empty() || result.wristRightDevice.empty()) {
            const CameraDetection d = detect("rgb");
            auto findDevice = [&](const std::string& serial) {
                for (size_t i = 0; i < d.devices.size(); ++i)
                    if (!serial.empty() && d.devices[i].second == serial) return d.devices[i].first;
                return std::string();
            };
            auto findDeviceBySubstr = [&](const std::string& substr) {
                for (size_t i = 0; i < d.devices.size(); ++i)
                    if (!substr.empty() && d.devices[i].second.find(substr) != std::string::npos) {
                        return std::make_pair(d.devices[i].first, d.devices[i].second);
                    }
                return std::make_pair(std::string(), std::string());
            };
            if (result.wristLeftDevice.empty()) result.wristLeftDevice = findDevice(result.wristLeftSerial);
            if (result.wristRightDevice.empty()) result.wristRightDevice = findDevice(result.wristRightSerial);

            if (d.hasWristPair &&
                (result.wristLeftDevice.empty() || result.wristRightDevice.empty())) {
                const auto leftMatch = findDeviceBySubstr(d.wristPair.first);
                const auto rightMatch = findDeviceBySubstr(d.wristPair.second);
                if (result.wristLeftDevice.empty() && !leftMatch.first.empty()) {
                    result.wristLeftDevice = leftMatch.first;
                    if (result.wristLeftSerial.empty()) result.wristLeftSerial = leftMatch.second;
                }
                if (result.wristRightDevice.empty() && !rightMatch.first.empty()) {
                    result.wristRightDevice = rightMatch.first;
                    if (result.wristRightSerial.empty()) result.wristRightSerial = rightMatch.second;
                }
            }
        }
        // Keep fixed udev nodes even when disconnected; capture retries automatically on hotplug.
        if (result.wristLeftDevice.empty()) result.wristLeftDevice = "/dev/cam_wrist_left";
        if (result.wristRightDevice.empty()) result.wristRightDevice = "/dev/cam_wrist_right";
    }
    result.headSerial = !state_.headSerial.empty() ? state_.headSerial : base_.head.device;
    return result;
}

AppConfig CameraControl::applyToConfig(const AppConfig& base) const {
    AppConfig cfg = base;
    const Resolved r = resolve();
    cfg.headMode = r.headType;
    cfg.wristMode = r.wristType;
    cfg.headEnabled = r.headType != "none";
    cfg.leftEnabled = r.wristType != "none";
    cfg.rightEnabled = r.wristType != "none";

    if (r.headType == "none") {
        cfg.head.type = "none";
        cfg.head.device.clear();
    } else if (r.headType == "d435i") {
        cfg.head.type = "realsense";
        cfg.head.device = r.headSerial;
    } else {
        cfg.head.type = "usb";
        if (cfg.head.device.empty()) cfg.head.device = "/dev/cam_head";
    }

    if (r.wristType == "none") {
        cfg.left.type = "none";
        cfg.right.type = "none";
        cfg.left.device.clear();
        cfg.right.device.clear();
    } else if (r.wristType == "d405") {
        cfg.left.type = "realsense";
        cfg.right.type = "realsense";
        cfg.left.device = r.wristLeftSerial;
        cfg.right.device = r.wristRightSerial;
    } else {
        cfg.left.type = "usb";
        cfg.right.type = "usb";
        cfg.left.device = r.wristLeftDevice;
        cfg.right.device = r.wristRightDevice;
    }
    if (state_.hasRotation) cfg.rotation = state_.rotation;
    return cfg;
}

AppConfig CameraControl::effectiveConfig() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return applyToConfig(base_);
}

std::string CameraControl::mode() const {
    std::lock_guard<std::mutex> lock(mutex_);
    const Resolved r = resolve();
    if (r.headType == "none" && r.wristType == "none") return "none";
    if (r.headType == "stereo" && r.wristType == "rgb") return "rgb";
    if (r.wristType == "d405") return "d405";
    return "custom";
}

std::string CameraControl::headType() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return resolve().headType;
}

std::string CameraControl::wristType() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return resolve().wristType;
}

std::string CameraControl::headSerial() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return resolve().headSerial;
}

std::string CameraControl::wristLeftSerial() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return resolve().wristLeftSerial;
}

std::string CameraControl::wristRightSerial() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return resolve().wristRightSerial;
}

std::vector<std::string> CameraControl::d405Serials() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return resolve().d405Serials;
}

std::string CameraControl::rotationMode() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return previewRotationMode_;
}

void CameraControl::setPreviewRotationMode(const std::string& mode) {
    const std::string normalized = (mode == "preview") ? "preview" : "service";
    std::lock_guard<std::mutex> lock(mutex_);
    if (state_.hasRotationMode && previewRotationMode_ == normalized && state_.rotationMode == normalized) {
        return;
    }
    previewRotationMode_ = normalized;
    state_.hasRotationMode = true;
    state_.rotationMode = normalized;
    CameraStateStore store(statePath_);
    std::string err;
    if (!store.save(state_, err)) {
        NXIS_LOGW("persist rotation_mode=%s failed: %s", normalized.c_str(), err.c_str());
    } else {
        stateExists_ = true;
    }
}

std::string CameraControl::previewRotationMode() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return previewRotationMode_;
}

CameraRotations CameraControl::rotations() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return state_.hasRotation ? state_.rotation : base_.rotation;
}

bool CameraControl::loadRealsenseSerials(std::vector<std::string>& serials) const {
    serials.clear();
    std::ifstream in(realsenseConfigPath_);
    if (!in) return false;
    std::string line;
    while (std::getline(in, line)) {
        line = trim(line);
        if (!line.empty()) serials.push_back(line);
    }
    return serials.size() == 2;
}

bool CameraControl::writeRealsenseSerials(const std::vector<std::string>& serials, std::string& err) const {
    if (serials.size() != 2) {
        err = "realsense.config requires exactly two serials";
        return false;
    }
    for (const std::string& serial : serials) {
        if (!validSerial(serial)) {
            err = "invalid RealSense serial: " + serial;
            return false;
        }
    }
    if (serials[0] == serials[1]) {
        err = "left and right RealSense serials must differ";
        return false;
    }
    if (!realsenseConfigPath_.empty()) {
        const std::string tmp = realsenseConfigPath_ + ".wbctmp";
        {
            std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
            if (!out) {
                err = "cannot write " + tmp + ": " + errnoString(errno);
                return false;
            }
            out << serials[0] << '\n' << serials[1] << '\n';
        }
        if (::rename(tmp.c_str(), realsenseConfigPath_.c_str()) != 0) {
            err = "cannot replace " + realsenseConfigPath_ + ": " + errnoString(errno);
            std::remove(tmp.c_str());
            return false;
        }
    }
    return true;
}

bool CameraControl::swapUdevMappings(const std::string& oldLeft, const std::string& oldRight, std::string& err) const {
    return rewriteUdevSerials("/etc/udev/rules.d/99-usb-cameras.rules", oldRight, oldLeft, err);
}

// Write full serial-bound udev rules (with permissions) so symlinks survive reboot and hotplug.
bool CameraControl::ensureUdevRules(std::string& err) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return persistUdevRules(base_.udevRulesPath, err);
}

// Caller must hold mutex_ (std::mutex is non-recursive).
bool CameraControl::persistUdevRules(const std::string& path, std::string& err) const {
    if (path.empty()) return true;
    const Resolved r = resolve();
    std::vector<UdevRuleTarget> targets;

    if (r.wristType == "rgb") {
        // Only write rules for valid USB serials (exclude /dev/ paths).
        auto isUsbSerial = [](const std::string& s) {
            return !s.empty() && s.rfind("/dev/", 0) != 0 && validSerial(s);
        };
        std::string left = isUsbSerial(r.wristLeftSerial) ? r.wristLeftSerial : std::string();
        std::string right = isUsbSerial(r.wristRightSerial) ? r.wristRightSerial : std::string();
        if (left.empty() && base_.left.type == "usb" && isUsbSerial(base_.left.device)) left = base_.left.device;
        if (right.empty() && base_.right.type == "usb" && isUsbSerial(base_.right.device)) right = base_.right.device;
        if (!left.empty() && !right.empty()) {
            UdevRuleTarget l;
            l.link = "cam_wrist_left";
            l.serial = left;
            targets.push_back(l);
            UdevRuleTarget rr;
            rr.link = "cam_wrist_right";
            rr.serial = right;
            targets.push_back(rr);
        } else {
            NXIS_LOGW("wrist_type=rgb but valid USB wrist serials not resolved (left='%s', right='%s'); "
                      "preserving existing udev rules",
                      left.c_str(), right.c_str());
        }
    }
    // Do not bind head USB stereo cameras by serial (they may share a generic serial
    // such as 01.00.00); preserve existing rules.
    if (r.headType == "stereo") {
        const std::string headSerial = state_.headSerial.empty() ? base_.head.device : state_.headSerial;
        if (!headSerial.empty() && headSerial.rfind("/dev/", 0) != 0) {
            NXIS_LOGW("head camera serial '%s' is not used for udev binding (head serials may be duplicated); "
                      "existing head rules are preserved", headSerial.c_str());
        }
    }
    if (targets.empty()) {
        return true;  // No bindable USB cameras (D405/D435i are addressed by serial).
    }
    return writeUdevRules(path, targets, err);
}

CameraDetection CameraControl::detect(const std::string& mode) const {
    CameraDetection detection;
    detection.mode = mode;

    DIR* dir = opendir("/dev");
    if (dir) {
        std::set<std::string> serials;
        dirent* entry = nullptr;
        while ((entry = readdir(dir)) != nullptr) {
            const std::string name = entry->d_name;
            if (name.rfind("video", 0) != 0) continue;
            const std::string device = "/dev/" + name;
            const UsbIdentity identity = identityOfDevice(device);
            if (identity.serial.empty()) continue;
            detection.devices.emplace_back(device, identity.serial);
            detection.deviceModels.push_back(identity.model);
            serials.insert(identity.serial);
            if (identity.serial.find("01.00.00") != std::string::npos) detection.head = true;
        }
        closedir(dir);

        static const std::array<std::pair<const char*, const char*>, 3> pairs = {{
            {"JR0001", "JR0002"},
            {"0001", "0002"},
            {"HHW001", "HHW002"},
        }};
        for (const auto& pair : pairs) {
            const bool hasLeft = std::any_of(serials.begin(), serials.end(), [&](const std::string& s) {
                return s.find(pair.first) != std::string::npos;
            });
            const bool hasRight = std::any_of(serials.begin(), serials.end(), [&](const std::string& s) {
                return s.find(pair.second) != std::string::npos;
            });
            if (hasLeft && hasRight) {
                detection.hasWristPair = true;
                detection.wristPair = {pair.first, pair.second};
                break;
            }
        }
    }

    const auto rsDevices = queryRealsenseDevices();
    for (const auto& dev : rsDevices) {
        detection.rsDevices.push_back(dev);
        if (dev.second.find("435") != std::string::npos || dev.second.find("D435") != std::string::npos) {
            detection.headRealsense = true;
            detection.d435Serials.push_back(dev.first);
        } else {
            detection.d405Serials.push_back(dev.first);
        }
    }
    return detection;
}

CameraConfigResult CameraControl::configure(const std::string& headType, const std::string& wristType,
                                            const std::optional<std::string>& headSerial,
                                            const std::optional<std::string>& wristLeft,
                                            const std::optional<std::string>& wristRight,
                                            const std::optional<std::vector<std::string>>& d405Serials) {
    CameraConfigResult result;
    if (headType != "stereo" && headType != "d435i" && headType != "none") {
        result.error = "head_type must be stereo, d435i or none";
        result.httpStatus = 400;
        return result;
    }
    if (wristType != "rgb" && wristType != "d405" && wristType != "none") {
        result.error = "wrist_type must be rgb, d405 or none";
        result.httpStatus = 400;
        return result;
    }
    // Auto-detect serials when omitted.
    std::optional<std::string> headSerialResolved = headSerial;
    std::optional<std::vector<std::string>> d405Resolved = d405Serials;
    if ((headType == "d435i" && !headSerialResolved) || (wristType == "d405" && !d405Resolved)) {
        const CameraDetection detected = detect(headType + "+" + wristType);
        result.detection = detected;
        if (headType == "d435i" && !headSerialResolved) {
            if (detected.d435Serials.empty()) {
                result.error = "no D435i camera detected";
                result.httpStatus = 409;
                return result;
            }
            headSerialResolved = detected.d435Serials[0];
        }
        if (wristType == "d405" && !d405Resolved) {
            if (detected.d405Serials.size() < 2) {
                result.error = "need two D405 cameras, detected " + std::to_string(detected.d405Serials.size());
                result.httpStatus = 409;
                return result;
            }
            d405Resolved = std::vector<std::string>{detected.d405Serials[0], detected.d405Serials[1]};
        }
    }

    std::lock_guard<std::mutex> lock(mutex_);
    CameraState next = state_;
    next.headType = headType;
    next.wristType = wristType;

    if (headType == "d435i") {
        const std::string serial = headSerialResolved ? *headSerialResolved : base_.head.device;
        if (!validSerial(serial)) {
            result.error = "invalid head camera serial";
            result.httpStatus = 400;
            return result;
        }
        next.headSerial = serial;
    } else if (wristType == "d405") {
        std::vector<std::string> serials = d405Resolved ? *d405Resolved : resolve().d405Serials;
        if (serials.size() != 2) {
            result.error = "d405 wrist mode requires exactly two serials";
            result.httpStatus = 400;
            return result;
        }
        if (serials[0] == serials[1]) {
            result.error = "left and right D405 serials must differ";
            result.httpStatus = 400;
            return result;
        }
        if (!writeRealsenseSerials(serials, result.error)) {
            result.httpStatus = 500;
            return result;
        }
        next.d405Serials = serials;
        next.wristLeftSerial = serials[0];
        next.wristRightSerial = serials[1];
    } else if (wristType == "rgb") {
        std::string left = wristLeft ? *wristLeft : resolve().wristLeftSerial;
        std::string right = wristRight ? *wristRight : resolve().wristRightSerial;
        if (left.empty() || right.empty()) {
            const CameraDetection d = detect("rgb");
            if (d.hasWristPair) {
                if (left.empty()) {
                    for (const auto& [dev, sn] : d.devices) {
                        if (sn.find(d.wristPair.first) != std::string::npos) {
                            left = sn;
                            break;
                        }
                    }
                }
                if (right.empty()) {
                    for (const auto& [dev, sn] : d.devices) {
                        if (sn.find(d.wristPair.second) != std::string::npos) {
                            right = sn;
                            break;
                        }
                    }
                }
            }
        }
        if (!validSerial(left) || !validSerial(right)) {
            result.error = "invalid wrist serial";
            result.httpStatus = 400;
            return result;
        }
        if (left == right) {
            result.error = "left and right wrist serials must differ";
            result.httpStatus = 400;
            return result;
        }
        const UdevMapping mapping = readUdevMappings();
        if (mapping.found && (mapping.left != left || mapping.right != right)) {
            if (!swapUdevMappings(left, right, result.error)) {
                result.httpStatus = 500;
                return result;
            }
        }
        // Keep fixed udev node names even when disconnected; capture retries automatically.
        next.wristLeftSerial = left;
        next.wristRightSerial = right;
        next.wristLeftDevice = "/dev/cam_wrist_left";
        next.wristRightDevice = "/dev/cam_wrist_right";
    }

    CameraStateStore store(statePath_);
    if (!store.save(next, result.error)) {
        result.httpStatus = 500;
        return result;
    }
    // Mirror legacy combined mode field for older tools.
    if (headType == "none" && wristType == "none") next.mode = "none";
    else if (headType == "stereo" && wristType == "rgb") next.mode = "rgb";
    else if (wristType == "d405") next.mode = "d405";
    else next.mode = "custom";
    stateExists_ = true;
    state_ = std::move(next);
    result.ok = true;
    result.kind = ConfigChangeKind::Cameras;
    // Rewrite udev rules for USB RGB wrists; log errors without failing config update.
    if (wristType == "rgb") {
        std::string udevErr;
        if (!persistUdevRules(base_.udevRulesPath, udevErr)) {
            NXIS_LOGW("persist udev rules failed: %s", udevErr.c_str());
        }
    }
    result.detection = detect(headType + "+" + wristType);
    return result;
}

CameraConfigResult CameraControl::configure(const std::string& mode, const std::optional<std::string>& wristLeft,
                                            const std::optional<std::string>& wristRight,
                                            const std::optional<std::vector<std::string>>& d405Serials) {
    // Legacy overload: mode = none/rgb/d405/custom.
    if (mode == "none") return configure("none", "none", std::nullopt, std::nullopt, std::nullopt, std::nullopt);
    if (mode == "rgb") return configure("stereo", "rgb", std::nullopt, wristLeft, wristRight, d405Serials);
    if (mode == "d405") {
        return configure(base_.head.type == "realsense" ? "d435i" : "stereo", "d405", std::nullopt, std::nullopt,
                         std::nullopt, d405Serials);
    }
    if (mode == "custom") return configure(base_.headMode, base_.wristMode, std::nullopt, wristLeft, wristRight, d405Serials);
    CameraConfigResult result;
    result.error = "unknown camera mode: " + mode;
    result.httpStatus = 400;
    return result;
}

CameraConfigResult CameraControl::swapWrists() {
    CameraConfigResult result;
    std::lock_guard<std::mutex> lock(mutex_);
    const Resolved current = resolve();
    CameraState next = state_;
    if (current.wristType == "d405") {
        if (current.d405Serials.size() != 2) {
            result.error = "d405 mode requires exactly two serials before swapping";
            result.httpStatus = 409;
            return result;
        }
        std::vector<std::string> swapped = {current.d405Serials[1], current.d405Serials[0]};
        if (!writeRealsenseSerials(swapped, result.error)) {
            result.httpStatus = 500;
            return result;
        }
        next.d405Serials = swapped;
        next.wristLeftSerial = swapped[0];
        next.wristRightSerial = swapped[1];
    } else if (current.wristType == "none") {
        result.error = "wrist_type=none has no wrist cameras to swap";
        result.httpStatus = 409;
        return result;
    } else {
        const std::string left = current.wristRightSerial;
        const std::string right = current.wristLeftSerial;
        const UdevMapping mapping = readUdevMappings();
        if (mapping.found && !swapUdevMappings(left, right, result.error)) {
            result.httpStatus = 500;
            return result;
        }
        // Swap serial mappings; device nodes remain fixed and follow serials via udev.
        next.wristLeftSerial = left;
        next.wristRightSerial = right;
    }
    // Swapping updates source mapping only; keep rotations unchanged.
    next.rotation = state_.hasRotation ? state_.rotation : base_.rotation;
    next.hasRotation = state_.hasRotation || base_.rotationKeysPresent;
    CameraStateStore store(statePath_);
    if (!store.save(next, result.error)) {
        result.httpStatus = 500;
        return result;
    }
    stateExists_ = true;
    state_ = std::move(next);
    result.ok = true;
    result.kind = ConfigChangeKind::Cameras;
    // Rewrite udev rules after swapping wrist mappings.
    if (state_.wristType == "rgb") {
        std::string udevErr;
        if (!persistUdevRules(base_.udevRulesPath, udevErr)) {
            NXIS_LOGW("persist udev rules after swap failed: %s", udevErr.c_str());
        }
    }
    return result;
}

CameraConfigResult CameraControl::setRotations(const std::vector<std::pair<std::string, int>>& angles) {
    CameraConfigResult result;
    std::lock_guard<std::mutex> lock(mutex_);
    CameraState next = state_;
    if (!next.hasRotation) next.rotation = state_.rotation;
    for (const auto& [channel, angle] : angles) {
        if (angle != 0 && angle != 90 && angle != 180 && angle != 270) {
            result.error = "rotation must be 0, 90, 180 or 270: " + channel;
            result.httpStatus = 400;
            return result;
        }
        if (channel == "head_left") next.rotation.headLeft = angle;
        else if (channel == "head_right") next.rotation.headRight = angle;
        else if (channel == "wrist_left") next.rotation.wristLeft = angle;
        else if (channel == "wrist_right") next.rotation.wristRight = angle;
        else {
            result.error = "unknown camera channel: " + channel;
            result.httpStatus = 400;
            return result;
        }
    }
    const bool changed = !state_.hasRotation ||
                         next.rotation.headLeft != state_.rotation.headLeft ||
                         next.rotation.headRight != state_.rotation.headRight ||
                         next.rotation.wristLeft != state_.rotation.wristLeft ||
                         next.rotation.wristRight != state_.rotation.wristRight;
    if (!changed) {
        result.ok = true;
        result.kind = ConfigChangeKind::None;
        return result;
    }
    next.hasRotation = true;
    CameraStateStore store(statePath_);
    if (!store.save(next, result.error)) {
        result.httpStatus = 500;
        return result;
    }
    stateExists_ = true;
    state_ = std::move(next);
    result.ok = true;
    result.kind = ConfigChangeKind::Rotations;
    return result;
}

CameraState CameraControl::stateSnapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return state_;
}

bool CameraControl::restoreState(const CameraState& state, std::string& err) {
    std::lock_guard<std::mutex> lock(mutex_);
    CameraStateStore store(statePath_);
    if (!store.save(state, err)) return false;
    state_ = state;
    stateExists_ = !state.headType.empty() || !state.wristType.empty() || !state.mode.empty() || state.hasRotation;
    if (state.wristType == "d405" && state.d405Serials.size() == 2) {
        std::string ignore;
        writeRealsenseSerials(state.d405Serials, ignore);
    }
    return true;
}

bool CameraControl::saveState(std::string& err) const {
    std::lock_guard<std::mutex> lock(mutex_);
    CameraStateStore store(statePath_);
    return store.save(state_, err);
}

}  // namespace nxis
