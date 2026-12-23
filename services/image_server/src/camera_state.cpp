#include "camera_state.h"

#include <fcntl.h>
#include <pwd.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <ctime>
#include <fstream>
#include <nlohmann/json.hpp>
#include <sstream>

#include "common.h"

namespace nxis {
namespace {

using json = nlohmann::json;

bool validAngle(int value) { return value == 0 || value == 90 || value == 180 || value == 270; }

bool readAngle(const json& object, const char* key, int& out) {
    const auto it = object.find(key);
    if (it == object.end()) return true;
    if (!it->is_number_integer()) return false;
    const int value = it->get<int>();
    if (!validAngle(value)) return false;
    out = value;
    return true;
}

}  // namespace

std::string defaultCameraStatePath() {
    const char* env = std::getenv("WBC_CAMERA_STATE");
    if (env && *env) return env;
    // When run via sudo, prefer SUDO_USER's home directory so root and the user share the same state file.
    if (::geteuid() == 0) {
        const char* sudo_user = std::getenv("SUDO_USER");
        if (sudo_user && *sudo_user && std::string(sudo_user) != "root") {
            if (const passwd* pw = ::getpwnam(sudo_user)) {
                if (pw->pw_dir && *pw->pw_dir) {
                    return std::string(pw->pw_dir) + "/.wbc_toolbox/camera_server.json";
                }
            }
        }
    }
    const char* home = std::getenv("HOME");
    std::string base = (home && *home) ? home : ".";
    return base + "/.wbc_toolbox/camera_server.json";
}

bool CameraStateStore::load(CameraState& state, bool& exists, std::string& err) const {
    exists = false;
    std::ifstream in(path_, std::ios::binary);
    if (!in) {
        if (errno == ENOENT) return true;
        err = "cannot open " + path_ + ": " + errnoString(errno);
        return false;
    }
    exists = true;
    std::ostringstream ss;
    ss << in.rdbuf();
    json root;
    try {
        root = json::parse(ss.str());
    } catch (const std::exception& e) {
        err = path_ + ": invalid JSON (" + e.what() + ")";
        return false;
    }
    if (!root.is_object()) {
        err = path_ + ": root must be a JSON object";
        return false;
    }
    CameraState result;
    try {
        if (root.contains("camera_mode")) {
            if (!root["camera_mode"].is_string()) {
                err = path_ + ": camera_mode must be a string";
                return false;
            }
            result.mode = root["camera_mode"].get<std::string>();
            if (result.mode != "none" && result.mode != "rgb" && result.mode != "d405" &&
                result.mode != "custom") {
                err = path_ + ": unsupported camera_mode \"" + result.mode + "\"";
                return false;
            }
        }
        if (root.contains("head_type")) {
            if (!root["head_type"].is_string()) {
                err = path_ + ": head_type must be a string";
                return false;
            }
            result.headType = root["head_type"].get<std::string>();
            if (result.headType != "stereo" && result.headType != "d435i" && result.headType != "none") {
                err = path_ + ": unsupported head_type \"" + result.headType + "\"";
                return false;
            }
        }
        if (root.contains("head_serial")) result.headSerial = root["head_serial"].get<std::string>();
        if (root.contains("wrist_type")) {
            if (!root["wrist_type"].is_string()) {
                err = path_ + ": wrist_type must be a string";
                return false;
            }
            result.wristType = root["wrist_type"].get<std::string>();
            if (result.wristType != "rgb" && result.wristType != "d405" && result.wristType != "none") {
                err = path_ + ": unsupported wrist_type \"" + result.wristType + "\"";
                return false;
            }
        }
        if (root.contains("wrist_left_serial")) result.wristLeftSerial = root["wrist_left_serial"].get<std::string>();
        if (root.contains("wrist_right_serial")) result.wristRightSerial = root["wrist_right_serial"].get<std::string>();
        if (root.contains("wrist_left_device")) result.wristLeftDevice = root["wrist_left_device"].get<std::string>();
        if (root.contains("wrist_right_device")) result.wristRightDevice = root["wrist_right_device"].get<std::string>();
        if (root.contains("d405_serials")) {
            if (!root["d405_serials"].is_array()) {
                err = path_ + ": d405_serials must be an array";
                return false;
            }
            for (const auto& item : root["d405_serials"]) {
                if (!item.is_string()) {
                    err = path_ + ": d405_serials must contain strings";
                    return false;
                }
                result.d405Serials.push_back(item.get<std::string>());
            }
        }
        const auto rotationIt = root.find("camera_rotation");
        if (rotationIt != root.end()) {
            if (!rotationIt->is_object()) {
                err = path_ + ": camera_rotation must be an object";
                return false;
            }
            const json& rotation = *rotationIt;
            if (!readAngle(rotation, "head_left", result.rotation.headLeft) ||
                !readAngle(rotation, "head_right", result.rotation.headRight) ||
                !readAngle(rotation, "wrist_left", result.rotation.wristLeft) ||
                !readAngle(rotation, "wrist_right", result.rotation.wristRight)) {
                err = path_ + ": camera_rotation values must be integers 0/90/180/270";
                return false;
            }
            result.hasRotation = true;
        }
        if (root.contains("rotation_mode")) {
            if (!root["rotation_mode"].is_string()) {
                err = path_ + ": rotation_mode must be a string";
                return false;
            }
            const std::string rm = root["rotation_mode"].get<std::string>();
            if (rm != "preview" && rm != "service") {
                err = path_ + ": rotation_mode must be \"preview\" or \"service\"";
                return false;
            }
            result.hasRotationMode = true;
            result.rotationMode = rm;
        }
    } catch (const std::exception& e) {
        err = path_ + ": invalid field type (" + e.what() + ")";
        return false;
    }
    state = std::move(result);
    return true;
}

bool CameraStateStore::save(const CameraState& state, std::string& err) const {
    const std::filesystem::path target(path_);
    const std::filesystem::path parent = target.parent_path();
    std::error_code ec;
    if (!parent.empty()) std::filesystem::create_directories(parent, ec);

    json root = json::object();
    if (!state.mode.empty()) root["camera_mode"] = state.mode;
    if (!state.headType.empty()) root["head_type"] = state.headType;
    if (!state.headSerial.empty()) root["head_serial"] = state.headSerial;
    if (!state.wristType.empty()) root["wrist_type"] = state.wristType;
    root["wrist_left_serial"] = state.wristLeftSerial;
    root["wrist_right_serial"] = state.wristRightSerial;
    root["wrist_left_device"] = state.wristLeftDevice;
    root["wrist_right_device"] = state.wristRightDevice;
    root["d405_serials"] = state.d405Serials;
    if (state.hasRotation || !state.mode.empty()) {
        root["camera_rotation"] = {
            {"head_left", state.rotation.headLeft},
            {"head_right", state.rotation.headRight},
            {"wrist_left", state.rotation.wristLeft},
            {"wrist_right", state.rotation.wristRight},
        };
    }
    if (state.hasRotationMode && (state.rotationMode == "preview" || state.rotationMode == "service")) {
        root["rotation_mode"] = state.rotationMode;
    }

    const std::string tmp = path_ + ".tmp." + std::to_string(static_cast<long long>(::getpid()));
    {
        std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
        if (!out) {
            err = "cannot write " + tmp + ": " + errnoString(errno);
            return false;
        }
        out << root.dump(2) << '\n';
        out.flush();
        if (!out) {
            err = "failed writing " + tmp;
            std::remove(tmp.c_str());
            return false;
        }
    }
    if (::rename(tmp.c_str(), path_.c_str()) != 0) {
        err = "cannot replace " + path_ + ": " + errnoString(errno);
        std::remove(tmp.c_str());
        return false;
    }
    return true;
}

bool quarantineCorruptState(const std::string& path, std::string& err) {
    // Timestamp suffix prevents overwriting previous corrupt backups.
    const std::string suffix = ".corrupt." + std::to_string(static_cast<long long>(std::time(nullptr)));
    const std::string target = path + suffix;
    if (::rename(path.c_str(), target.c_str()) != 0) {
        err = "cannot move " + path + " to " + target + ": " + errnoString(errno);
        return false;
    }
    err = target;
    return true;
}

}  // namespace nxis
