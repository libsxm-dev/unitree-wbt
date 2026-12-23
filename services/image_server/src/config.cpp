// Minimal parser for JSON-like config files with # and // line comments.
#include "config.h"

#include <unistd.h>

#include <cerrno>
#include <climits>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>

#include "common.h"

namespace nxis {

namespace {

struct Value {
    enum class Type { String, Number, Array };
    Type type = Type::String;
    std::string text;
    long long number = 0;
    std::vector<std::string> items;
    int line = 0;                    // For error reporting
};

bool isSpace(char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n'; }

class Parser {
public:
    explicit Parser(std::string text) : text_(std::move(text)) {
        // Skip UTF-8 BOM.
        if (text_.compare(0, 3, "\xEF\xBB\xBF") == 0) pos_ = 3;
    }

    bool parse(std::map<std::string, Value>& out, std::string& err) {
        skipSpaceAndComments();
        if (peek() == '{') get();
        for (;;) {
            skipSpaceAndComments();
            if (eof()) {
                // Allow missing closing brace.
                break;
            }
            if (peek() == '}') {
                get();
                break;
            }
            if (peek() != '"') return fail("expected a \"key\"", err);

            const int keyLine = line_;
            std::string key;
            if (!parseString(key, err)) return false;
            if (out.count(key)) {
                errorLine_ = keyLine;
                return fail("duplicate key '" + key + "'", err);
            }

            skipSpaceAndComments();
            if (peek() != ':') return fail("expected ':' after key '" + key + "'", err);
            get();
            skipSpaceAndComments();
            if (eof()) return fail("missing value for key '" + key + "'", err);

            Value v;
            v.line = line_;
            switch (peek()) {
                case '"':
                    v.type = Value::Type::String;
                    if (!parseString(v.text, err)) return false;
                    break;
                case '[':
                    v.type = Value::Type::Array;
                    if (!parseArray(v.items, err)) return false;
                    break;
                default:
                    if (!parseBare(v, err)) return false;
                    break;
            }
            out[key] = v;

            skipSpaceAndComments();
            if (peek() == ',') get();  // Comma optional
        }

        skipSpaceAndComments();
        if (!eof()) return fail("unexpected text after the end of the configuration", err);
        return true;
    }

private:
    bool eof() const { return pos_ >= text_.size(); }
    char peek() const { return pos_ < text_.size() ? text_[pos_] : '\0'; }
    char get() {
        if (pos_ >= text_.size()) return '\0';
        const char c = text_[pos_++];
        if (c == '\n') ++line_;
        return c;
    }

    void skipSpaceAndComments() {
        for (;;) {
            while (!eof() && isSpace(peek())) get();
            if (peek() == '#' || (peek() == '/' && pos_ + 1 < text_.size() && text_[pos_ + 1] == '/')) {
                while (!eof() && peek() != '\n') get();
                continue;
            }
            return;
        }
    }

    bool fail(const std::string& what, std::string& err) {
        if (err.empty()) err = std::to_string(errorLine_ ? errorLine_ : line_) + ": " + what;
        return false;
    }

    bool parseString(std::string& out, std::string& err) {
        get();  // Opening quote
        out.clear();
        for (;;) {
            if (eof()) return fail("unterminated string", err);
            const char c = get();
            if (c == '"') return true;
            if (c == '\n') return fail("unterminated string", err);
            if (c != '\\') {
                out += c;
                continue;
            }
            if (eof()) return fail("unterminated string", err);
            switch (get()) {
                case '"': out += '"'; break;
                case '\\': out += '\\'; break;
                case 'n': out += '\n'; break;
                case 't': out += '\t'; break;
                case 'r': out += '\r'; break;
                default: return fail("unsupported escape sequence in string", err);
            }
        }
    }

    bool parseBare(Value& v, std::string& err) {
        // Unquoted token: integer or bare string (e.g. auto).
        const size_t start = pos_;
        while (!eof()) {
            const char c = peek();
            if (isSpace(c) || c == ',' || c == '}' || c == ']' || c == '#' || c == '"') break;
            if (c == '/' && pos_ + 1 < text_.size() && text_[pos_ + 1] == '/') break;
            get();
        }
        const std::string token = text_.substr(start, pos_ - start);
        if (token.empty()) return fail("missing value", err);

        const char* first = token.c_str();
        char* end = nullptr;
        errno = 0;
        const long long n = std::strtoll(first, &end, 10);
        const bool numeric = end != first && *end == '\0';
        if (numeric && errno == ERANGE) return fail("number out of range: " + token, err);
        if (numeric) {
            v.type = Value::Type::Number;
            v.number = n;
        } else {
            v.type = Value::Type::String;
            v.text = token;
        }
        return true;
    }

    bool parseArray(std::vector<std::string>& out, std::string& err) {
        get();  // '['
        for (;;) {
            skipSpaceAndComments();
            if (eof()) return fail("unterminated array", err);
            if (peek() == ']') {
                get();
                return true;
            }
            if (peek() != '"') return fail("arrays may only contain strings", err);
            std::string item;
            if (!parseString(item, err)) return false;
            out.push_back(item);
            skipSpaceAndComments();
            if (peek() == ',') get();
        }
    }

    std::string text_;
    size_t pos_ = 0;
    int line_ = 1;
    int errorLine_ = 0;  // Overrides line_ when reporting errors on earlier tokens (e.g. duplicate keys)
};

std::string at(const std::string& path, const Value& v) { return path + ":" + std::to_string(v.line) + ": "; }
std::string at(const std::string& path, const std::string& key) { return path + ": " + key + ": "; }

// Read a string key; leaves out unchanged if absent.
bool readString(const std::string& path, const std::map<std::string, Value>& kv, const std::string& key,
                std::string& out, std::string& err) {
    const auto it = kv.find(key);
    if (it == kv.end()) return true;
    if (it->second.type != Value::Type::String) {
        err = at(path, it->second) + "expected a string";
        return false;
    }
    out = it->second.text;
    return true;
}

// Read and range-check an integer key; leaves out unchanged if absent.
bool readInt(const std::string& path, const std::map<std::string, Value>& kv, const std::string& key, long long minV,
             long long maxV, int& out, std::string& err) {
    const auto it = kv.find(key);
    if (it == kv.end()) return true;
    if (it->second.type != Value::Type::Number) {
        err = at(path, it->second) + "expected an integer";
        return false;
    }
    if (it->second.number < minV || it->second.number > maxV) {
        err = at(path, it->second) + "must be within " + std::to_string(minV) + ".." + std::to_string(maxV);
        return false;
    }
    out = static_cast<int>(it->second.number);
    return true;
}

// Width/height: even integer in 2..8192 (required for 4:2:0 JPEG chroma).
bool readSize(const std::string& path, const std::map<std::string, Value>& kv, const std::string& key, int& out,
              std::string& err) {
    const int before = out;
    if (!readInt(path, kv, key, 2, 8192, out, err)) return false;
    if (out != before && (out & 1)) {
        err = at(path, kv.at(key)) + "must be an even number";
        return false;
    }
    return true;
}

bool readCamera(const std::string& path, const std::map<std::string, Value>& kv, const std::string& prefix,
                CameraSettings& cam, std::string& err) {
    if (!readString(path, kv, prefix + "_camera_type", cam.type, err)) return false;
    if (!readString(path, kv, prefix + "_camera", cam.device, err)) return false;
    if (!readSize(path, kv, prefix + "_camera_width", cam.width, err)) return false;
    if (!readSize(path, kv, prefix + "_camera_height", cam.height, err)) return false;
    if (!readInt(path, kv, prefix + "_camera_fps", 1, 1000, cam.fps, err)) return false;
    if (!readSize(path, kv, prefix + "_camera_depth_width", cam.depthWidth, err)) return false;
    if (!readSize(path, kv, prefix + "_camera_depth_height", cam.depthHeight, err)) return false;
    if (!readInt(path, kv, prefix + "_camera_depth_fps", 1, 1000, cam.depthFps, err)) return false;

    if (cam.type != "usb" && cam.type != "realsense" && cam.type != "none") {
        err = at(path, prefix + "_camera_type") + "must be \"usb\", \"realsense\" or \"none\", got \"" +
              cam.type + "\"";
        return false;
    }
    // device is optional when type is "none".
    if (cam.type != "none" && cam.device.empty()) {
        err = at(path, prefix + "_camera") +
              (cam.type == "realsense" ? "must be the serial number of the RealSense camera" : "must be a device node");
        return false;
    }
    return true;
}

bool readRotation(const std::string& path, const std::map<std::string, Value>& kv, const std::string& key,
                  int& out, bool& present, std::string& err) {
    const auto it = kv.find(key);
    if (it == kv.end()) return true;
    present = true;
    int value = out;
    if (!readInt(path, kv, key, 0, 270, value, err)) return false;
    if (value != 0 && value != 90 && value != 180 && value != 270) {
        err = at(path, it->second) + "rotation must be 0, 90, 180 or 270";
        return false;
    }
    out = value;
    return true;
}

bool isKnownKey(const std::string& k) {
    static const char* const kCameraPrefixes[] = {"head_camera", "left_camera", "right_camera"};
    static const char* const kCameraSuffixes[] = {"",        "_type",         "_width",         "_height",
                                                  "_fps",     "_depth_width", "_depth_height", "_depth_fps"};
    for (const char* prefix : kCameraPrefixes) {
        for (const char* suffix : kCameraSuffixes) {
            if (k == std::string(prefix) + suffix) return true;
        }
    }
    return k == "target" || k == "port" || k == "fps" || k == "depth_output_fps" ||
           k == "jpeg_quality" || k == "depth_zstd_level" || k == "stale_ms" || k == "stats_interval" ||
           k == "head_left_rotation" || k == "head_right_rotation" ||
           k == "wrist_left_rotation" || k == "wrist_right_rotation" ||
           k == "preview_host" || k == "preview_fps" || k == "preview_jpeg_quality" ||
           k == "preview_combined_port" || k == "preview_head_port" ||
           k == "preview_head_single_port" || k == "preview_left_port" ||
           k == "preview_right_port" ||
           k == "depth_preview" || k == "preview_head_depth_port" ||
           k == "preview_left_depth_port" || k == "preview_right_depth_port" ||
           k == "pico_enabled" || k == "pico_host" || k == "pico_port" || k == "pico_camera_name" ||
           k == "api_host" || k == "api_port" || k == "rotation_mode" ||
           k == "preview_combined" || k == "preview_individual" ||
           k == "head_mode" || k == "wrist_mode" || k == "api_enabled" ||
           k == "health_window_ms" || k == "health_min_fps" || k == "freeze_timeout_ms" || k == "udev_rules_path" ||
           k == "video_hub_control" || k == "video_hub_service" || k == "network_interface" ||
           k == "video_hub_rpc_timeout_ms" || k == "video_hub_release_timeout_ms" ||
           k == "video_hub_restore_retries";
}

// Strip optional trailing ":port" from target.
std::string targetHost(const std::string& spec) {
    const size_t colon = spec.rfind(':');
    return colon == std::string::npos ? spec : spec.substr(0, colon);
}

}  // namespace

bool loadConfig(const std::string& path, AppConfig& cfg, std::string& err) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        err = path + ": cannot open (" + errnoString(errno) + ")";
        return false;
    }
    std::ostringstream ss;
    ss << in.rdbuf();

    std::map<std::string, Value> kv;
    {
        std::string parseErr;
        Parser parser(ss.str());
        if (!parser.parse(kv, parseErr)) {
            err = path + ":" + parseErr;
            return false;
        }
    }

    // Warn on unknown keys instead of failing (they may belong to other tools).
    for (const auto& e : kv) {
        if (!isKnownKey(e.first)) {
            NXIS_LOGW("%s:%d: unknown key \"%s\" ignored", path.c_str(), e.second.line, e.first.c_str());
        }
    }

    // ---- Network ----
    {
        const auto it = kv.find("target");
        if (it != kv.end()) {
            std::vector<std::string> targets;
            if (it->second.type == Value::Type::Array) {
                targets = it->second.items;
            } else if (it->second.type == Value::Type::String) {
                targets.push_back(it->second.text);
            } else {
                err = at(path, it->second) + "expected a string or an array of strings";
                return false;
            }
            for (const std::string& t : targets) {
                if (t.empty()) {
                    err = at(path, it->second) + "target must not be empty";
                    return false;
                }
            }
            if (targets.empty()) {
                err = at(path, it->second) + "target must not be an empty array";
                return false;
            }
            cfg.targets = targets;
        }
        // Restrict the default link-local broadcast target from routing; other targets may be routable.
        cfg.targetsOnLinkOnly = true;
        for (const std::string& t : cfg.targets) {
            if (targetHost(t) != "192.168.123.255") cfg.targetsOnLinkOnly = false;
        }

        int port = cfg.port;
        if (!readInt(path, kv, "port", 1, 65535, port, err)) return false;
        cfg.port = static_cast<uint16_t>(port);
    }

    // ---- Output ----
    if (!readInt(path, kv, "fps", 0, 1000, cfg.fps, err)) return false;
    if (!readInt(path, kv, "depth_output_fps", 0, 1000, cfg.depthOutputFps, err)) return false;
    if (!readInt(path, kv, "jpeg_quality", 1, 100, cfg.jpegQuality, err)) return false;
    if (!readInt(path, kv, "depth_zstd_level", 0, 5, cfg.depthZstdLevel, err)) return false;
    if (!readInt(path, kv, "stale_ms", 1, 60000, cfg.staleMs, err)) return false;
    if (!readInt(path, kv, "stats_interval", 0, 86400, cfg.statsIntervalSec, err)) return false;
    if (!readInt(path, kv, "health_window_ms", 500, 600000, cfg.healthWindowMs, err)) return false;
    if (!readInt(path, kv, "health_min_fps", 1, 240, cfg.healthMinFps, err)) return false;
    if (!readInt(path, kv, "freeze_timeout_ms", 0, 600000, cfg.freezeTimeoutMs, err)) return false;

    // ---- Cameras ----
    if (!readCamera(path, kv, "head", cfg.head, err)) return false;
    if (!readCamera(path, kv, "left", cfg.left, err)) return false;
    if (!readCamera(path, kv, "right", cfg.right, err)) return false;

    // Explicit head_mode/wrist_mode take precedence; otherwise infer from camera types.
    // Overridden by camera_state.json.
    if (!readString(path, kv, "head_mode", cfg.headMode, err)) return false;
    if (!readString(path, kv, "wrist_mode", cfg.wristMode, err)) return false;
    if (kv.count("head_mode")) {
        if (cfg.headMode != "stereo" && cfg.headMode != "d435i" && cfg.headMode != "none") {
            err = at(path, "head_mode") + "must be \"stereo\", \"d435i\" or \"none\"";
            return false;
        }
    } else if (cfg.head.type == "none") {
        cfg.headMode = "none";
    } else if (cfg.head.type == "realsense") {
        cfg.headMode = "d435i";
    } else {
        cfg.headMode = "stereo";
    }
    if (kv.count("wrist_mode")) {
        if (cfg.wristMode != "d405" && cfg.wristMode != "rgb" && cfg.wristMode != "none") {
            err = at(path, "wrist_mode") + "must be \"d405\", \"rgb\" or \"none\"";
            return false;
        }
    } else if (cfg.left.type == "none" && cfg.right.type == "none") {
        cfg.wristMode = "none";
    } else if (cfg.left.type == "realsense" && cfg.right.type == "realsense") {
        cfg.wristMode = "d405";
    } else if (cfg.left.type == "usb" && cfg.right.type == "usb") {
        cfg.wristMode = "rgb";
    } else {
        cfg.wristMode = "rgb";
    }

    cfg.headEnabled = cfg.headMode != "none";
    cfg.leftEnabled = cfg.wristMode != "none";
    cfg.rightEnabled = cfg.wristMode != "none";

    // Legacy combined mode string kept for older tools.
    if (cfg.headMode == "none" && cfg.wristMode == "none") {
        cfg.cameraMode = "none";
    } else if (cfg.headMode == "stereo" && cfg.wristMode == "rgb") {
        cfg.cameraMode = "rgb";
    } else if (cfg.wristMode == "d405") {
        cfg.cameraMode = "d405";
    } else {
        cfg.cameraMode = "custom";
    }

    // ---- Preview rotation / ports / management API ----
    bool present = false;
    if (!readRotation(path, kv, "head_left_rotation", cfg.rotation.headLeft, present, err)) return false;
    if (!readRotation(path, kv, "head_right_rotation", cfg.rotation.headRight, present, err)) return false;
    if (!readRotation(path, kv, "wrist_left_rotation", cfg.rotation.wristLeft, present, err)) return false;
    if (!readRotation(path, kv, "wrist_right_rotation", cfg.rotation.wristRight, present, err)) return false;
    cfg.rotationKeysPresent = present;

    if (!readString(path, kv, "rotation_mode", cfg.rotationMode, err)) return false;
    if (cfg.rotationMode != "preview" && cfg.rotationMode != "service") {
        err = at(path, "rotation_mode") + "must be \"preview\" or \"service\"";
        return false;
    }

    for (const auto& [key, target] : {std::pair<const char*, bool*>{"preview_combined", &cfg.previewCombined},
                                      {"preview_individual", &cfg.previewIndividual}}) {
        const auto it = kv.find(key);
        if (it == kv.end()) continue;
        if (it->second.type != Value::Type::Number || (it->second.number != 0 && it->second.number != 1)) {
            err = at(path, it->second) + "must be 0 or 1";
            return false;
        }
        *target = it->second.number != 0;
    }
    if (!readString(path, kv, "preview_host", cfg.previewHost, err)) return false;
    if (cfg.previewHost.empty()) {
        err = at(path, "preview_host") + "must not be empty";
        return false;
    }
    if (!readInt(path, kv, "preview_fps", 1, 120, cfg.previewFps, err)) return false;
    if (!readInt(path, kv, "preview_jpeg_quality", 1, 100, cfg.previewJpegQuality, err)) return false;
    if (!readInt(path, kv, "preview_combined_port", 1, 65535, cfg.previewCombinedPort, err)) return false;
    if (!readInt(path, kv, "preview_head_port", 1, 65535, cfg.previewHeadPort, err)) return false;
    if (!readInt(path, kv, "preview_head_single_port", 1, 65535, cfg.previewHeadSinglePort, err)) return false;
    if (!readInt(path, kv, "preview_left_port", 1, 65535, cfg.previewLeftPort, err)) return false;
    if (!readInt(path, kv, "preview_right_port", 1, 65535, cfg.previewRightPort, err)) return false;
    if (!readInt(path, kv, "preview_head_depth_port", 1, 65535, cfg.previewHeadDepthPort, err)) return false;
    if (!readInt(path, kv, "preview_left_depth_port", 1, 65535, cfg.previewLeftDepthPort, err)) return false;
    if (!readInt(path, kv, "preview_right_depth_port", 1, 65535, cfg.previewRightDepthPort, err)) return false;
    {
        const auto it = kv.find("depth_preview");
        if (it != kv.end()) {
            if (it->second.type != Value::Type::Number || (it->second.number != 0 && it->second.number != 1)) {
                err = at(path, it->second) + "must be 0 or 1";
                return false;
            }
            cfg.depthPreview = it->second.number != 0;
        }
    }
    if (!readString(path, kv, "api_host", cfg.apiHost, err)) return false;
    if (cfg.apiHost.empty()) {
        err = at(path, "api_host") + "must not be empty";
        return false;
    }
    if (!readInt(path, kv, "api_port", 1, 65535, cfg.apiPort, err)) return false;

    // PICO XRobotoolkit streaming service (enabled by default).
    {
        const auto it = kv.find("pico_enabled");
        if (it != kv.end()) {
            if (it->second.type != Value::Type::Number || (it->second.number != 0 && it->second.number != 1)) {
                err = at(path, it->second) + "must be 0 or 1";
                return false;
            }
            cfg.picoEnabled = it->second.number != 0;
        }
    }
    if (!readString(path, kv, "pico_host", cfg.picoHost, err)) return false;
    if (cfg.picoHost.empty()) cfg.picoHost = "0.0.0.0";
    if (!readInt(path, kv, "pico_port", 1, 65535, cfg.picoPort, err)) return false;
    if (!readString(path, kv, "pico_camera_name", cfg.picoCameraName, err)) return false;
    if (cfg.picoCameraName.empty()) cfg.picoCameraName = "VR";


    // Stock video_hub_pc4 control.
    {
        const auto it = kv.find("video_hub_control");
        if (it != kv.end()) {
            if (it->second.type != Value::Type::String) {
                err = at(path, it->second) + "must be a string";
                return false;
            }
            const std::string& mode = it->second.text;
            if (mode != "auto" && mode != "enabled" && mode != "disabled") {
                err = at(path, it->second) + "must be auto, enabled or disabled";
                return false;
            }
            cfg.videoHubControl = mode;
        }
    }
    {
        const auto it = kv.find("video_hub_service");
        if (it != kv.end()) {
            if (it->second.type != Value::Type::String || it->second.text.empty()) {
                err = at(path, it->second) + "must be a non-empty string";
                return false;
            }
            cfg.videoHubService = it->second.text;
        }
    }
    {
        const auto it = kv.find("network_interface");
        if (it != kv.end()) {
            if (it->second.type != Value::Type::String) {
                err = at(path, it->second) + "must be a string";
                return false;
            }
            cfg.networkInterface = it->second.text;
        }
    }
    if (!readInt(path, kv, "video_hub_rpc_timeout_ms", 100, 60000, cfg.videoHubRpcTimeoutMs, err)) return false;
    if (!readInt(path, kv, "video_hub_release_timeout_ms", 0, 60000, cfg.videoHubReleaseTimeoutMs, err)) return false;
    if (!readInt(path, kv, "video_hub_restore_retries", 0, 10, cfg.videoHubRestoreRetries, err)) return false;

    // Path to USB camera udev rules; set empty to disable writing.
    {
        const auto it = kv.find("udev_rules_path");
        if (it != kv.end()) {
            if (it->second.type != Value::Type::String) {
                err = at(path, it->second) + "must be a string";
                return false;
            }
            cfg.udevRulesPath = it->second.text;
        }
    }

    // Legacy D405 left/right serial file (default $HOME/realsense.config).
    {
        const char* home = std::getenv("HOME");
        cfg.realsenseConfigPath = (home && *home) ? std::string(home) + "/realsense.config" : "realsense.config";
        const auto it = kv.find("realsense_config_path");
        if (it != kv.end()) {
            if (it->second.type != Value::Type::String) {
                err = at(path, it->second) + "must be a string";
                return false;
            }
            cfg.realsenseConfigPath = it->second.text;
        }
    }

    // api_enabled: 0/1 (default true).
    {
        const auto it = kv.find("api_enabled");
        if (it != kv.end()) {
            if (it->second.type != Value::Type::Number || (it->second.number != 0 && it->second.number != 1)) {
                err = at(path, it->second) + "must be 0 or 1";
                return false;
            }
            cfg.apiEnabled = it->second.number != 0;
        }
    }

    cfg.configPath = path;
    return true;
}

namespace {

std::string executableDirPath() {
    char exe[PATH_MAX];
    const ssize_t n = readlink("/proc/self/exe", exe, sizeof(exe) - 1);
    if (n <= 0) return {};
    exe[n] = '\0';
    std::string dir(exe);
    const size_t slash = dir.find_last_of('/');
    if (slash == std::string::npos) return {};
    dir.resize(slash);
    return dir;
}

std::string installRootForImageServer() {
    namespace fs = std::filesystem;
    const std::string exe_dir = executableDirPath();
    if (exe_dir.empty()) return {};
    fs::path dir(exe_dir);
    std::error_code ec;
    if (dir.filename() == "release" && dir.parent_path().filename() == "image_server") {
        // WBC-Toolbox layout: <install>/image_server/release/image_server
        return dir.parent_path().parent_path().string();
    }
    if (dir.filename() == "image_server") {
        // Flat layout: <install>/image_server/image_server; only treat as install root when deployment markers exist.
        const fs::path root = dir.parent_path();
        if (fs::exists(root / "wbc_web" / "release", ec) ||
            fs::exists(root / "release" / "wbc_pico_teleop_cpp", ec)) {
            return root.string();
        }
    }
    return {};
}

}  // namespace

std::string persistentConfigPath() {
    const std::string root = installRootForImageServer();
    if (root.empty()) return {};
    return root + "/configs/camera.config";
}

std::string findConfigPath() {
    const char* const kDefault = "configs/camera.config";
    const char* env = std::getenv("WBC_CAMERA_CONFIG");
    if (env != nullptr && env[0] != '\0') return env;
    const std::string persistent = persistentConfigPath();
    if (!persistent.empty() && access(persistent.c_str(), F_OK) == 0) return persistent;
    if (access(kDefault, F_OK) == 0) return kDefault;

    // Parent of executable directory (e.g. running from build/).
    const std::string dir = executableDirPath();
    if (!dir.empty()) {
        const std::string candidate = dir + "/../configs/camera.config";
        if (access(candidate.c_str(), F_OK) == 0) return candidate;
        // Bundled layout with sibling configs/.
        const std::string sibling = dir + "/configs/camera.config";
        if (access(sibling.c_str(), F_OK) == 0) return sibling;
    }
    return kDefault;
}

bool seedPersistentConfig(const std::string& source, std::string& chosen, std::string& err) {
    namespace fs = std::filesystem;
    chosen = source;
    const std::string persistent = persistentConfigPath();
    if (persistent.empty()) return true;
    std::error_code ec;
    if (fs::exists(persistent, ec)) {
        chosen = persistent;
        return true;
    }
    if (source.empty() || fs::path(source) == fs::path(persistent)) return true;
    if (!fs::is_regular_file(source, ec)) {
        err = "default camera config not found: " + source;
        return false;
    }
    fs::create_directories(fs::path(persistent).parent_path(), ec);
    if (!ec) fs::copy_file(source, persistent, fs::copy_options::none, ec);
    if (ec) {
        err = "cannot seed " + persistent + " from " + source + ": " + ec.message();
        return false;
    }
    chosen = persistent;
    return true;
}


bool parseLegacyArgs(int argc, char** argv, LegacyArgs& args, std::string& err) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--head") {
            args.head = true;
            args.legacyLaunch = true;
        } else if (arg == "--realsense") {
            args.realsense = true;
            args.legacyLaunch = true;
        } else if (arg == "--realsense-config") {
            if (i + 1 >= argc) {
                err = "--realsense-config requires a path";
                return false;
            }
            args.realsenseConfigPath = argv[++i];
            args.legacyLaunch = true;
        } else if (arg == "--no-pico") {
            args.hasPicoEnabled = true;
            args.picoEnabled = false;
        } else if (arg == "--pico-host") {
            if (i + 1 >= argc) {
                err = "--pico-host requires a host address";
                return false;
            }
            args.hasPicoHost = true;
            args.picoHost = argv[++i];
        } else if (arg == "--pico-port") {
            if (i + 1 >= argc) {
                err = "--pico-port requires a port number";
                return false;
            }
            try {
                const int p = std::stoi(argv[++i]);
                if (p < 1 || p > 65535) {
                    err = "--pico-port must be within 1..65535";
                    return false;
                }
                args.hasPicoPort = true;
                args.picoPort = p;
            } catch (const std::exception&) {
                err = "--pico-port requires an integer";
                return false;
            }
        } else if (arg == "--pico-camera-name") {
            if (i + 1 >= argc) {
                err = "--pico-camera-name requires a name";
                return false;
            }
            args.hasPicoCameraName = true;
            args.picoCameraName = argv[++i];
        } else if (arg == "--help" || arg == "-h") {
            args.help = true;
            return true;
        } else {
            err = "unknown argument: " + arg;
            return false;
        }
    }
    return true;
}

}  // namespace nxis
