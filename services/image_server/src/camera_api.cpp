#include "camera_api.h"

#include <algorithm>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <httplib.h>
#include <nlohmann/json.hpp>

#include "common.h"
#include "mjpeg_codec.h"

namespace nxis {
namespace {

using json = nlohmann::json;

// Convert raw Z16 depth to 8-bit grayscale JPEG for preview (0 is invalid, rendered black).
bool encodeDepthJpeg(const std::vector<uint8_t>& z16, int width, int height, int quality,
                     std::vector<uint8_t>& jpeg) {
    const size_t pixels = static_cast<size_t>(width) * height;
    if (width <= 0 || height <= 0 || z16.size() != pixels * 2) return false;
    uint16_t lo = 0xffff, hi = 0;
    std::vector<uint16_t> values(pixels);
    for (size_t i = 0; i < pixels; ++i) {
        const uint16_t v = static_cast<uint16_t>(z16[2 * i] | (z16[2 * i + 1] << 8));
        values[i] = v;
        if (v != 0) {
            if (v < lo) lo = v;
            if (v > hi) hi = v;
        }
    }
    if (lo > hi) lo = 0, hi = 0;
    const double span = hi > lo ? static_cast<double>(hi - lo) : 1.0;
    std::vector<uint8_t> rgb(pixels * 3, 0);
    for (size_t i = 0; i < pixels; ++i) {
        uint8_t g = 0;
        if (values[i] != 0 && hi >= lo) {
            g = static_cast<uint8_t>(std::max(0.0, std::min(255.0, 255.0 * (values[i] - lo) / span)));
        }
        rgb[3 * i] = g;
        rgb[3 * i + 1] = g;
        rgb[3 * i + 2] = g;
    }
    JpegEncoder encoder;
    encoder.setQuality(quality);
    const uint8_t* data = nullptr;
    size_t size = 0;
    std::string err;
    if (!encoder.encodeRgb(rgb.data(), width, height, data, size, err)) return false;
    jpeg.assign(data, data + size);
    return true;
}

json parseJsonOrError(const httplib::Request& req, std::string& err) {
    try {
        json j = json::parse(req.body.empty() ? "{}" : req.body);
        if (!j.is_object()) {
            err = "request body must be a JSON object";
            return json();
        }
        return j;
    } catch (const std::exception& e) {
        err = std::string("invalid JSON: ") + e.what();
        return json();
    }
}

void sendJson(httplib::Response& res, int status, const json& body) {
    res.status = status;
    res.set_content(body.dump(), "application/json; charset=utf-8");
}

json toJson(const CameraDetection& d) {
    json j;
    j["devices"] = json::array();
    for (const auto& [node, serial] : d.devices) j["devices"].push_back({{"device", node}, {"serial", serial}});
    j["head_usb"] = d.head;
    j["head_realsense"] = d.headRealsense;
    j["has_wrist_pair"] = d.hasWristPair;
    j["wrist_pair"] = {d.wristPair.first, d.wristPair.second};
    j["d405_serials"] = d.d405Serials;
    j["d435_serials"] = d.d435Serials;
    j["mode"] = d.mode;
    j["error"] = d.error;
    return j;
}

json toJson(const CameraRotations& r) {
    return {{"head_left", r.headLeft}, {"head_right", r.headRight},
            {"wrist_left", r.wristLeft}, {"wrist_right", r.wristRight}};
}

}  // namespace

struct CameraApi::Impl {
    const AppConfig baseCfg;
    CameraControl& control;
    ServerGetter getServer;
    RebuildCallback rebuild;
    RotationCallback onRotation;
    httplib::Server http;
    json lastError = json::object();
};

CameraApi::CameraApi(const AppConfig& baseCfg, CameraControl& control,
                     ServerGetter getServer, RebuildCallback rebuild, RotationCallback onRotation)
    : impl_(new Impl{baseCfg, control, std::move(getServer), std::move(rebuild),
                     std::move(onRotation), {}}) {}

CameraApi::~CameraApi() { stop(); }

void CameraApi::registerRoutes() {
    // /api/camera/modes
    impl_->http.Get("/api/camera/modes", [](const httplib::Request&, httplib::Response& res) {
        sendJson(res, 200,
                 {{"head_types", {"stereo", "d435i", "none"}},
                  {"wrist_types", {"d405", "rgb", "none"}},
                  {"note", "head_type and wrist_type are independent of end-effector type"}});
    });

    // /api/camera/status
    impl_->http.Get("/api/camera/status", [this](const httplib::Request&, httplib::Response& res) {
        const AppConfig eff = impl_->control.effectiveConfig();
        json j;
        j["head_type"] = impl_->control.headType();
        j["wrist_type"] = impl_->control.wristType();
        j["mode"] = impl_->control.mode();
        j["head_serial"] = impl_->control.headSerial();
        j["wrist_left_serial"] = impl_->control.wristLeftSerial();
        j["wrist_right_serial"] = impl_->control.wristRightSerial();
        j["d405_serials"] = impl_->control.d405Serials();
        j["rotation"] = toJson(impl_->control.rotations());
        j["rotation_mode"] = impl_->control.rotationMode();
        j["preview_rotation_mode"] = impl_->control.previewRotationMode();
        j["detection"] = toJson(impl_->control.detect(impl_->control.headType() + "+" +
                                                      impl_->control.wristType()));

        json streams = json::array();
        const std::shared_ptr<StreamServer> server = impl_->getServer();
        if (!server) j["pipeline"] = nullptr;
        for (const auto& st : server ? server->streamStatus() : std::vector<StreamServer::StreamStatus>{}) {
            streams.push_back({{"image_id", static_cast<int>(st.imageId)},
                               {"name", st.name},
                               {"width", st.width},
                               {"height", st.height},
                               {"fps", st.fps},
                               {"live", st.live},
                               {"frames", st.frames},
                               {"valid_frames", st.validFrames},
                               {"last_valid_ns", st.lastValidNs},
                               {"valid_fps", st.validFps}});
        }
        j["streams"] = streams;

        json cameras = json::array();
        for (const auto& info : server ? server->realsenseInfos() : std::vector<RealsenseStreamInfo>{}) {
            json c;
            c["name"] = info.name;
            c["serial"] = info.serial;
            c["model"] = info.model;
            c["valid"] = info.valid;
            c["depth_scale"] = info.depthScale;
            c["color_intrinsics"] = {
                {"valid", info.color.valid},
                {"width", info.color.width},
                {"height", info.color.height},
                {"fx", info.color.fx},
                {"fy", info.color.fy},
                {"cx", info.color.cx},
                {"cy", info.color.cy},
                {"model", info.color.model},
                {"coeffs", info.color.coeffs}};
            c["depth_intrinsics"] = {
                {"valid", info.depth.valid},
                {"width", info.depth.width},
                {"height", info.depth.height},
                {"fx", info.depth.fx},
                {"fy", info.depth.fy},
                {"cx", info.depth.cx},
                {"cy", info.depth.cy},
                {"model", info.depth.model},
                {"coeffs", info.depth.coeffs}};
            c["last_color"] = {{"seq", info.lastColor.seq},
                               {"capture_ns", info.lastColor.captureNs},
                               {"device_timestamp_ms", info.lastColor.deviceTimestampMs},
                               {"frame_number", info.lastColor.frameNumber}};
            c["last_depth"] = {{"seq", info.lastDepth.seq},
                               {"capture_ns", info.lastDepth.captureNs},
                               {"device_timestamp_ms", info.lastDepth.deviceTimestampMs},
                               {"frame_number", info.lastDepth.frameNumber}};
            cameras.push_back(c);
        }
        j["realsense"] = cameras;
        j["config_head_type"] = eff.head.type;
        j["config_wrist_type"] = eff.left.type;
        // Frame-validity health: process liveness, listening ports, black frames, and NO SIGNAL do not count as healthy.
        json health = json::array();
        bool all_ok = true;
        for (const auto& h : server ? server->streamHealth(
                    static_cast<int64_t>(impl_->baseCfg.healthWindowMs) * 1000000LL, impl_->baseCfg.healthMinFps)
                : std::vector<StreamServer::StreamHealth>{}) {
            health.push_back({{"image_id", static_cast<int>(h.imageId)},
                              {"name", h.name},
                              {"open", h.open},
                              {"live", h.live},
                              {"ok", h.ok},
                              {"frames", h.frames},
                              {"valid_frames", h.validFrames},
                              {"frozen_frames", h.frozenFrames},
                              {"last_valid_ns", h.lastValidNs},
                              {"valid_fps", h.validFps},
                              {"content", h.content},
                              {"frozen", h.frozen},
                              {"reason", h.reason}});
            all_ok = all_ok && h.ok;
        }
        if (health.empty()) all_ok = false;  // No enabled streams is not healthy
        j["health"] = {{"ok", all_ok}, {"window_ms", impl_->baseCfg.healthWindowMs},
                       {"min_fps", impl_->baseCfg.healthMinFps}, {"streams", health}};
        sendJson(res, 200, j);
    });

    // GET /api/camera/health: healthy only when valid non-black frames are decoded.
    // Running process, listening ports, and NO SIGNAL placeholders do not count.
    impl_->http.Get("/api/camera/health", [this](const httplib::Request&, httplib::Response& res) {
        const std::shared_ptr<StreamServer> server = impl_->getServer();
        json streams = json::array();
        bool all_ok = true;
        for (const auto& h : server ? server->streamHealth(
                    static_cast<int64_t>(impl_->baseCfg.healthWindowMs) * 1000000LL, impl_->baseCfg.healthMinFps)
                : std::vector<StreamServer::StreamHealth>{}) {
            streams.push_back({{"image_id", static_cast<int>(h.imageId)},
                               {"name", h.name},
                               {"open", h.open},
                               {"live", h.live},
                               {"ok", h.ok},
                               {"frames", h.frames},
                               {"valid_frames", h.validFrames},
                               {"last_valid_ns", h.lastValidNs},
                               {"valid_fps", h.validFps},
                               {"reason", h.reason}});
            all_ok = all_ok && h.ok;
        }
        if (!server || streams.empty()) all_ok = false;  // No streams is not healthy
        sendJson(res, all_ok ? 200 : 503,
                 {{"ok", all_ok}, {"head_type", impl_->control.headType()},
                  {"wrist_type", impl_->control.wristType()},
                  {"window_ms", impl_->baseCfg.healthWindowMs},
                  {"min_fps", impl_->baseCfg.healthMinFps},
                  {"streams", streams}});
    });

    // POST /api/camera/mode
    impl_->http.Post("/api/camera/mode", [this](const httplib::Request& req, httplib::Response& res) {
        std::string err;
        json body = parseJsonOrError(req, err);
        if (body.is_null()) return sendJson(res, 400, {{"ok", false}, {"error", err}});

        std::string headType = impl_->control.headType();
        std::string wristType = impl_->control.wristType();
        bool hasHead = false, hasWrist = false;
        if (body.contains("head_type")) {
            if (!body["head_type"].is_string())
                return sendJson(res, 400, {{"ok", false}, {"error", "head_type must be a string"}});
            headType = body["head_type"].get<std::string>();
            hasHead = true;
        }
        if (body.contains("wrist_type")) {
            if (!body["wrist_type"].is_string())
                return sendJson(res, 400, {{"ok", false}, {"error", "wrist_type must be a string"}});
            wristType = body["wrist_type"].get<std::string>();
            hasWrist = true;
        }
        // Legacy compatibility for the mode field.
        if (!hasHead && !hasWrist && body.contains("mode") && body["mode"].is_string()) {
            const std::string m = body["mode"].get<std::string>();
            if (m == "none") { headType = "none"; wristType = "none"; }
            else if (m == "rgb") { headType = "stereo"; wristType = "rgb"; }
            else if (m == "d405") { headType = "d435i"; wristType = "d405"; }
            else return sendJson(res, 400, {{"ok", false}, {"error", "mode must be none/rgb/d405"}});
        }

        auto optStr = [&](const char* key) -> std::optional<std::string> {
            if (!body.contains(key)) return std::nullopt;
            if (!body[key].is_string()) return std::nullopt;
            return body[key].get<std::string>();
        };
        std::optional<std::vector<std::string>> d405;
        if (body.contains("d405_serials")) {
            if (!body["d405_serials"].is_array())
                return sendJson(res, 400, {{"ok", false}, {"error", "d405_serials must be an array"}});
            std::vector<std::string> v;
            for (const auto& s : body["d405_serials"]) {
                if (!s.is_string())
                    return sendJson(res, 400, {{"ok", false}, {"error", "d405_serials must contain strings"}});
                v.push_back(s.get<std::string>());
            }
            d405 = v;
        }

        // Serialize configuration changes.
        static std::mutex configureMutex;
        std::lock_guard<std::mutex> lock(configureMutex);
        const CameraState previousState = impl_->control.stateSnapshot();
        const CameraConfigResult result = impl_->control.configure(
            headType, wristType, optStr("head_serial"), optStr("wrist_left"), optStr("wrist_right"), d405);
        if (!result.ok) {
            return sendJson(res, result.httpStatus, {{"ok", false}, {"error", result.error},
                                                      {"detection", toJson(result.detection)}});
        }
        const AppConfig eff = impl_->control.effectiveConfig();
        std::string rebuildErr;
        if (impl_->rebuild && !impl_->rebuild(eff, rebuildErr)) {
            // Roll back state and keep the old pipeline if rebuild fails.
            std::string rollbackErr;
            if (!impl_->control.restoreState(previousState, rollbackErr)) {
                rebuildErr += "; rollback failed: " + rollbackErr;
            } else if (impl_->rebuild) {
                // Restart the old pipeline after rollback so capture does not stay stopped.
                std::string restoreErr;
                if (!impl_->rebuild(impl_->control.effectiveConfig(), restoreErr)) {
                    rebuildErr += "; restore old pipeline failed: " + restoreErr;
                }
            }
            return sendJson(res, 500, {{"ok", false}, {"error", "rebuild failed, configuration not applied: " +
                                                                  rebuildErr}});
        }
        if (impl_->onRotation) {
            impl_->onRotation(impl_->control.rotations(), impl_->control.headType() != "d435i");
        }
        sendJson(res, 200, {{"ok", true}, {"head_type", headType}, {"wrist_type", wristType},
                            {"detection", toJson(result.detection)}});
    });

    auto buildRotationPayload = [this](bool include_ok) {
        const CameraState st = impl_->control.stateSnapshot();
        json payload = {
            {"rotation", toJson(impl_->control.rotations())},
            {"rotation_mode", impl_->control.rotationMode()},
            {"preview_rotation_mode", impl_->control.previewRotationMode()},
            {"head_type", impl_->control.headType()},
            {"wrist_type", impl_->control.wristType()},
            {"head_serial", st.headSerial},
            {"wrist_left_serial", impl_->control.wristLeftSerial()},
            {"wrist_right_serial", impl_->control.wristRightSerial()},
            {"wrist_left_device", st.wristLeftDevice},
            {"wrist_right_device", st.wristRightDevice},
        };
        if (include_ok) {
            payload["ok"] = true;
        }
        return payload;
    };

    // POST /api/camera/swap
    impl_->http.Post("/api/camera/swap", [this, buildRotationPayload](const httplib::Request&, httplib::Response& res) {
        static std::mutex swapMutex;
        std::lock_guard<std::mutex> lock(swapMutex);
        const CameraState previousState = impl_->control.stateSnapshot();
        const CameraConfigResult result = impl_->control.swapWrists();
        if (!result.ok) {
            return sendJson(res, result.httpStatus, {{"ok", false}, {"error", result.error}});
        }
        const AppConfig eff = impl_->control.effectiveConfig();
        std::string rebuildErr;
        if (impl_->rebuild && !impl_->rebuild(eff, rebuildErr)) {
            std::string rollbackErr;
            if (!impl_->control.restoreState(previousState, rollbackErr)) {
                rebuildErr += "; rollback failed: " + rollbackErr;
            } else if (impl_->rebuild) {
                // Restart the old pipeline after rollback so capture does not stay stopped.
                std::string restoreErr;
                if (!impl_->rebuild(impl_->control.effectiveConfig(), restoreErr)) {
                    rebuildErr += "; restore old pipeline failed: " + restoreErr;
                }
            }
            return sendJson(res, 500, {{"ok", false}, {"error", "rebuild failed, configuration not applied: " +
                                                                  rebuildErr}});
        }
        sendJson(res, 200, buildRotationPayload(true));
    });

    // GET /api/camera/rotation
    impl_->http.Get("/api/camera/rotation", [buildRotationPayload](const httplib::Request&, httplib::Response& res) {
        sendJson(res, 200, buildRotationPayload(false));
    });

    // POST /api/camera/rotation
    impl_->http.Post("/api/camera/rotation", [this, buildRotationPayload](const httplib::Request& req, httplib::Response& res) {
        std::string err;
        json body = parseJsonOrError(req, err);
        if (body.is_null()) return sendJson(res, 400, {{"ok", false}, {"error", err}});
        std::vector<std::pair<std::string, int>> angles;
        static const char* const keys[] = {"head_left", "head_right", "wrist_left", "wrist_right"};
        for (const char* key : keys) {
            if (!body.contains(key)) continue;
            if (!body[key].is_number_integer())
                return sendJson(res, 400, {{"ok", false}, {"error", std::string(key) + " must be an integer"}});
            angles.emplace_back(key, body[key].get<int>());
        }
        if (angles.empty())
            return sendJson(res, 400, {{"ok", false}, {"error", "no rotation channels in request"}});
        const CameraConfigResult result = impl_->control.setRotations(angles);
        if (!result.ok) {
            return sendJson(res, result.httpStatus, {{"ok", false}, {"error", result.error}});
        }
        if (result.kind == ConfigChangeKind::Rotations && impl_->onRotation) {
            // Notify consumers (e.g. PICO stream) only when angles change; do not restart cameras.
            impl_->onRotation(impl_->control.rotations(), impl_->control.headType() != "d435i");
        }
        sendJson(res, 200, buildRotationPayload(true));
    });

    // POST /api/camera/rotation_mode
    impl_->http.Post("/api/camera/rotation_mode", [this, buildRotationPayload](const httplib::Request& req, httplib::Response& res) {
        std::string err;
        json body = parseJsonOrError(req, err);
        if (body.is_null()) return sendJson(res, 400, {{"ok", false}, {"error", err}});
        if (!body.contains("mode") || !body["mode"].is_string())
            return sendJson(res, 400, {{"ok", false}, {"error", "mode must be preview or service"}});
        const std::string mode = body["mode"].get<std::string>();
        if (mode != "preview" && mode != "service")
            return sendJson(res, 400, {{"ok", false}, {"error", "mode must be preview or service"}});
        if (mode != impl_->control.rotationMode()) {
            impl_->control.setPreviewRotationMode(mode);
        }
        sendJson(res, 200, buildRotationPayload(true));
    });

    // GET /api/camera/preview?camera=head|left|right&kind=rgb|depth
    impl_->http.Get("/api/camera/preview", [this](const httplib::Request& req, httplib::Response& res) {
        const std::string camera = req.has_param("camera") ? req.get_param_value("camera") : "head";
        const std::string kind = req.has_param("kind") ? req.get_param_value("kind") : "rgb";
        if (camera != "head" && camera != "left" && camera != "right")
            return sendJson(res, 400, {{"ok", false}, {"error", "camera must be head, left or right"}});
        if (kind == "rgb") {
            const std::shared_ptr<StreamServer> server = impl_->getServer();
            std::vector<uint8_t> jpeg;
            if (!server || !server->latestJpeg(camera, jpeg))
                return sendJson(res, 404, {{"ok", false}, {"error", "no preview frame available"}});
            res.status = 200;
            res.set_content(reinterpret_cast<const char*>(jpeg.data()), jpeg.size(), "image/jpeg");
            return;
        }
        if (kind == "depth") {
            const std::shared_ptr<StreamServer> server = impl_->getServer();
            int w = 0, h = 0;
            std::vector<uint8_t> raw;
            FrameMeta meta;
            if (!server || !server->latestDepth(camera, w, h, raw, meta))
                return sendJson(res, 404, {{"ok", false}, {"error", "no depth frame available"}});
            std::vector<uint8_t> jpeg;
            if (!encodeDepthJpeg(raw, w, h, impl_->baseCfg.jpegQuality, jpeg))
                return sendJson(res, 500, {{"ok", false}, {"error", "depth encode failed"}});
            res.status = 200;
            res.set_header("X-Capture-Ns", std::to_string(meta.captureNs));
            res.set_header("X-Device-Timestamp-Ms", std::to_string(meta.deviceTimestampMs));
            res.set_header("X-Frame-Number", std::to_string(meta.frameNumber));
            res.set_content(reinterpret_cast<const char*>(jpeg.data()), jpeg.size(), "image/jpeg");
            return;
        }
        sendJson(res, 400, {{"ok", false}, {"error", "kind must be rgb or depth"}});
    });

    // GET /api/camera/depth.meta?camera=head|left|right
    impl_->http.Get("/api/camera/depth.meta", [this](const httplib::Request& req, httplib::Response& res) {
        const std::string camera = req.has_param("camera") ? req.get_param_value("camera") : "head";
        const std::shared_ptr<StreamServer> server = impl_->getServer();
        int w = 0, h = 0;
        std::vector<uint8_t> raw;
        FrameMeta meta;
        if (!server || !server->latestDepth(camera, w, h, raw, meta))
            return sendJson(res, 404, {{"ok", false}, {"error", "no depth frame available"}});
        double scale = 0.0;
        for (const auto& info : server->realsenseInfos()) {
            if (info.name == camera) scale = info.depthScale;
        }
        sendJson(res, 200, {{"camera", camera},
                            {"width", w},
                            {"height", h},
                            {"bytes", raw.size()},
                            {"capture_ns", meta.captureNs},
                            {"device_timestamp_ms", meta.deviceTimestampMs},
                            {"frame_number", meta.frameNumber},
                            {"seq", meta.seq},
                            {"depth_scale", scale}});
    });

}

bool CameraApi::start(std::string& err) {
    if (!impl_->baseCfg.apiEnabled) {
        NXIS_LOGI("camera api disabled by config");
        return true;
    }
    registerRoutes();
    const std::string host = impl_->baseCfg.apiHost;
    const int port = impl_->baseCfg.apiPort;
    if (!impl_->http.bind_to_port(host.c_str(), port)) {
        err = "cannot bind camera api at " + host + ":" + std::to_string(port);
        return false;
    }
    running_.store(true);
    thread_ = std::thread(&CameraApi::serve, this);
    NXIS_LOGI("camera api listening at http://%s:%d", host.c_str(), port);
    return true;
}

void CameraApi::serve() {
    const bool ok = impl_->http.listen_after_bind();
    running_.store(false);
    if (!ok) NXIS_LOGW("camera api listen loop ended unexpectedly");
}

void CameraApi::stop() {
    if (impl_->http.is_running()) impl_->http.stop();
    if (thread_.joinable()) thread_.join();
    running_.store(false);
}

}  // namespace nxis
