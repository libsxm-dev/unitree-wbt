// RealSense capture pipeline: opens color and depth streams via librealsense2
// and publishes the latest frame of each to its Slot.
#include "realsense_pipeline.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <exception>
#include <memory>

#include "common.h"

#ifdef NXIS_HAVE_REALSENSE
#include <librealsense2/rs.hpp>
#endif

namespace nxis {

namespace {

[[maybe_unused]] constexpr int64_t msToNs(int ms) { return static_cast<int64_t>(ms) * 1000000LL; }
[[maybe_unused]] constexpr int64_t kOpenLogIntervalNs = 30LL * 1000000000LL;
[[maybe_unused]] constexpr unsigned kWaitTimeoutMs = 100;

bool validGeometry(int width, int height, int fps) {
    return width >= 2 && height >= 2 && (width & 1) == 0 && (height & 1) == 0 && fps > 0;
}

#ifdef NXIS_HAVE_REALSENSE

const char* streamLabel(rs2_stream type) { return type == RS2_STREAM_COLOR ? "color" : "depth"; }

// Share one rs2::context and serialize pipeline::start() to avoid librealsense2 backend data races.
rs2::context& sharedContext() {
    // Intentionally leaked to avoid blocking exit on librealsense background threads.
    static rs2::context* const ctx = new rs2::context();
    return *ctx;
}

std::mutex& openMutex() {
    static std::mutex m;
    return m;
}

// Check device presence via fast snapshot before start(), which otherwise blocks ~15 s when absent.
bool devicePresent(const std::string& serial) {
    for (rs2::device dev : sharedContext().query_devices()) {
        if (dev.supports(RS2_CAMERA_INFO_SERIAL_NUMBER) && serial == dev.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER)) {
            return true;
        }
    }
    return false;
}

// Log active stream profiles; warn if they differ from config.
void logStreamProfiles(const rs2::pipeline_profile& prof, const RealsenseConfig& cfg) {
    for (const rs2::stream_profile& sp : prof.get_streams()) {
        if (sp.stream_type() != RS2_STREAM_COLOR && sp.stream_type() != RS2_STREAM_DEPTH) continue;
        const rs2::video_stream_profile vsp = sp.as<rs2::video_stream_profile>();
        const bool isColor = sp.stream_type() == RS2_STREAM_COLOR;
        const int wantW = isColor ? cfg.colorWidth : cfg.depthWidth;
        const int wantH = isColor ? cfg.colorHeight : cfg.depthHeight;
        const int wantFps = isColor ? cfg.colorFps : cfg.depthFps;
        const rs2_format wantFmt = isColor ? RS2_FORMAT_RGB8 : RS2_FORMAT_Z16;

        const bool match = vsp.width() == wantW && vsp.height() == wantH && vsp.fps() == wantFps && vsp.format() == wantFmt;
        if (match) {
            NXIS_LOGI("[%s] %s stream: %dx%d %s @ %d fps", cfg.name.c_str(), streamLabel(sp.stream_type()), vsp.width(),
                      vsp.height(), rs2_format_to_string(vsp.format()), vsp.fps());
        } else {
            NXIS_LOGW("[%s] %s stream: the camera selected %dx%d %s @ %d fps instead of %dx%d %s @ %d fps",
                      cfg.name.c_str(), streamLabel(sp.stream_type()), vsp.width(), vsp.height(),
                      rs2_format_to_string(vsp.format()), vsp.fps(), wantW, wantH, rs2_format_to_string(wantFmt), wantFps);
        }
    }

    try {
        const float scale = prof.get_device().first<rs2::depth_sensor>().get_depth_scale();
        NXIS_LOGI("[%s] depth unit: %.6f m (1 unit = %.4f mm)", cfg.name.c_str(), scale, scale * 1000.0f);
    } catch (const std::exception& e) {
        NXIS_LOGW("[%s] cannot read the depth unit: %s", cfg.name.c_str(), e.what());
    }
}

void copyFrame(const rs2::video_frame& frame, int rowBytes, int rows, uint8_t* dst) {
    const uint8_t* src = static_cast<const uint8_t*>(frame.get_data());
    const int stride = frame.get_stride_in_bytes();
    if (stride == rowBytes) {
        std::memcpy(dst, src, static_cast<size_t>(rowBytes) * rows);
    } else {
        for (int y = 0; y < rows; ++y) {
            std::memcpy(dst + static_cast<size_t>(y) * rowBytes, src + static_cast<size_t>(y) * stride, rowBytes);
        }
    }
}

#endif  // NXIS_HAVE_REALSENSE

}  // namespace

std::vector<std::pair<std::string, std::string>> enumerateRealsenseDevices() {
    std::vector<std::pair<std::string, std::string>> out;
#ifdef NXIS_HAVE_REALSENSE
    try {
        std::lock_guard<std::mutex> lk(openMutex());
        for (const rs2::device& dev : sharedContext().query_devices()) {
            std::string serial = "unknown";
            std::string model = "Intel RealSense";
            try {
                if (dev.supports(RS2_CAMERA_INFO_SERIAL_NUMBER)) {
                    serial = dev.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER);
                }
                if (dev.supports(RS2_CAMERA_INFO_NAME)) {
                    model = dev.get_info(RS2_CAMERA_INFO_NAME);
                }
            } catch (const std::exception&) {
            }
            out.emplace_back(std::move(serial), std::move(model));
        }
    } catch (const std::exception& e) {
        NXIS_LOGW("RealSense enumeration failed: %s", e.what());
    }
#endif
    return out;
}

RealsensePipeline::RealsensePipeline(const RealsenseConfig& cfg, const CameraTuning& tuning)
    : cfg_(cfg), tuning_(tuning) {}

RealsensePipeline::~RealsensePipeline() { stop(); }

bool RealsensePipeline::start(std::string& err) {
    if (started_) return true;

    if (cfg_.serial.empty()) {
        err = "camera '" + cfg_.name + "': the RealSense serial number is empty";
        return false;
    }
    if (!validGeometry(cfg_.colorWidth, cfg_.colorHeight, cfg_.colorFps) ||
        !validGeometry(cfg_.depthWidth, cfg_.depthHeight, cfg_.depthFps)) {
        err = "camera '" + cfg_.name +
              "': unsupported stream geometry (width/height must be positive and even, fps positive)";
        return false;
    }

#ifndef NXIS_HAVE_REALSENSE
    err = "camera '" + cfg_.name +
          "': this build has no RealSense support (libs/realsense2/lib/<arch>/librealsense2.so* not found)";
    return false;
#else
    stop_.store(false);
    try {
        thread_ = std::thread(&RealsensePipeline::captureLoop, this);
    } catch (const std::exception& e) {
        err = std::string("failed to start the capture thread: ") + e.what();
        return false;
    }
    started_ = true;
    return true;
#endif
}

void RealsensePipeline::requestStop() {
    {
        std::lock_guard<MonoCondMutex> lk(stopCm_);
        stop_.store(true);
        stopCm_.notifyAll();
    }
    colorEvent_.publish();
    depthEvent_.publish();
}

void RealsensePipeline::stop() {
    if (!started_) return;
    requestStop();
    if (thread_.joinable()) thread_.join();
    started_ = false;
}

void RealsensePipeline::sleepInterruptible(int ms) {
    const int64_t deadline = nowNs() + msToNs(ms);
    std::lock_guard<MonoCondMutex> lk(stopCm_);
    while (!stop_.load() && nowNs() < deadline) stopCm_.waitUntil(deadline);
}

uint64_t RealsensePipeline::beginSession() {
    std::lock_guard<std::mutex> lc(color_.mutex);
    std::lock_guard<std::mutex> ld(depth_.mutex);
    color_.have = false;
    depth_.have = false;
    return ++session_;
}

void RealsensePipeline::endSession() {
    std::lock_guard<std::mutex> lc(color_.mutex);
    std::lock_guard<std::mutex> ld(depth_.mutex);
    color_.have = false;
    depth_.have = false;
    ++session_;
}

void RealsensePipeline::publish(Slot& slot, FrameEvent& event, const uint8_t* src, size_t bytes,
                                int64_t captureNs, uint64_t session) {
    {
        std::lock_guard<std::mutex> lk(slot.mutex);
        if (session != session_) return;
        slot.data.assign(src, src + bytes);
        ++slot.seq;
        slot.captureNs = captureNs;
        slot.have = true;
    }
    event.publish();
}

RealsensePipeline::FetchResult RealsensePipeline::fetch(Slot& slot, uint64_t& seenSeq, int64_t nowNsValue,
                                                        int64_t staleNs, std::vector<uint8_t>& dst) {
    std::lock_guard<std::mutex> lk(slot.mutex);
    if (!slot.have || nowNsValue - slot.captureNs > staleNs) {
        return FetchResult::Black;
    }
    if (slot.seq == seenSeq) {
        return FetchResult::Unchanged;
    }
    dst = slot.data;
    seenSeq = slot.seq;
    return FetchResult::Updated;
}

RealsensePipeline::FetchResult RealsensePipeline::fetchColor(uint64_t& seenSeq, int64_t nowNsValue, int64_t staleNs,
                                                             std::vector<uint8_t>& dst) {
    return fetch(color_, seenSeq, nowNsValue, staleNs, dst);
}

RealsensePipeline::FetchResult RealsensePipeline::fetchDepth(uint64_t& seenSeq, int64_t nowNsValue, int64_t staleNs,
                                                             std::vector<uint8_t>& dst) {
    return fetch(depth_, seenSeq, nowNsValue, staleNs, dst);
}

uint64_t RealsensePipeline::waitForColor(uint64_t base, uint64_t need, int64_t deadlineNs) const {
    return colorEvent_.waitFor(base, need, deadlineNs);
}

uint64_t RealsensePipeline::waitForDepth(uint64_t base, uint64_t need, int64_t deadlineNs) const {
    return depthEvent_.waitFor(base, need, deadlineNs);
}

#ifdef NXIS_HAVE_REALSENSE

void RealsensePipeline::captureLoop() {
    setCurrentThreadName("rs_" + cfg_.name);
    const char* name = cfg_.name.c_str();

    const int baseRetryMs = std::max(1, tuning_.retryIntervalMs);
    const int maxRetryMs = std::max(baseRetryMs, tuning_.maxRetryIntervalMs);
    int backoffMs = baseRetryMs;
    auto growBackoff = [&]() { backoffMs = std::min(backoffMs * 2, maxRetryMs); };

    std::string lastOpenErr;
    int64_t lastOpenLogNs = 0;

    std::unique_ptr<rs2::pipeline> pipe;
    std::vector<uint8_t> colorBuf(static_cast<size_t>(cfg_.colorWidth) * cfg_.colorHeight * 3);
    std::vector<uint8_t> depthBuf(static_cast<size_t>(cfg_.depthWidth) * cfg_.depthHeight * 2);

    while (!stop_.load()) {
        std::string reason;
        const int64_t openStartNs = nowNs();

        bool opened = false;
        try {
            std::lock_guard<std::mutex> lk(openMutex());
            if (stop_.load()) break;
            if (!devicePresent(cfg_.serial)) {
                reason = "no camera with this serial number is connected";
            } else {
                pipe.reset(new rs2::pipeline(sharedContext()));
                rs2::config rc;
                rc.enable_device(cfg_.serial);
                rc.enable_stream(RS2_STREAM_COLOR, cfg_.colorWidth, cfg_.colorHeight, RS2_FORMAT_RGB8, cfg_.colorFps);
                rc.enable_stream(RS2_STREAM_DEPTH, cfg_.depthWidth, cfg_.depthHeight, RS2_FORMAT_Z16, cfg_.depthFps);
                const rs2::pipeline_profile prof = pipe->start(rc);
                logStreamProfiles(prof, cfg_);
                opened = true;
            }
        } catch (const std::exception& e) {
            reason = e.what();
            pipe.reset();
        }

        if (!opened) {
            const int64_t now = nowNs();
            int waitMs = baseRetryMs;
            if (now - openStartNs > msToNs(1000)) {
                growBackoff();
                waitMs = backoffMs;
            }
            if (reason != lastOpenErr || now - lastOpenLogNs > kOpenLogIntervalNs) {
                NXIS_LOGW("[%s] camera %s unavailable (%s); showing black and retrying", name, cfg_.serial.c_str(),
                          reason.c_str());
                lastOpenErr = reason;
                lastOpenLogNs = now;
            }
            sleepInterruptible(waitMs);
            continue;
        }
        lastOpenErr.clear();

        const uint64_t session = beginSession();
        stats_.streaming.store(true);
        NXIS_LOGI("[%s] %s opened", name, cfg_.serial.c_str());

        const int64_t startNs = nowNs();
        int64_t lastFrameNs = startNs;
        int64_t firstFrameNs = 0;

        while (!stop_.load()) {
            try {
                rs2::frameset frames;
                if (!pipe->try_wait_for_frames(&frames, kWaitTimeoutMs)) {
                    const int limitMs = firstFrameNs ? tuning_.frameTimeoutMs : tuning_.firstFrameTimeoutMs;
                    if (nowNs() - lastFrameNs > msToNs(limitMs)) {
                        reason = "no frame received for " + std::to_string((nowNs() - lastFrameNs) / 1000000) + " ms";
                        break;
                    }
                    continue;
                }
                const int64_t now = nowNs();

                if (firstFrameNs == 0) {
                    firstFrameNs = now;
                    NXIS_LOGI("[%s] video stream is live (first frame after %.0f ms)", name, (now - startNs) / 1e6);
                }
                lastFrameNs = now;
                stats_.captured.fetch_add(1, std::memory_order_relaxed);

                const rs2::video_frame color = frames.get_color_frame();
                const rs2::depth_frame depth = frames.get_depth_frame();

                const bool colorOk =
                    color && color.get_width() == cfg_.colorWidth && color.get_height() == cfg_.colorHeight;
                const bool depthOk =
                    depth && depth.get_width() == cfg_.depthWidth && depth.get_height() == cfg_.depthHeight;
                if (colorOk) {
                    copyFrame(color, cfg_.colorWidth * 3, cfg_.colorHeight, colorBuf.data());
                    publish(color_, colorEvent_, colorBuf.data(), colorBuf.size(), now, session);
                }
                if (depthOk) {
                    copyFrame(depth, cfg_.depthWidth * 2, cfg_.depthHeight, depthBuf.data());
                    publish(depth_, depthEvent_, depthBuf.data(), depthBuf.size(), now, session);
                }
                if (colorOk && depthOk) {
                    stats_.decoded.fetch_add(1, std::memory_order_relaxed);
                } else {
                    stats_.decodeFailed.fetch_add(1, std::memory_order_relaxed);
                }
            } catch (const std::exception& e) {
                reason = e.what();
                break;
            }
        }

        endSession();
        stats_.streaming.store(false);
        try {
            pipe->stop();
        } catch (const std::exception& e) {
            NXIS_LOGW("[%s] stopping the camera failed: %s", name, e.what());
        }
        pipe.reset();

        if (!stop_.load()) {
            stats_.reconnects.fetch_add(1, std::memory_order_relaxed);
            const bool healthy = firstFrameNs != 0 && lastFrameNs - firstFrameNs >= msToNs(tuning_.healthySessionMs);
            if (healthy) {
                backoffMs = baseRetryMs;
            } else {
                growBackoff();
            }
            NXIS_LOGW("[%s] video stream lost (%s); showing black, reconnecting in %d ms", name, reason.c_str(),
                      backoffMs);
            sleepInterruptible(backoffMs);
        }
    }
}

#else  // !NXIS_HAVE_REALSENSE

void RealsensePipeline::captureLoop() {}

#endif

}  // namespace nxis
