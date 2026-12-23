#include "stream_server.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <string>

#include <zstd.h>

#include "common.h"
#include "udev_rules.h"

namespace nxis {

namespace {

constexpr int64_t kSecondNs = 1000000000LL;
// Offline placeholder cadence: depth zeros are ~600 KB so send at 1 Hz; JPEG black frames use output cadence.
constexpr int64_t kDepthOfflinePeriodNs = kSecondNs;

}  // namespace

StreamServer::StreamServer(const AppConfig& cfg, PicoServer* pico)
    : cfg_(cfg), pico_(pico) {}

StreamServer::~StreamServer() { stop(); }

void StreamServer::addUsbStream(const CameraSettings& cam, const char* name, ImageId id) {
    // Wait for /dev/cam_* udev symlinks to recover after re-enumeration; skip for plain /dev/videoN nodes.
    if (cam.device.rfind("/dev/cam_", 0) == 0) {
        bool remapped = false;
        std::string udevErr;
        if (waitForUdevCameraReady({cam.device}, 3000, true, remapped, udevErr)) {
            if (remapped) {
                NXIS_LOGI("[%s] udev mapping recovered after re-enumeration: %s -> %s", name,
                          cam.device.c_str(), resolveUdevLink(cam.device).c_str());
            }
        } else {
            NXIS_LOGW("[%s] udev camera not ready yet (%s); capture will keep retrying", name,
                      udevErr.c_str());
        }
    }
    CameraConfig cc;
    cc.name = name;
    cc.device = cam.device;
    cc.width = cam.width;
    cc.height = cam.height;
    cc.fps = cam.fps;
    usbCameras_.emplace_back(new CameraPipeline(cc, CameraTuning(), kJpegSubsamp, id == ImageId::HeadStereo));

    std::unique_ptr<Stream> s(new Stream());
    s->imageId = static_cast<uint8_t>(id);
    s->name = imageIdName(s->imageId);
    s->kind = StreamKind::Jpeg;
    s->source = SourceKind::Usb;
    s->usb = usbCameras_.back().get();
    s->width = cam.width;
    s->height = cam.height;
    s->fps = cam.fps;
    s->device = cam.device;
    streams_.push_back(std::move(s));
}

void StreamServer::addRealsenseStreams(const CameraSettings& cam, const char* name, ImageId rgbId, ImageId depthId) {
    RealsenseConfig rc;
    rc.name = name;
    rc.serial = cam.device;
    rc.colorWidth = cam.width;
    rc.colorHeight = cam.height;
    rc.colorFps = cam.fps;
    rc.depthWidth = cam.depthWidth;
    rc.depthHeight = cam.depthHeight;
    rc.depthFps = cam.depthFps;
    rsCameras_.emplace_back(new RealsensePipeline(rc, CameraTuning()));

    std::unique_ptr<Stream> rgb(new Stream());
    rgb->imageId = static_cast<uint8_t>(rgbId);
    rgb->name = imageIdName(rgb->imageId);
    rgb->kind = StreamKind::Jpeg;
    rgb->source = SourceKind::RealsenseColor;
    rgb->rs = rsCameras_.back().get();
    rgb->width = cam.width;
    rgb->height = cam.height;
    rgb->fps = cam.fps;
    rgb->device = cam.device;
    streams_.push_back(std::move(rgb));

    std::unique_ptr<Stream> depth(new Stream());
    depth->imageId = static_cast<uint8_t>(depthId);
    depth->name = imageIdName(depth->imageId);
    depth->kind = StreamKind::DepthZ16;
    depth->source = SourceKind::RealsenseDepth;
    depth->rs = rsCameras_.back().get();
    depth->width = cam.depthWidth;
    depth->height = cam.depthHeight;
    depth->fps = cam.depthFps;
    depth->device = cam.device;
    streams_.push_back(std::move(depth));
}

void StreamServer::initStreamRate(Stream& s) {
    // Output decimation: emit 1 of every N camera frames.
    int wantFps = (cfg_.fps > 0) ? std::min(cfg_.fps, s.fps) : s.fps;
    if (s.kind == StreamKind::DepthZ16 && cfg_.depthOutputFps > 0) {
        wantFps = std::min(wantFps, cfg_.depthOutputFps);
    }
    s.decimation = static_cast<unsigned>((s.fps + wantFps - 1) / wantFps);
    if (s.decimation < 1) s.decimation = 1;
    s.outFps = static_cast<double>(s.fps) / s.decimation;
}

bool StreamServer::start(std::string& err) {
    if (started_) return true;
    stop_.store(false);

    // ---- Validate config ----
    if (cfg_.staleMs < 1) {
        err = "stale_ms must be positive";
        return false;
    }
    if (cfg_.fps < 0) {
        err = "fps must not be negative";
        return false;
    }
    if (cfg_.statsIntervalSec < 0) {
        err = "stats_interval must not be negative";
        return false;
    }
    if (cfg_.headEnabled && cfg_.head.type != "usb" && cfg_.head.type != "realsense") {
        err = "head_camera_type must be \"usb\" (stereo), \"realsense\" (D435i) or \"none\"";
        return false;
    }

    // ---- Create cameras and output streams ----
    if (cfg_.headEnabled) {
        if (cfg_.head.type == "realsense") {
            addRealsenseStreams(cfg_.head, "head", ImageId::HeadRgb, ImageId::HeadDepth);
        } else {
            addUsbStream(cfg_.head, "head", ImageId::HeadStereo);
        }
    }
    if (cfg_.leftEnabled) {
        if (cfg_.left.type == "realsense") {
            addRealsenseStreams(cfg_.left, "left", ImageId::LeftRgb, ImageId::LeftDepth);
        } else {
            addUsbStream(cfg_.left, "left", ImageId::LeftRgb);
        }
    }
    if (cfg_.rightEnabled) {
        if (cfg_.right.type == "realsense") {
            addRealsenseStreams(cfg_.right, "right", ImageId::RightRgb, ImageId::RightDepth);
        } else {
            addUsbStream(cfg_.right, "right", ImageId::RightRgb);
        }
    }
    if (streams_.empty() && usbCameras_.empty() && rsCameras_.empty()) {
        NXIS_LOGI("camera_mode=none: no camera streams enabled");
    }

    for (auto& sp : streams_) {
        Stream& s = *sp;
        initStreamRate(s);

        switch (s.source) {
            case SourceKind::Usb:
                if (!s.yuv.allocate(s.width, s.height, kJpegSubsamp)) {
                    err = "stream '" + s.name + "': unsupported frame geometry " + std::to_string(s.width) + "x" +
                          std::to_string(s.height);
                    return false;
                }
                break;
            case SourceKind::RealsenseColor:
                s.rgb.assign(static_cast<size_t>(s.width) * s.height * 3, 0);
                break;
            case SourceKind::RealsenseDepth:
                s.depth.assign(static_cast<size_t>(s.width) * s.height * 2, 0);
                break;
        }
        if (s.kind == StreamKind::Jpeg) s.encoder.setQuality(cfg_.jpegQuality);

        // Dedicated socket/sender per stream so one slow link cannot stall others.
        s.sender.reset(new UdpSender());
        if (!s.sender->open(cfg_.targets, cfg_.port, cfg_.targetsOnLinkOnly, err)) {
            err = "stream '" + s.name + "': " + err;
            return false;
        }

        std::string format;
        if (s.kind == StreamKind::DepthZ16) {
            format = cfg_.depthZstdLevel ? "Z16 (Zstd level " + std::to_string(cfg_.depthZstdLevel) + ")" : "raw Z16";
        } else {
            format = "JPEG (quality " + std::to_string(cfg_.jpegQuality) + ", 4:2:0)";
            if (s.imageId == static_cast<uint8_t>(ImageId::HeadStereo)) format = "MJPEG passthrough, fallback " + format;
        }
    // Log configured device/serial, resolved symlink, and stream parameters.
        if (s.source == SourceKind::Usb) {
            const std::string resolved = (s.device.rfind("/dev/cam_", 0) == 0)
                                             ? resolveUdevLink(s.device)
                                             : std::string();
            NXIS_LOGI("stream 0x%02x %-10s USB device=%s%s %s %dx%d, target %.3g fps, UDP -> %s",
                      s.imageId, s.name.c_str(), s.device.c_str(),
                      resolved.empty() ? "" : (" (->" + resolved + ")").c_str(),
                      format.c_str(), s.width, s.height, s.outFps, s.sender->describeTargets().c_str());
        } else {
            NXIS_LOGI("stream 0x%02x %-10s RS serial=%s %s %dx%d, target %.3g fps, UDP -> %s",
                      s.imageId, s.name.c_str(), s.device.c_str(),
                      format.c_str(), s.width, s.height, s.outFps, s.sender->describeTargets().c_str());
        }
    }

    // From here on, any failure must clean up via stop().
    started_ = true;

    // ---- Start capture threads (offline cameras retry in the background) ----
    for (auto& cam : usbCameras_) {
        if (!cam->start(err)) {
            stop();
            return false;
        }
    }
    for (auto& cam : rsCameras_) {
        if (!cam->start(err)) {
            stop();
            return false;
        }
    }

    // ---- Start output threads ----
    try {
        for (auto& sp : streams_) sp->thread = std::thread(&StreamServer::runStream, this, std::ref(*sp));
    } catch (const std::exception& e) {
        err = std::string("failed to start output threads: ") + e.what();
        stop();
        return false;
    }
    return true;
}

void StreamServer::stop() {
    if (!started_) return;
    stop_.store(true);
    // Signal all cameras to stop first (waking waiting output threads), then join in parallel.
    for (auto& cam : usbCameras_) cam->requestStop();
    for (auto& cam : rsCameras_) cam->requestStop();
    for (auto& sp : streams_) {
        if (sp->thread.joinable()) sp->thread.join();
    }
    const int64_t t0 = nowNs();
    for (auto& cam : usbCameras_) cam->stop();
    for (auto& cam : rsCameras_) cam->stop();
    const int64_t waitedMs = (nowNs() - t0) / 1000000;
    if (waitedMs > 1500) {
        NXIS_LOGW("shutdown took %lld ms: a camera driver call was blocked (camera not responding)",
                  static_cast<long long>(waitedMs));
    }
    {
        std::lock_guard<std::mutex> lock(containersMutex_);
        streams_.clear();
        usbCameras_.clear();
        rsCameras_.clear();
    }
    started_ = false;
}

void StreamServer::run(const volatile std::sig_atomic_t* stopFlag) {
    if (!started_) return;
    // Do not rename the main thread; tools like pgrep/killall match the process name.

    const int64_t statsNs = static_cast<int64_t>(cfg_.statsIntervalSec) * kSecondNs;
    int64_t lastStatsNs = nowNs();
    while (*stopFlag == 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        if (statsNs > 0) {
            const int64_t t = nowNs();
            if (t - lastStatsNs >= statsNs) {
                printStats((t - lastStatsNs) / 1e9);
                lastStatsNs = t;
            }
        }
    }
}

uint64_t StreamServer::waitForFrames(const Stream& s, uint64_t base, int64_t deadlineNs) const {
    switch (s.source) {
        case SourceKind::Usb: return s.usb->waitForFrame(base, s.decimation, deadlineNs);
        case SourceKind::RealsenseColor: return s.rs->waitForColor(base, s.decimation, deadlineNs);
        case SourceKind::RealsenseDepth: return s.rs->waitForDepth(base, s.decimation, deadlineNs);
    }
    return base;
}

FetchResult StreamServer::fetchFrame(Stream& s, uint64_t& seenSeq, int64_t nowNsValue, int64_t staleNs,
                                      FrameMeta* meta, bool* sourceBlack, FrameQuality* quality) {
    if (sourceBlack) *sourceBlack = true;
    switch (s.source) {
        case SourceKind::Usb: {
            bool black = true;
            const FetchResult r = s.usb->fetch(
                seenSeq, nowNsValue, staleNs,
                [&s](const YuvFrame& yuv, const std::vector<uint8_t>& jpeg) {
                    s.mjpeg = jpeg;
                    if (s.mjpeg.empty()) s.yuv = yuv;
                },
                &black, quality, meta);
            if (sourceBlack) *sourceBlack = black;
            return r;
        }
        case SourceKind::RealsenseColor:
            return s.rs->fetchColor(seenSeq, nowNsValue, staleNs, s.rgb, meta, sourceBlack, quality);
        case SourceKind::RealsenseDepth:
            return s.rs->fetchDepth(seenSeq, nowNsValue, staleNs, s.depth, meta, sourceBlack, quality);
    }
    return FetchResult::Black;
}

bool StreamServer::encodeFrame(Stream& s, const uint8_t*& jpeg, size_t& jpegSize, std::string& err) {
    if (s.source == SourceKind::Usb) return s.encoder.encode(s.yuv, jpeg, jpegSize, err);
    return s.encoder.encodeRgb(s.rgb.data(), s.width, s.height, jpeg, jpegSize, err);
}

// ----------------------------------------------------------------------------
// Output thread (one per stream)
// ----------------------------------------------------------------------------
void StreamServer::runStream(Stream& s) {
    setCurrentThreadName("out_" + s.name);
    const char* name = s.name.c_str();

    const int64_t periodNs = static_cast<int64_t>(std::llround(kSecondNs / s.outFps));
    const int64_t offlineNs = (s.kind == StreamKind::DepthZ16) ? kDepthOfflinePeriodNs : periodNs;
    const int64_t staleNs = static_cast<int64_t>(cfg_.staleMs) * 1000000LL;

    bool live = false;
    bool black = false;  // Whether the buffer currently holds a black/zero frame
    uint64_t seenEvents = 0;
    uint64_t seenSeq = 0;
    int64_t lastSendNs = nowNs() - periodNs;
    int64_t lastEncodeErrLogNs = 0;

    const uint8_t* payload = nullptr;
    size_t payloadSize = 0;
    uint8_t encoding = wire::kUncompressed;
    bool havePayload = false;
    uint64_t frameId = 0;

    try {
        std::unique_ptr<ZSTD_CCtx, decltype(&ZSTD_freeCCtx)> zstd(nullptr, ZSTD_freeCCtx);
        std::vector<uint8_t> compressed;
        if (s.kind == StreamKind::DepthZ16 && cfg_.depthZstdLevel) {
            zstd.reset(ZSTD_createCCtx());
            if (zstd) compressed.resize(ZSTD_compressBound(s.depth.size()));
            else NXIS_LOGW("[%s] cannot initialize Zstd, sending raw Z16", name);
        }
        while (!stop_.load()) {
            // 1. Wait for trigger: online waits up to 2 periods for decimation frames; offline ticks at fixed interval.
            const int64_t deadline = lastSendNs + (live ? periodNs * 2 : offlineNs);
            seenEvents = waitForFrames(s, seenEvents, deadline);
            if (stop_.load()) break;

            const int64_t now = nowNs();
            if (live) {
                lastSendNs = now;
            } else {
                // Accumulate target time to avoid drift; resync if far behind.
                lastSendNs += offlineNs;
                if (lastSendNs > now || now - lastSendNs > offlineNs) lastSendNs = now;
            }

            // 2. Fetch latest frame; fill black if unavailable.
            FrameMeta frameMeta;
            bool sourceBlack = true;
            FrameQuality quality;
            const FetchResult r = fetchFrame(s, seenSeq, now, staleNs, &frameMeta, &sourceBlack, &quality);
            if (r == FetchResult::Updated && s.kind == StreamKind::DepthZ16) {
                keepDepthPreview(s, s.depth.data(), s.depth.size(), frameMeta);
            }
            bool dirty = false;
            if (r == FetchResult::Black) {
                live = false;
                if (!black) {
                    switch (s.source) {
                        case SourceKind::Usb:
                            s.mjpeg.clear();
                            s.yuv.fillBlack();
                            break;
                        case SourceKind::RealsenseColor: std::fill(s.rgb.begin(), s.rgb.end(), 0); break;
                        case SourceKind::RealsenseDepth: std::fill(s.depth.begin(), s.depth.end(), 0); break;
                    }
                    black = true;
                    dirty = true;
                }
            } else {
                live = true;
                if (r == FetchResult::Updated) {
                    black = false;
                    dirty = true;
                }
            }
            // A frame is valid only if newly fetched, non-black/placeholder, and not frozen
            // (same content with stalled sequence/timestamp).
            bool validFrame = false;
            if (r == FetchResult::Updated) {
                const bool healthy = s.health.accept(quality, frameMeta.frameNumber, frameMeta.deviceTimestampMs,
                                                     now, static_cast<int64_t>(cfg_.freezeTimeoutMs) * 1000000LL);
                sourceBlack = !healthy;
                s.contentKind.store(static_cast<int>(quality.content), std::memory_order_relaxed);
                s.frozen.store(s.health.frozen(), std::memory_order_relaxed);
                if (healthy) {
                    validFrame = true;
                } else if (s.health.frozen()) {
                    s.frozenFrames.fetch_add(1, std::memory_order_relaxed);
                }
            }
            if (validFrame) {
                s.lastValidNs.store(now, std::memory_order_relaxed);
                int64_t expected = 0;
                s.firstValidNs.compare_exchange_strong(expected, now, std::memory_order_relaxed);
                s.validFrames.fetch_add(1, std::memory_order_relaxed);
            }
            // Keep live true while a valid frame arrived within staleNs so Unchanged fetches do not flicker.
            const int64_t lastValid = s.lastValidNs.load(std::memory_order_relaxed);
            s.live.store(lastValid > 0 && now - lastValid <= staleNs, std::memory_order_relaxed);

            // 3. Reuse last encoded payload when the frame has not changed.
            if (s.kind == StreamKind::Jpeg) {
                if (!s.mjpeg.empty()) {
                    payload = s.mjpeg.data();
                    payloadSize = s.mjpeg.size();
                    havePayload = true;
                } else if (dirty || !havePayload) {
                    const int64_t t0 = nowNs();
                    std::string encErr;
                    if (!encodeFrame(s, payload, payloadSize, encErr)) {
                        havePayload = false;
                        if (t0 - lastEncodeErrLogNs > 5 * kSecondNs) {
                            NXIS_LOGE("[%s] JPEG encode failed: %s", name, encErr.c_str());
                            lastEncodeErrLogNs = t0;
                        }
                        continue;
                    }
                    havePayload = true;
                    s.encodeNs.fetch_add(static_cast<uint64_t>(nowNs() - t0), std::memory_order_relaxed);
                    s.encodes.fetch_add(1, std::memory_order_relaxed);
                }
            } else if (dirty || !havePayload) {
                payload = s.depth.data();
                payloadSize = s.depth.size();
                encoding = wire::kUncompressed;
                havePayload = true;
                if (zstd) {
                    const int64_t t0 = nowNs();
                    const size_t n = ZSTD_compressCCtx(zstd.get(), compressed.data(), compressed.size(),
                                                        s.depth.data(), s.depth.size(), cfg_.depthZstdLevel);
                    s.encodeNs.fetch_add(static_cast<uint64_t>(nowNs() - t0), std::memory_order_relaxed);
                    s.encodes.fetch_add(1, std::memory_order_relaxed);
                    if (!ZSTD_isError(n) && n < payloadSize) {
                        payload = compressed.data();
                        payloadSize = n;
                        encoding = wire::kDepthZstd;
                    }
                }
            }

            // 4. Send
            if (!s.sender->sendFrame(s.imageId, frameId, payload, payloadSize, encoding)) {
                s.sendFailures.fetch_add(1, std::memory_order_relaxed);
            }
            if (s.kind == StreamKind::Jpeg && payload && payloadSize > 0) {
                keepJpegPreview(s, payload, payloadSize);
            }
            // Forward the unrotated head JPEG to the PICO XRobotoolkit H.264 stream.
            if (pico_ && s.kind == StreamKind::Jpeg && payload && payloadSize > 0 &&
                (s.imageId == static_cast<uint8_t>(ImageId::HeadStereo) ||
                 s.imageId == static_cast<uint8_t>(ImageId::HeadRgb))) {
                pico_->publishHeadJpeg(payload, payloadSize);
            }
            ++frameId;
            s.frames.fetch_add(1, std::memory_order_relaxed);
            s.bytes.fetch_add(payloadSize, std::memory_order_relaxed);
        }
    } catch (const std::exception& e) {
        NXIS_LOGE("[%s] output thread stopped: %s", name, e.what());
    }
}

void StreamServer::keepDepthPreview(const Stream& s, const uint8_t* data, size_t size, const FrameMeta& meta) {
    std::lock_guard<std::mutex> lock(depthMutex_);
    for (auto& entry : depthPreviews_) {
        if (entry.first == s.name) {
            entry.second.width = s.width;
            entry.second.height = s.height;
            entry.second.raw.assign(data, data + size);
            entry.second.meta = meta;
            entry.second.meta.seq = s.frames.load(std::memory_order_relaxed);
            entry.second.valid = true;
            return;
        }
    }
    DepthPreview entry;
    entry.width = s.width;
    entry.height = s.height;
    entry.raw.assign(data, data + size);
    entry.meta = meta;
    entry.meta.seq = s.frames.load(std::memory_order_relaxed);
    entry.valid = true;
    depthPreviews_.emplace_back(s.name, std::move(entry));
}

bool StreamServer::latestDepth(const std::string& channel, int& width, int& height, std::vector<uint8_t>& raw,
                               FrameMeta& meta) const {
    std::string name = channel;
    if (name == "head") name = "head_depth";
    else if (name == "left") name = "left_depth";
    else if (name == "right") name = "right_depth";
    std::lock_guard<std::mutex> lock(depthMutex_);
    for (const auto& entry : depthPreviews_) {
        if (entry.first == name && entry.second.valid) {
            width = entry.second.width;
            height = entry.second.height;
            raw = entry.second.raw;
            meta = entry.second.meta;
            return true;
        }
    }
    return false;
}

void StreamServer::keepJpegPreview(const Stream& s, const uint8_t* data, size_t size) {
    if (!data || size == 0) return;
    std::string key;
    if (s.imageId == static_cast<uint8_t>(ImageId::HeadStereo) ||
        s.imageId == static_cast<uint8_t>(ImageId::HeadRgb)) {
        key = "head";
    } else if (s.imageId == static_cast<uint8_t>(ImageId::LeftRgb)) {
        key = "left";
    } else if (s.imageId == static_cast<uint8_t>(ImageId::RightRgb)) {
        key = "right";
    } else {
        return;
    }
    std::lock_guard<std::mutex> lock(jpegMutex_);
    for (auto& entry : jpegPreviews_) {
        if (entry.first == key) {
            entry.second.assign(data, data + size);
            return;
        }
    }
    jpegPreviews_.emplace_back(std::move(key), std::vector<uint8_t>(data, data + size));
}

bool StreamServer::latestJpeg(const std::string& channel, std::vector<uint8_t>& jpeg) const {
    std::lock_guard<std::mutex> lock(jpegMutex_);
    for (const auto& entry : jpegPreviews_) {
        if (entry.first == channel && !entry.second.empty()) {
            jpeg = entry.second;
            return true;
        }
    }
    return false;
}

std::vector<RealsenseStreamInfo> StreamServer::realsenseInfos() const {
    std::vector<RealsenseStreamInfo> out;
    std::lock_guard<std::mutex> lock(containersMutex_);
    for (const auto& cam : rsCameras_) out.push_back(cam->info());
    return out;
}

std::vector<StreamServer::StreamStatus> StreamServer::streamStatus() const {
    std::vector<StreamStatus> out;
    std::lock_guard<std::mutex> lock(containersMutex_);
    for (const auto& sp : streams_) {
        StreamStatus st;
        st.imageId = sp->imageId;
        st.name = sp->name;
        st.width = sp->width;
        st.height = sp->height;
        st.fps = sp->outFps;
        st.live = sp->live.load(std::memory_order_relaxed);
        st.frames = sp->frames.load(std::memory_order_relaxed);
        st.validFrames = sp->validFrames.load(std::memory_order_relaxed);
        st.lastValidNs = sp->lastValidNs.load(std::memory_order_relaxed);
        out.push_back(std::move(st));
    }
    return out;
}

std::vector<StreamServer::StreamHealth> StreamServer::streamHealth(int64_t windowNs, double minFps) const {
    std::vector<StreamHealth> out;
    std::lock_guard<std::mutex> lock(containersMutex_);
    const int64_t now = nowNs();
    for (const auto& sp : streams_) {
        StreamHealth h;
        h.imageId = sp->imageId;
        h.name = sp->name;
        h.frames = sp->frames.load(std::memory_order_relaxed);
        h.validFrames = sp->validFrames.load(std::memory_order_relaxed);
        h.lastValidNs = sp->lastValidNs.load(std::memory_order_relaxed);
        h.live = sp->live.load(std::memory_order_relaxed);
        h.content = frameContentName(static_cast<FrameContent>(sp->contentKind.load(std::memory_order_relaxed)));
        h.frozen = sp->frozen.load(std::memory_order_relaxed);
        h.frozenFrames = sp->frozenFrames.load(std::memory_order_relaxed);
        h.open = started_ && sp->source == SourceKind::Usb ? sp->usb->stats().streaming.load(std::memory_order_relaxed)
                : (started_ && sp->source == SourceKind::RealsenseColor ? sp->rs->stats().streaming.load(std::memory_order_relaxed)
                : (started_ && sp->source == SourceKind::RealsenseDepth ? sp->rs->stats().streaming.load(std::memory_order_relaxed)
                : false));
        // Valid FPS since first valid frame; health requires recent valid frames at >= minFps.
        const int64_t first = sp->firstValidNs.load(std::memory_order_relaxed);
        if (h.validFrames > 0 && first > 0) {
            const double seconds = static_cast<double>(std::max<int64_t>(1, now - first)) / 1e9;
            h.validFps = static_cast<double>(h.validFrames) / seconds;
        }
        if (h.lastValidNs == 0) {
            h.reason = (h.frames > 0)
                           ? "only black/placeholder frames sent (no valid image frame since start)"
                           : "no valid frame since start";
        } else if (h.frozen) {
            h.reason = "frozen frame (content and source sequence/timestamp did not advance)";
        } else if (now - h.lastValidNs > windowNs) {
            h.reason = "last valid frame is older than the health window";
        } else if (h.validFps < static_cast<double>(minFps)) {
            h.reason = "valid frame rate below minimum";
        } else {
            h.ok = true;
            h.reason = "ok";
        }
        if (!h.ok && h.open && h.frames == 0) h.reason = "stream started but no frame was sent";
        out.push_back(std::move(h));
    }
    return out;
}

void StreamServer::printStatsIfDue() {
    const int64_t statsNs = static_cast<int64_t>(cfg_.statsIntervalSec) * kSecondNs;
    if (statsNs <= 0) return;
    const int64_t now = nowNs();
    if (lastStatsNs_ == 0) {
        lastStatsNs_ = now;
        return;
    }
    if (now - lastStatsNs_ < statsNs) return;
    printStats((now - lastStatsNs_) / 1e9);
    lastStatsNs_ = now;
}

void StreamServer::printStats(double seconds) {
    if (seconds <= 0) return;

    char buf[512];
    // Append formatted text without overflowing buf.
    auto append = [&buf](int& n, const char* fmt, ...) {
        if (n < 0 || n >= static_cast<int>(sizeof(buf))) return;
        va_list ap;
        va_start(ap, fmt);
        const int m = vsnprintf(buf + n, sizeof(buf) - static_cast<size_t>(n), fmt, ap);
        va_end(ap);
        if (m > 0) n = std::min(n + m, static_cast<int>(sizeof(buf)) - 1);
    };

    for (auto& sp : streams_) {
        Stream& s = *sp;
        const uint64_t frames = s.frames.load(std::memory_order_relaxed);
        const uint64_t bytes = s.bytes.load(std::memory_order_relaxed);
        const uint64_t failures = s.sendFailures.load(std::memory_order_relaxed);
        const uint64_t encodes = s.encodes.load(std::memory_order_relaxed);
        const uint64_t encodeNs = s.encodeNs.load(std::memory_order_relaxed);

        // Counters are cumulative; compute deltas since last print.
        const uint64_t dFrames = frames - s.statFrames;
        const uint64_t dBytes = bytes - s.statBytes;
        const uint64_t dFailures = failures - s.statFailures;
        const uint64_t dEncodes = encodes - s.statEncodes;
        const uint64_t dEncodeNs = encodeNs - s.statEncodeNs;
        s.statFrames = frames;
        s.statBytes = bytes;
        s.statFailures = failures;
        s.statEncodes = encodes;
        s.statEncodeNs = encodeNs;

        int n = 0;
        const char* statusTag = s.live.load(std::memory_order_relaxed)
                                    ? "LIVE"
                                    : (s.frames.load(std::memory_order_relaxed) > 0 &&
                                               s.validFrames.load(std::memory_order_relaxed) == 0
                                           ? "BLACK_PLACEHOLDER"
                                           : "BLACK");
        append(n, "0x%02x %-10s [%s] %s %dx%d: out %.1f fps, %.1f KB/frame, %.1f Mbit/s",
               s.imageId, s.name.c_str(), s.device.c_str(),
               s.kind == StreamKind::Jpeg ? "JPEG" : "Z16 ", s.width, s.height, dFrames / seconds,
               dFrames ? dBytes / 1024.0 / dFrames : 0.0, dBytes * 8.0 / 1e6 / seconds);
        if (dEncodes) append(n, ", encode %.2f ms", dEncodeNs / 1e6 / dEncodes);
        if (dFailures) append(n, ", %llu send failure(s)", static_cast<unsigned long long>(dFailures));
        append(n, ", %s", statusTag);

        // Print camera stats per USB stream, and once on the color stream for RealSense.
        if (s.source == SourceKind::Usb || s.source == SourceKind::RealsenseColor) {
            const CameraStats& cs = (s.source == SourceKind::Usb) ? s.usb->stats() : s.rs->stats();
            auto& prev = s.camSnap;
            const uint64_t captured = cs.captured.load(std::memory_order_relaxed);
            const uint64_t decoded = cs.decoded.load(std::memory_order_relaxed);
            const uint64_t decodeFailed = cs.decodeFailed.load(std::memory_order_relaxed);
            const uint64_t decodeNs = cs.decodeNs.load(std::memory_order_relaxed);
            const uint64_t reconnects = cs.reconnects.load(std::memory_order_relaxed);
            const uint64_t dDecoded = decoded - prev.decoded;
            const uint64_t dFailed = decodeFailed - prev.decodeFailed;

            append(n, " | cap %.1f dec %.1f fps", (captured - prev.captured) / seconds, dDecoded / seconds);
            if (s.source == SourceKind::Usb) {
                append(n, " %.2f ms", dDecoded ? (decodeNs - prev.decodeNs) / 1e6 / dDecoded : 0.0);
            }
            if (dFailed) append(n, " bad %llu", static_cast<unsigned long long>(dFailed));
            if (reconnects) append(n, " lost %llux", static_cast<unsigned long long>(reconnects));

            prev.captured = captured;
            prev.decoded = decoded;
            prev.decodeFailed = decodeFailed;
            prev.decodeNs = decodeNs;
            prev.reconnects = reconnects;
        }

        const uint64_t validFramesNow = s.validFrames.load(std::memory_order_relaxed);
        const uint64_t dValid = validFramesNow - s.statValidFrames;
        s.statValidFrames = validFramesNow;
        append(n, ", valid %.1f fps", dValid / seconds);
        NXIS_LOGI("%s", buf);
    }
}

}  // namespace nxis
