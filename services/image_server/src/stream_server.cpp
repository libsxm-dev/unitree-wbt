#include "stream_server.h"

#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>
#include <thread>

#ifdef NXIS_HAVE_ZSTD
#include <zstd.h>
#endif

#include "common.h"

namespace nxis {

namespace {

constexpr int64_t kSecondNs = 1000000000LL;
// Offline placeholder cadence: depth zeros are ~600 KB so send at 1 Hz; JPEG black frames use output cadence.
constexpr int64_t kDepthOfflinePeriodNs = kSecondNs;

// Read-only symlink target inspection (never writes udev rules or invokes udevadm).
std::string resolveDeviceSymlink(const std::string& path) {
    char buf[PATH_MAX];
    const ssize_t n = ::readlink(path.c_str(), buf, sizeof(buf) - 1);
    if (n <= 0) return {};
    buf[n] = '\0';
    std::string target(buf);
    if (!target.empty() && target[0] != '/') {
        const std::filesystem::path parent = std::filesystem::path(path).parent_path();
        target = (parent / target).lexically_normal().string();
    }
    return target;
}

bool isCharDeviceReady(const std::string& path) {
    struct stat st{};
    return ::stat(path.c_str(), &st) == 0 && S_ISCHR(st.st_mode);
}

// Wait briefly for a /dev/cam_* symlink to resolve to an active character device during USB re-enumeration.
bool waitForDeviceReady(const std::string& device, int timeoutMs) {
    const int64_t deadline = nowNs() + static_cast<int64_t>(timeoutMs) * 1000000LL;
    while (true) {
        if (isCharDeviceReady(device)) return true;
        if (nowNs() >= deadline) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
}

}  // namespace

StreamServer::StreamServer(const AppConfig& cfg, PicoServer* pico)
    : cfg_(cfg), pico_(pico) {}

StreamServer::~StreamServer() { stop(); }

void StreamServer::addUsbStream(const CameraSettings& cam, const char* name, ImageId id) {
    if (cam.device.rfind("/dev/cam_", 0) == 0) {
        if (!waitForDeviceReady(cam.device, 1500)) {
            NXIS_LOGW("[%s] device symlink %s not ready yet; capture thread will keep retrying",
                      name, cam.device.c_str());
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

void StreamServer::packStereoLeftRgb(const uint8_t* src, int srcWidth, int srcHeight, uint8_t* dst) {
    constexpr size_t kChannels = 3;
    constexpr size_t kHalfRowBytes = static_cast<size_t>(kStereoPadHalfWidth) * kChannels;
    constexpr size_t kFullRowBytes = static_cast<size_t>(kStereoPadWidth) * kChannels;
    // Clear the full 1280x480 frame so the right half is strictly black.
    std::memset(dst, 0, kFullRowBytes * static_cast<size_t>(kStereoPadHeight));
    if (!src || srcWidth <= 0 || srcHeight <= 0) {
        return;
    }
    if (srcWidth == kStereoPadHalfWidth && srcHeight == kStereoPadHeight) {
        for (int y = 0; y < kStereoPadHeight; ++y) {
            std::memcpy(dst + static_cast<size_t>(y) * kFullRowBytes,
                        src + static_cast<size_t>(y) * kHalfRowBytes, kHalfRowBytes);
        }
        return;
    }
    // Nearest-neighbor resize into the left 640x480 half when source size differs.
    for (int y = 0; y < kStereoPadHeight; ++y) {
        const int sy = (y * srcHeight) / kStereoPadHeight;
        uint8_t* dstRow = dst + static_cast<size_t>(y) * kFullRowBytes;
        const uint8_t* srcRow = src + static_cast<size_t>(sy) * static_cast<size_t>(srcWidth) * kChannels;
        for (int x = 0; x < kStereoPadHalfWidth; ++x) {
            const int sx = (x * srcWidth) / kStereoPadHalfWidth;
            const uint8_t* sp = srcRow + static_cast<size_t>(sx) * kChannels;
            uint8_t* dp = dstRow + static_cast<size_t>(x) * kChannels;
            dp[0] = sp[0];
            dp[1] = sp[1];
            dp[2] = sp[2];
        }
    }
}

void StreamServer::addRealsenseStreams(const CameraSettings& cam, const char* name, ImageId rgbId,
                                       ImageId depthId, bool enableDepth, bool stereoPadRgb) {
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
    rgb->stereoPad = stereoPadRgb;
    streams_.push_back(std::move(rgb));

    if (enableDepth) {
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
}

void StreamServer::initStreamRate(Stream& s) {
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

    const bool headD435i = cfg_.headEnabled && cfg_.head.type == "realsense";
    if (cfg_.headEnabled) {
        if (headD435i) {
            // Map D435i onto upstream-compatible ImageIds without altering the dataset format:
            //   RGB   -> HeadStereo (0x01, 1280x480 with left=D435i 640x480, right=black -> color_0/color_1)
            //   Depth -> RightDepth (0x05 -> depth_1, reserved for head depth in D435i mode)
            addRealsenseStreams(cfg_.head, "head", ImageId::HeadStereo, ImageId::RightDepth,
                                /*enableDepth=*/true, /*stereoPadRgb=*/true);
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
            if (headD435i) {
                NXIS_LOGW("[right] D435i mode reserves depth_1 (0x05) for head depth; "
                          "disabling right-wrist depth stream to avoid ImageId conflict");
            }
            addRealsenseStreams(cfg_.right, "right", ImageId::RightRgb, ImageId::RightDepth,
                                /*enableDepth=*/!headD435i);
        } else {
            addUsbStream(cfg_.right, "right", ImageId::RightRgb);
        }
    }
    if (streams_.empty() && usbCameras_.empty() && rsCameras_.empty()) {
        NXIS_LOGI("no camera streams enabled (head_mode=none, wrist_mode=none)");
    }

    for (size_t i = 0; i < streams_.size(); ++i) {
        for (size_t j = i + 1; j < streams_.size(); ++j) {
            if (streams_[i]->imageId == streams_[j]->imageId) {
                err = "duplicate ImageId 0x" + std::to_string(streams_[i]->imageId) +
                      " assigned to multiple streams";
                return false;
            }
        }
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
                if (s.stereoPad) {
                    s.stereoRgb.assign(static_cast<size_t>(kStereoPadWidth) * kStereoPadHeight * 3, 0);
                }
                break;
            case SourceKind::RealsenseDepth:
                s.depth.assign(static_cast<size_t>(s.width) * s.height * 2, 0);
                break;
        }
        if (s.kind == StreamKind::Jpeg) s.encoder.setQuality(cfg_.jpegQuality);

        s.sender.reset(new UdpSender());
        if (!s.sender->open(cfg_.targets, cfg_.port, cfg_.targetsOnLinkOnly, err)) {
            err = "stream '" + s.name + "': " + err;
            return false;
        }

        std::string format;
        if (s.kind == StreamKind::DepthZ16) {
#ifdef NXIS_HAVE_ZSTD
            format = cfg_.depthZstdLevel ? "Z16 (Zstd level " + std::to_string(cfg_.depthZstdLevel) + ")" : "raw Z16";
#else
            format = "raw Z16 (built without Zstd)";
#endif
        } else {
            format = "JPEG (quality " + std::to_string(cfg_.jpegQuality) + ", 4:2:0)";
            if (s.source == SourceKind::Usb && s.imageId == static_cast<uint8_t>(ImageId::HeadStereo)) {
                format = "MJPEG passthrough, fallback " + format;
            }
        }
        const int outWidth = s.stereoPad ? kStereoPadWidth : s.width;
        const int outHeight = s.stereoPad ? kStereoPadHeight : s.height;
        if (s.source == SourceKind::Usb) {
            const std::string resolved = resolveDeviceSymlink(s.device);
            NXIS_LOGI("stream 0x%02x %-10s USB device=%s%s %s %dx%d, target %.3g fps, UDP -> %s",
                      s.imageId, s.name.c_str(), s.device.c_str(),
                      resolved.empty() ? "" : (" (->" + resolved + ")").c_str(),
                      format.c_str(), outWidth, outHeight, s.outFps, s.sender->describeTargets().c_str());
        } else {
            NXIS_LOGI("stream 0x%02x %-10s RS serial=%s %s %dx%d, target %.3g fps, UDP -> %s",
                      s.imageId, s.name.c_str(), s.device.c_str(),
                      format.c_str(), outWidth, outHeight, s.outFps, s.sender->describeTargets().c_str());
        }
    }

    started_ = true;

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
    streams_.clear();
    usbCameras_.clear();
    rsCameras_.clear();
    started_ = false;
}

void StreamServer::run(const volatile std::sig_atomic_t* stopFlag) {
    if (!started_) return;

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

FetchResult StreamServer::fetchFrame(Stream& s, uint64_t& seenSeq, int64_t nowNsValue, int64_t staleNs) {
    switch (s.source) {
        case SourceKind::Usb:
            return s.usb->fetch(seenSeq, nowNsValue, staleNs,
                                [&s](const YuvFrame& yuv, const std::vector<uint8_t>& jpeg) {
                                    s.mjpeg = jpeg;
                                    if (s.mjpeg.empty()) s.yuv = yuv;
                                });
        case SourceKind::RealsenseColor:
            return s.rs->fetchColor(seenSeq, nowNsValue, staleNs, s.rgb);
        case SourceKind::RealsenseDepth:
            return s.rs->fetchDepth(seenSeq, nowNsValue, staleNs, s.depth);
    }
    return FetchResult::Black;
}

bool StreamServer::encodeFrame(Stream& s, const uint8_t*& jpeg, size_t& jpegSize, std::string& err) {
    if (s.source == SourceKind::Usb) return s.encoder.encode(s.yuv, jpeg, jpegSize, err);
    if (s.stereoPad) {
        packStereoLeftRgb(s.rgb.data(), s.width, s.height, s.stereoRgb.data());
        return s.encoder.encodeRgb(s.stereoRgb.data(), kStereoPadWidth, kStereoPadHeight,
                                   jpeg, jpegSize, err);
    }
    return s.encoder.encodeRgb(s.rgb.data(), s.width, s.height, jpeg, jpegSize, err);
}

void StreamServer::runStream(Stream& s) {
    setCurrentThreadName("out_" + s.name);
    const char* name = s.name.c_str();

    const int64_t periodNs = static_cast<int64_t>(std::llround(kSecondNs / s.outFps));
    const int64_t offlineNs = (s.kind == StreamKind::DepthZ16) ? kDepthOfflinePeriodNs : periodNs;
    const int64_t staleNs = static_cast<int64_t>(cfg_.staleMs) * 1000000LL;

    bool live = false;
    bool black = false;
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
#ifdef NXIS_HAVE_ZSTD
        std::unique_ptr<ZSTD_CCtx, decltype(&ZSTD_freeCCtx)> zstd(nullptr, ZSTD_freeCCtx);
        std::vector<uint8_t> compressed;
        if (s.kind == StreamKind::DepthZ16 && cfg_.depthZstdLevel) {
            zstd.reset(ZSTD_createCCtx());
            if (zstd) compressed.resize(ZSTD_compressBound(s.depth.size()));
            else NXIS_LOGW("[%s] cannot initialize Zstd, sending raw Z16", name);
        }
#else
        if (s.kind == StreamKind::DepthZ16 && cfg_.depthZstdLevel) {
            NXIS_LOGW("[%s] built without Zstd support; sending raw Z16", name);
        }
#endif
        while (!stop_.load()) {
            const int64_t deadline = lastSendNs + (live ? periodNs * 2 : offlineNs);
            seenEvents = waitForFrames(s, seenEvents, deadline);
            if (stop_.load()) break;

            const int64_t now = nowNs();
            if (live) {
                lastSendNs = now;
            } else {
                lastSendNs += offlineNs;
                if (lastSendNs > now || now - lastSendNs > offlineNs) lastSendNs = now;
            }

            const FetchResult r = fetchFrame(s, seenSeq, now, staleNs);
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
            s.live.store(live, std::memory_order_relaxed);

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
#ifdef NXIS_HAVE_ZSTD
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
#endif
            }

            if (!s.sender->sendFrame(s.imageId, frameId, payload, payloadSize, encoding)) {
                s.sendFailures.fetch_add(1, std::memory_order_relaxed);
            }
            if (pico_ && s.kind == StreamKind::Jpeg && payload && payloadSize > 0 &&
                s.imageId == static_cast<uint8_t>(ImageId::HeadStereo)) {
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

void StreamServer::printStats(double seconds) {
    if (seconds <= 0) return;

    char buf[512];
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
        const int outWidth = s.stereoPad ? kStereoPadWidth : s.width;
        const int outHeight = s.stereoPad ? kStereoPadHeight : s.height;
        const char* statusTag = s.live.load(std::memory_order_relaxed) ? "LIVE" : "OFFLINE";
        append(n, "0x%02x %-10s [%s] %s %dx%d: out %.1f fps, %.1f KB/frame, %.1f Mbit/s",
               s.imageId, s.name.c_str(), s.device.c_str(),
               s.kind == StreamKind::Jpeg ? "JPEG" : "Z16 ", outWidth, outHeight, dFrames / seconds,
               dFrames ? dBytes / 1024.0 / dFrames : 0.0, dBytes * 8.0 / 1e6 / seconds);
        if (dEncodes) append(n, ", encode %.2f ms", dEncodeNs / 1e6 / dEncodes);
        if (dFailures) append(n, ", %llu send failure(s)", static_cast<unsigned long long>(dFailures));
        append(n, ", %s", statusTag);
        if (s.source == SourceKind::Usb && s.usb) {
            // Name why an offline USB channel cannot be opened (missing / busy / permission / not a
            // capture node / other) instead of only reporting OFFLINE.
            const CameraPipeline::OpenFailure failure = s.usb->lastOpenFailure();
            if (failure.cls != V4l2Capture::OpenErrorClass::None) {
                append(n, ", open=%s", V4l2Capture::errorClassName(failure.cls));
            }
        }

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
        }
        NXIS_LOGI("%s", buf);
    }
}

}  // namespace nxis
