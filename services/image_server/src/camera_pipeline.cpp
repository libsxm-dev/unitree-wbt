#include "camera_pipeline.h"

#include <algorithm>
#include <cstdio>
#include <utility>

#include "mjpeg_codec.h"
#include "v4l2_capture.h"

namespace nxis {

namespace {

// Accept frames with non-benign warnings after this many consecutive occurrences (stream quirk).
constexpr int kWarnDropLimit = 30;
// Minimum interval between repeated log messages.
constexpr int64_t kLogIntervalNs = 5LL * 1000000000LL;
constexpr int64_t kOpenLogIntervalNs = 30LL * 1000000000LL;

constexpr int64_t msToNs(int ms) { return static_cast<int64_t>(ms) * 1000000LL; }

// For libjpeg "Corrupt JPEG data: N extraneous bytes before marker 0xd9", detect harmless
// padding added before EOI (common on UVC cameras) by checking for N identical bytes before EOI.
bool isHarmlessPadding(const std::string& warning, const std::vector<uint8_t>& jpeg) {
    const size_t pos = warning.find("extraneous bytes before marker 0xd9");
    if (pos == std::string::npos) return false;
    unsigned n = 0;
    if (std::sscanf(warning.c_str(), "Corrupt JPEG data: %u extraneous bytes", &n) != 1 || n == 0) return false;

    // Search backward for the last EOI marker (FF D9).
    size_t eoi = std::string::npos;
    for (size_t i = jpeg.size(); i >= 2; --i) {
        if (jpeg[i - 2] == 0xFF && jpeg[i - 1] == 0xD9) {
            eoi = i - 2;
            break;
        }
    }
    if (eoi == std::string::npos || eoi < n) return false;
    const uint8_t pad = jpeg[eoi - 1];
    for (size_t i = 1; i <= n; ++i) {
        if (jpeg[eoi - i] != pad) return false;
    }
    return true;
}

}  // namespace

CameraPipeline::CameraPipeline(const CameraConfig& cfg, const CameraTuning& tuning, int outSubsamp, bool allowPassthrough)
    : cfg_(cfg), tuning_(tuning), outSubsamp_(outSubsamp), allowPassthrough_(allowPassthrough) {}

CameraPipeline::~CameraPipeline() { stop(); }

CameraPipeline::OpenFailure CameraPipeline::lastOpenFailure() const {
    std::lock_guard<std::mutex> lk(openFailureMutex_);
    return openFailure_;
}

bool CameraPipeline::start(std::string& err) {
    if (started_) return true;
    if (!front_.allocate(cfg_.width, cfg_.height, outSubsamp_)) {
        err = "camera '" + cfg_.name + "': unsupported frame geometry " + std::to_string(cfg_.width) + "x" +
              std::to_string(cfg_.height) + " for chroma subsampling " + subsampName(outSubsamp_);
        return false;
    }
    stop_.store(false);
    try {
        decodeThread_ = std::thread(&CameraPipeline::decodeLoop, this);
        captureThread_ = std::thread(&CameraPipeline::captureLoop, this);
    } catch (const std::exception& e) {
        err = std::string("failed to start threads: ") + e.what();
        started_ = true;  // Ensure stop() joins any already-started thread.
        stop();
        return false;
    }
    started_ = true;
    return true;
}

void CameraPipeline::requestStop() {
    {
        std::lock_guard<MonoCondMutex> lk(stopCm_);
        stop_.store(true);
        stopCm_.notifyAll();
    }
    {
        // Notify after locking so the decode thread cannot miss the wakeup.
        std::lock_guard<std::mutex> lk(mailMutex_);
    }
    mailCv_.notify_all();
    // Wake output threads blocked in waitForFrame() so they re-check stop_.
    event_.publish();
}

void CameraPipeline::stop() {
    if (!started_) return;
    requestStop();
    if (captureThread_.joinable()) captureThread_.join();
    if (decodeThread_.joinable()) decodeThread_.join();
    started_ = false;
}

uint64_t CameraPipeline::beginSession() {
    std::lock_guard<std::mutex> lk(slotMutex_);
    haveFrame_ = false;
    return ++session_;
}

void CameraPipeline::endSession() {
    // Bump session so in-flight decoded frames are dropped; clear haveFrame_ to switch to black immediately.
    std::lock_guard<std::mutex> lk(slotMutex_);
    haveFrame_ = false;
    ++session_;
}

void CameraPipeline::sleepInterruptible(int ms) {
    const int64_t deadline = nowNs() + msToNs(ms);
    std::lock_guard<MonoCondMutex> lk(stopCm_);
    while (!stop_.load() && nowNs() < deadline) stopCm_.waitUntil(deadline);
}

// ----------------------------------------------------------------------------
// Capture thread
// ----------------------------------------------------------------------------
void CameraPipeline::captureLoop() {
    setCurrentThreadName("cap_" + cfg_.name);
    const char* name = cfg_.name.c_str();

    V4l2Capture::Config vc;
    vc.device = cfg_.device;
    vc.width = cfg_.width;
    vc.height = cfg_.height;
    vc.fps = cfg_.fps;

    V4l2Capture cap;
    Packet pkt;
    std::string lastOpenErr;
    int64_t lastOpenLogNs = 0;

    // Retry backoff: retry immediately-failing opens (missing/busy node) at the base interval;
    // double the delay on slow opens or short-lived sessions to avoid hammering the camera.
    const int baseRetryMs = std::max(1, tuning_.retryIntervalMs);
    const int maxRetryMs = std::max(baseRetryMs, tuning_.maxRetryIntervalMs);
    int backoffMs = baseRetryMs;
    auto growBackoff = [&]() { backoffMs = std::min(backoffMs * 2, maxRetryMs); };

    while (!stop_.load()) {
        std::string err;
        const int64_t openStartNs = nowNs();
        if (!cap.open(vc, err)) {
            // Keep black placeholder and retry; suppress duplicate error logs.
            const V4l2Capture::OpenErrorClass cls = cap.lastErrorClass();
            {
                std::lock_guard<std::mutex> lk(openFailureMutex_);
                openFailure_.cls = cls;
                openFailure_.message = err;
            }
            const int64_t now = nowNs();
            int waitMs = baseRetryMs;
            if (now - openStartNs > msToNs(1000)) {
                growBackoff();
                waitMs = backoffMs;
            }
            if (err != lastOpenErr || now - lastOpenLogNs > kOpenLogIntervalNs) {
                NXIS_LOGW("[%s] device=%s OPEN_FAILED class=%s (%s); black placeholder active, retrying in %d ms",
                          name, cfg_.device.c_str(), V4l2Capture::errorClassName(cls), err.c_str(), waitMs);
                lastOpenErr = err;
                lastOpenLogNs = now;
            }
            sleepInterruptible(waitMs);
            continue;
        }
        lastOpenErr.clear();
        {
            std::lock_guard<std::mutex> lk(openFailureMutex_);
            openFailure_ = OpenFailure();
        }

        const uint64_t session = beginSession();
        stats_.streaming.store(true);
        NXIS_LOGI("[%s] device=%s OPEN_OK: MJPEG %dx%d @ %.3g fps (requested %dx%d @ %d fps)",
                  name, cfg_.device.c_str(),
                  cap.width(), cap.height(), cap.fps(), cfg_.width, cfg_.height, cfg_.fps);
        if (cap.width() != cfg_.width || cap.height() != cfg_.height) {
            NXIS_LOGW("[%s] driver selected %dx%d instead of %dx%d; frames will be center-cropped/padded", name,
                      cap.width(), cap.height(), cfg_.width, cfg_.height);
        }

        const int64_t startNs = nowNs();
        int64_t lastFrameNs = startNs;
        int64_t firstFrameNs = 0;
        std::string reason;

        while (!stop_.load()) {
            const V4l2Capture::GrabResult r = cap.grab(pkt.data, 100, err);
            const int64_t now = nowNs();

            if (r == V4l2Capture::GrabResult::Frame) {
                if (firstFrameNs == 0) {
                    firstFrameNs = now;
                    NXIS_LOGI("[%s] video stream is live (first frame after %.0f ms)", name, (now - startNs) / 1e6);
                }
                lastFrameNs = now;
                pkt.captureNs = now;
                pkt.session = session;
                stats_.captured.fetch_add(1, std::memory_order_relaxed);
                {
                    // Keep only the latest frame in the mailbox; overwrite older unprocessed frames.
                    std::lock_guard<std::mutex> lk(mailMutex_);
                    std::swap(pending_, pkt);
                    if (hasPending_) stats_.overwritten.fetch_add(1, std::memory_order_relaxed);
                    hasPending_ = true;
                }
                mailCv_.notify_one();
            } else if (r == V4l2Capture::GrabResult::Error) {
                reason = err;
                break;
            } else {
                // Timeout or bad frame: check if the stream has stalled.
                const int limitMs = firstFrameNs ? tuning_.frameTimeoutMs : tuning_.firstFrameTimeoutMs;
                if (now - lastFrameNs > msToNs(limitMs)) {
                    reason = "no frame received for " + std::to_string((now - lastFrameNs) / 1000000) + " ms";
                    break;
                }
            }
            stats_.corruptBuffers.store(cap.corruptBuffers(), std::memory_order_relaxed);

            // Reopen if frames keep arriving without decoding (e.g., corrupted stream from low power).
            if (firstFrameNs) {
                const int64_t lastOk = std::max(lastDecodeOkNs_.load(std::memory_order_relaxed), firstFrameNs);
                if (now - lastOk > msToNs(tuning_.decodeFailTimeoutMs)) {
                    reason = "frames could not be decoded for " + std::to_string((now - lastOk) / 1000000) + " ms";
                    break;
                }
            }
        }

        endSession();
        stats_.streaming.store(false);
        cap.close();

        if (!stop_.load()) {
            stats_.reconnects.fetch_add(1, std::memory_order_relaxed);
            // Reset backoff after a healthy session; otherwise grow it.
            const bool healthy = firstFrameNs != 0 && lastDecodeOkNs_.load(std::memory_order_relaxed) - firstFrameNs >=
                                                          msToNs(tuning_.healthySessionMs);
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

// ----------------------------------------------------------------------------
// Decode thread
// ----------------------------------------------------------------------------
void CameraPipeline::decodeLoop() {
    setCurrentThreadName("dec_" + cfg_.name);
    const char* name = cfg_.name.c_str();

    MjpegDecoder decoder;
    YuvFrame back;
    back.allocate(cfg_.width, cfg_.height, outSubsamp_);
    Packet pkt;

    int warnDropStreak = 0;       // Consecutive frames dropped due to warnings
    uint64_t streakSession = 0;   // Capture session where the current warning streak started
    int cleanStreak = 0;          // Consecutive clean frames while acceptWarnings is active
    bool acceptWarnings = false;
    int64_t lastFailLogNs = 0;
    uint64_t failsSinceLog = 0;
    int fmtW = 0, fmtH = 0, fmtSub = -2;
    bool fmtFast = false;

    for (;;) {
        {
            std::unique_lock<std::mutex> lk(mailMutex_);
            mailCv_.wait(lk, [&] { return stop_.load() || hasPending_; });
            if (stop_.load()) break;
            std::swap(pkt, pending_);
            hasPending_ = false;
        }

        const int64_t t0 = nowNs();
        const MjpegDecoder::Result res = decoder.decode(pkt.data.data(), pkt.data.size(), back);
        const int64_t t1 = nowNs();

        // Drop frames with libjpeg warnings by default (usually USB corruption), except:
        // 1. Harmless padding bytes before EOI (common on UVC cameras).
        // 2. If kWarnDropLimit consecutive frames warn even after reopening the camera, accept them
        //    as a stream quirk until kWarnDropLimit consecutive clean frames arrive.
        bool publish = false;
        const bool clean = res == MjpegDecoder::Result::Ok ||
                           (res == MjpegDecoder::Result::OkWithWarning &&
                            isHarmlessPadding(decoder.lastMessage(), pkt.data));
        // Pass through intact JPEGs directly; fall back to YUV encoding on warnings or size mismatch.
        const bool passthrough = allowPassthrough_ && res == MjpegDecoder::Result::Ok &&
                                 decoder.srcWidth() == cfg_.width && decoder.srcHeight() == cfg_.height;
        if (clean) {
            publish = true;
            warnDropStreak = 0;
            if (acceptWarnings && ++cleanStreak >= kWarnDropLimit) {
                acceptWarnings = false;
                cleanStreak = 0;
            }
        } else if (res == MjpegDecoder::Result::OkWithWarning) {
            cleanStreak = 0;
            if (acceptWarnings) {
                publish = true;
            } else {
                // Dropped frames do not update lastDecodeOkNs_, so captureLoop reopens after decodeFailTimeoutMs.
                if (warnDropStreak == 0) streakSession = pkt.session;
                if (++warnDropStreak >= kWarnDropLimit && pkt.session != streakSession) {
                    acceptWarnings = true;
                    publish = true;
                    NXIS_LOGW("[%s] every frame still decodes with a warning after re-opening the camera (\"%s\"); "
                              "accepting such frames",
                              name, decoder.lastMessage().c_str());
                }
            }
        }

        if (!publish) {
            stats_.decodeFailed.fetch_add(1, std::memory_order_relaxed);
            ++failsSinceLog;
            if (t1 - lastFailLogNs > kLogIntervalNs) {
                NXIS_LOGW("[%s] dropped %llu undecodable frame(s), last error: %s (frame size %zu bytes)", name,
                          static_cast<unsigned long long>(failsSinceLog), decoder.lastMessage().c_str(),
                          pkt.data.size());
                lastFailLogNs = t1;
                failsSinceLog = 0;
            }
            continue;
        }

        // Log stream format on first frame or format change.
        if (decoder.srcWidth() != fmtW || decoder.srcHeight() != fmtH || decoder.srcSubsamp() != fmtSub ||
            decoder.usedFastPath() != fmtFast) {
            fmtW = decoder.srcWidth();
            fmtH = decoder.srcHeight();
            fmtSub = decoder.srcSubsamp();
            fmtFast = decoder.usedFastPath();
            if (fmtFast) {
                NXIS_LOGI("[%s] stream format: %dx%d JPEG %s, direct YUV decode", name, fmtW, fmtH,
                          subsampName(fmtSub));
            } else {
                NXIS_LOGW("[%s] stream format: %dx%d JPEG %s differs from the expected %dx%d; using the slower RGB "
                          "conversion path (center crop/pad)",
                          name, fmtW, fmtH, subsampName(fmtSub), cfg_.width, cfg_.height);
            }
        }

        lastDecodeOkNs_.store(t1, std::memory_order_relaxed);
        stats_.decodeNs.fetch_add(static_cast<uint64_t>(t1 - t0), std::memory_order_relaxed);

        {
            std::lock_guard<std::mutex> lk(slotMutex_);
            if (pkt.session != session_) continue;  // Session already ended (device disconnected); drop frame.
            std::swap(front_, back);
            if (passthrough) frontJpeg_.swap(pkt.data);
            else frontJpeg_.clear();
            ++frontSeq_;
            frontCaptureNs_ = pkt.captureNs;
            haveFrame_ = true;
        }
        stats_.decoded.fetch_add(1, std::memory_order_relaxed);
        event_.publish();
    }
}

}  // namespace nxis
