// Single USB camera pipeline: independent capture (V4L2+MMAP) and decode (libjpeg-turbo) threads.
//
//   capture --(latest-only MJPEG mailbox)--> decode --(latest YUV frame)--> output thread
//
// On disconnect (power droop, loose cable, unplug, stalled stream), the capture thread invalidates
// the current frame (outputs send black frames) and retries opening until recovered.
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "camera_types.h"
#include "common.h"
#include "v4l2_capture.h"
#include "yuv_frame.h"

namespace nxis {

class CameraPipeline {
public:
    using FetchResult = ::nxis::FetchResult;

    // outSubsamp: output chroma subsampling (TJSAMP_*).
    CameraPipeline(const CameraConfig& cfg, const CameraTuning& tuning, int outSubsamp, bool allowPassthrough);
    ~CameraPipeline();
    CameraPipeline(const CameraPipeline&) = delete;
    CameraPipeline& operator=(const CameraPipeline&) = delete;

    bool start(std::string& err);
    // Signal both threads to exit without waiting; wakes waitForFrame().
    // Call requestStop() on all cameras before stop() to tear down in parallel.
    void requestStop();
    // Signal exit and join threads. A hung camera firmware may block driver ioctls up to ~5 s.
    void stop();

    const CameraConfig& config() const { return cfg_; }
    const CameraStats& stats() const { return stats_; }

    // Why the most recent open attempt failed (cls is None after a successful open). Lets status
    // output distinguish "device missing / busy / permission denied / not a capture node / other".
    struct OpenFailure {
        V4l2Capture::OpenErrorClass cls = V4l2Capture::OpenErrorClass::None;
        std::string message;
    };
    OpenFailure lastOpenFailure() const;

    // Fetch the latest frame for the output thread:
    //  seenSeq  Caller's last fetched seq (initial 0); updated on Updated.
    //  staleNs  Frames older than this return Black.
    //  copy     Invoked once under lock on Updated with YUV and optional raw MJPEG.
    template <typename CopyFn>
    FetchResult fetch(uint64_t& seenSeq, int64_t nowNsValue, int64_t staleNs, CopyFn&& copy) {
        std::lock_guard<std::mutex> lk(slotMutex_);
        if (!haveFrame_ || nowNsValue - frontCaptureNs_ > staleNs) {
            return FetchResult::Black;
        }
        if (frontSeq_ == seenSeq) {
            return FetchResult::Unchanged;
        }
        copy(static_cast<const YuvFrame&>(front_), static_cast<const std::vector<uint8_t>&>(frontJpeg_));
        seenSeq = frontSeq_;
        return FetchResult::Updated;
    }

    // Wait until need frames are published past base, or until deadlineNs (nowNs() clock).
    // Returns the current published frame count (including on timeout).
    uint64_t waitForFrame(uint64_t base, uint64_t need, int64_t deadlineNs) const {
        return event_.waitFor(base, need, deadlineNs);
    }

private:
    struct Packet {
        std::vector<uint8_t> data;  // Single MJPEG frame
        int64_t captureNs = 0;      // Capture timestamp
        uint64_t session = 0;       // Owning capture session
    };

    void captureLoop();
    void decodeLoop();

    uint64_t beginSession();  // Start a new capture session and return its id
    void endSession();        // End session: invalidate frame immediately
    void sleepInterruptible(int ms);

    const CameraConfig cfg_;
    const CameraTuning tuning_;
    const int outSubsamp_;
    const bool allowPassthrough_;

    std::atomic<bool> stop_{false};
    bool started_ = false;
    std::thread captureThread_;
    std::thread decodeThread_;
    MonoCondMutex stopCm_;  // Interruptible sleep for stop()
    FrameEvent event_;      // Notified on every published decoded frame

    // Capture -> decode mailbox (latest frame only).
    std::mutex mailMutex_;
    std::condition_variable mailCv_;
    Packet pending_;
    bool hasPending_ = false;

    // Decode -> output slot (latest decoded frame).
    std::mutex slotMutex_;
    YuvFrame front_;
    std::vector<uint8_t> frontJpeg_;  // Retained only when dimensions match and decode succeeds
    uint64_t frontSeq_ = 0;
    int64_t frontCaptureNs_ = 0;
    bool haveFrame_ = false;
    uint64_t session_ = 0;  // Active capture session id (guarded by slotMutex_)

    std::atomic<int64_t> lastDecodeOkNs_{0};
    mutable std::mutex openFailureMutex_;
    OpenFailure openFailure_;
    CameraStats stats_;
};

}  // namespace nxis
