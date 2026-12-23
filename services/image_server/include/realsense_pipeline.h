// Single RealSense (D405) capture pipeline: one capture thread reads color and depth via
// librealsense2 and retains only the latest frame for each output thread.
//
//   librealsense2 capture --(latest RGB8)--> color output thread (JPEG encode + send)
//                         --(latest Z16)---> depth output thread (raw/Zstd send)
//
// On open failure or disconnect, both streams invalidate immediately (outputs send black/zero
// frames) while the capture thread retries in the background.
//
// This header has no dependency on librealsense2 headers; builds without RealSense support
// (see CMakeLists.txt) can still include it, and start() returns failure.
#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "camera_types.h"
#include "common.h"
#include "frame_health.h"

namespace nxis {

// Runtime metadata for a RealSense camera: model/serial, intrinsics, depth scale, latest frame metadata.
struct RealsenseStreamInfo {
    bool valid = false;          // Camera is currently open
    std::string name;            // Log name (head/left/right)
    std::string serial;
    std::string model;           // Model name, e.g. "Intel RealSense D435i"
    double depthScale = 0.0;     // Meters per depth unit
    StreamIntrinsics color;      // Color stream intrinsics
    StreamIntrinsics depth;      // Depth stream intrinsics (differs from color when unaligned)
    FrameMeta lastColor;
    FrameMeta lastDepth;
};

struct RealsenseConfig {
    std::string name;    // Display name for logs, e.g. "wrist_left"
    std::string serial;  // Camera serial, e.g. "260322276303"
    int colorWidth = 640;
    int colorHeight = 480;
    int colorFps = 30;
    int depthWidth = 640;
    int depthHeight = 480;
    int depthFps = 30;
};

class RealsensePipeline {
public:
    using FetchResult = ::nxis::FetchResult;

    RealsensePipeline(const RealsenseConfig& cfg, const CameraTuning& tuning);
    ~RealsensePipeline();
    RealsensePipeline(const RealsensePipeline&) = delete;
    RealsensePipeline& operator=(const RealsensePipeline&) = delete;

    // Validate resolution/FPS/serial and start the capture thread.
    // An offline camera is not an error: the capture thread retries and start() returns true.
    bool start(std::string& err);
    // Signal the capture thread to exit without waiting; wakes waitForColor()/waitForDepth().
    void requestStop();
    // Signal exit and join the capture thread.
    void stop();

    const RealsenseConfig& config() const { return cfg_; }
    const CameraStats& stats() const { return stats_; }

    // Fetch the latest color frame into dst (row-major RGB8, colorWidth*colorHeight*3 bytes).
    //  seenSeq  Caller's last fetched seq (initial 0); updated on Updated.
    //  staleNs  Frames older than this return Black.
    //  meta     If non-null, populated on Updated with host/device timestamps and frame number.
    FetchResult fetchColor(uint64_t& seenSeq, int64_t nowNsValue, int64_t staleNs, std::vector<uint8_t>& dst,
                           FrameMeta* meta = nullptr, bool* black = nullptr, FrameQuality* quality = nullptr);
    // Fetch the latest depth frame into dst (row-major little-endian Z16, depthWidth*depthHeight*2 bytes).
    FetchResult fetchDepth(uint64_t& seenSeq, int64_t nowNsValue, int64_t staleNs, std::vector<uint8_t>& dst,
                           FrameMeta* meta = nullptr, bool* black = nullptr, FrameQuality* quality = nullptr);

    // Current model/serial/intrinsics/depth scale/latest frame metadata.
    RealsenseStreamInfo info() const;

    // Wait until need frames are published past base, or until deadlineNs (nowNs() clock).
    // Returns the current published frame count (including on timeout).
    uint64_t waitForColor(uint64_t base, uint64_t need, int64_t deadlineNs) const;
    uint64_t waitForDepth(uint64_t base, uint64_t need, int64_t deadlineNs) const;

private:
    // Latest frame slot.
    struct Slot {
        std::mutex mutex;
        std::vector<uint8_t> data;
        uint64_t seq = 0;
        int64_t captureNs = 0;
        bool have = false;
        bool black = true;  // Black/zero/placeholder frame flag
        FrameQuality quality;
        FrameMeta meta;
    };

    void captureLoop();
    void sleepInterruptible(int ms);
    uint64_t beginSession();  // Start a new capture session and return its id
    void endSession();        // End session: invalidate both slots immediately
    // Copy frame into slot under lock, bump seq, and notify waiters. Drops frames from stale sessions.
    void publish(Slot& slot, FrameEvent& event, const uint8_t* src, size_t bytes, const FrameMeta& meta,
                 const FrameQuality& quality, uint64_t session);
    static FetchResult fetch(Slot& slot, uint64_t& seenSeq, int64_t nowNsValue, int64_t staleNs,
                             std::vector<uint8_t>& dst, FrameMeta* meta, bool* black = nullptr,
                             FrameQuality* quality = nullptr);

    const RealsenseConfig cfg_;
    const CameraTuning tuning_;

    std::atomic<bool> stop_{false};
    bool started_ = false;
    std::thread thread_;
    MonoCondMutex stopCm_;  // Interruptible sleep for stop()

    mutable Slot color_;
    mutable Slot depth_;
    FrameEvent colorEvent_;
    FrameEvent depthEvent_;
    uint64_t session_ = 0;  // Active capture session id (guarded by color_.mutex and depth_.mutex)

    // Camera firmware info (written on open, read by info()).
    mutable std::mutex infoMutex_;
    bool infoValid_ = false;
    std::string model_;
    double depthScale_ = 0.0;
    StreamIntrinsics colorIntrinsics_;
    StreamIntrinsics depthIntrinsics_;

    CameraStats stats_;
};

}  // namespace nxis
