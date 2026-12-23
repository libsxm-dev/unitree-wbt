// V4L2 + MMAP MJPEG capture (no OpenCV dependency).
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace nxis {

class V4l2Capture {
public:
    struct Config {
        std::string device;       // Device node, e.g. /dev/cam_head
        int width = 640;          // Requested width
        int height = 480;         // Requested height
        int fps = 30;             // Requested FPS
        unsigned bufferCount = 4; // Number of MMAP buffers to request
    };

    enum class GrabResult {
        Frame,    // Frame copied into out
        Timeout,  // No new frame before timeout
        Skipped,  // Buffer flagged corrupt or empty by driver; dropped
        Error     // Device error (e.g. disconnected); close and reopen
    };

    V4l2Capture() = default;
    ~V4l2Capture() { close(); }
    V4l2Capture(const V4l2Capture&) = delete;
    V4l2Capture& operator=(const V4l2Capture&) = delete;

    // Opens the device, sets MJPEG format/resolution/FPS, maps buffers, and starts streaming.
    // On failure, cleans up internally and returns false with reason in err.
    bool open(const Config& cfg, std::string& err);

    // Stops streaming, unmaps buffers, and closes the device. Safe to call repeatedly.
    void close();

    bool isOpen() const { return fd_ >= 0; }

    // Waits up to timeoutMs for an MJPEG frame.
    // Drains queued frames and returns only the latest to minimize latency.
    GrabResult grab(std::vector<uint8_t>& out, int timeoutMs, std::string& err);

    // Actual driver-negotiated parameters.
    int width() const { return width_; }
    int height() const { return height_; }
    double fps() const { return fps_; }
    // Driver sequence and timestamp of the last grabbed frame (used for freeze detection).
    uint32_t lastSequence() const { return lastSequence_; }
    int64_t lastTimestampMs() const { return lastTimestampMs_; }

    // Cumulative counters.
    uint64_t corruptBuffers() const { return corruptBuffers_; }  // Buffers flagged corrupt by driver
    uint64_t skippedFrames() const { return skippedFrames_; }    // Stale frames dropped from backlog

private:
    struct Buffer {
        void* start = nullptr;
        size_t length = 0;
    };

    int fd_ = -1;
    bool streaming_ = false;
    std::vector<Buffer> buffers_;
    int width_ = 0;
    int height_ = 0;
    double fps_ = 0.0;
    uint64_t corruptBuffers_ = 0;
    uint64_t skippedFrames_ = 0;
    uint32_t lastSequence_ = 0;
    int64_t lastTimestampMs_ = 0;
};

}  // namespace nxis
