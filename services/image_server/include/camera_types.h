// Core camera data types: capture config, tuning parameters, and stats counters.
#pragma once

#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

namespace nxis {

// Result of fetching the latest frame from a capture pipeline.
enum class FetchResult {
    Black,      // No usable frame (disconnected / not yet received / stale)
    Unchanged,  // Same frame as last fetch
    Updated     // New frame copied to caller
};

struct CameraConfig {
    std::string name;    // Log name, e.g. "head"
    std::string device;  // Device node, e.g. /dev/cam_head
    int width = 640;
    int height = 480;
    int fps = 30;
};

// Capture and reconnect timing parameters.
struct CameraTuning {
    int retryIntervalMs = 500;        // Base retry interval after open failure or disconnect
    int maxRetryIntervalMs = 4000;    // Backoff cap for repeated failures (avoids thrashing unstable cameras)
    int healthySessionMs = 10000;     // Session duration required before resetting backoff to base
    int firstFrameTimeoutMs = 3000;   // Reopen if no first frame arrives within this time
    int frameTimeoutMs = 1000;        // Reopen if no new frame arrives within this time (stalled stream)
    int decodeFailTimeoutMs = 3000;   // Reopen if frames arrive but all fail to decode for this duration
};

// Per-frame metadata: host monotonic capture time + RealSense device timestamp/frame number.
// Used only by the HTTP status API and D435i head_meta UDP stream; does not alter image/depth payloads.
struct FrameMeta {
    uint64_t seq = 0;              // Per-slot frame sequence number
    int64_t captureNs = 0;         // Host CLOCK_MONOTONIC capture time
    double deviceTimestampMs = 0;  // Device timestamp (librealsense frame timestamp, ms)
    uint64_t frameNumber = 0;      // Device frame number
};

// Camera intrinsics (read from librealsense).
struct StreamIntrinsics {
    bool valid = false;
    int width = 0;
    int height = 0;
    double fx = 0.0;
    double fy = 0.0;
    double cx = 0.0;
    double cy = 0.0;
    std::string model;            // Distortion model name, e.g. "brown_conrady"
    std::vector<double> coeffs;   // Distortion coefficients
};

// Cumulative stats counters (safe to read from any thread).
struct CameraStats {
    std::atomic<uint64_t> captured{0};        // Frames captured
    std::atomic<uint64_t> decoded{0};         // Frames decoded and published
    std::atomic<uint64_t> decodeFailed{0};    // Frames failed to decode or dropped
    std::atomic<uint64_t> overwritten{0};     // Frames overwritten before processing
    std::atomic<uint64_t> corruptBuffers{0};  // Buffers flagged corrupt by driver
    std::atomic<uint64_t> reconnects{0};      // Disconnect/reconnect count
    std::atomic<uint64_t> decodeNs{0};        // Cumulative decode time
    std::atomic<bool> streaming{false};       // Currently streaming
};

}  // namespace nxis
