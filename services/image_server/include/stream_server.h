// Streaming server: encodes each stream independently and sends over UDP with image_id in the header.
//
//   head_camera (stereo USB) -> 0x01  JPEG
//   left_camera  RGB         -> 0x02  JPEG          (usb or realsense)
//   left_camera  depth       -> 0x03  Z16, optional Zstd (realsense only)
//   right_camera RGB         -> 0x04  JPEG          (usb or realsense)
//   right_camera depth       -> 0x05  Z16, optional Zstd (realsense only)
//   head_camera (D435i) RGB  -> 0x06  JPEG
//   head_camera (D435i) depth-> 0x07  Z16, optional Zstd
//
// Each output stream runs on its own thread: wait for new frame -> encode -> send.
#pragma once

#include <atomic>
#include <csignal>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "camera_pipeline.h"
#include "config.h"
#include "frame_health.h"
#include "image_id.h"
#include "mjpeg_codec.h"
#include "pico_server.h"
#include "realsense_pipeline.h"
#include "turbojpeg.h"
#include "udp_sender.h"
#include "yuv_frame.h"

namespace nxis {

class StreamServer {
public:
    // Re-encoded JPEGs use 4:2:0 subsampling.
    static constexpr int kJpegSubsamp = TJSAMP_420;

    explicit StreamServer(const AppConfig& cfg, PicoServer* pico = nullptr);
    ~StreamServer();
    StreamServer(const StreamServer&) = delete;
    StreamServer& operator=(const StreamServer&) = delete;

    // Validate config, open UDP sockets, and start all camera and output threads.
    bool start(std::string& err);

    // Run on the calling thread until *stopFlag is non-zero, printing stats at the configured interval.
    void run(const volatile std::sig_atomic_t* stopFlag);

    // Print stats if stats_interval has elapsed (non-blocking; called periodically by the main loop).
    void printStatsIfDue();

    // Stop all output and camera threads.
    void stop();

    // ---- Read-only snapshots for HTTP management/preview APIs ----

    // Latest raw depth frame (little-endian Z16, uncompressed) for HTTP API snapshot.
    // channel: "head" / "left" / "right" (or stream name such as "left_depth").
    bool latestDepth(const std::string& channel, int& width, int& height, std::vector<uint8_t>& raw,
                     FrameMeta& meta) const;

    // Latest RGB JPEG frame for HTTP API snapshot.
    // channel: "head" / "left" / "right".
    bool latestJpeg(const std::string& channel, std::vector<uint8_t>& jpeg) const;

    // Per-camera model/serial/intrinsics/depth scale/latest frame metadata (USB cameras have depthScale=0, valid=false).
    std::vector<RealsenseStreamInfo> realsenseInfos() const;

    // Valid-frame health (process liveness, open port, black frames, and NO SIGNAL do not count as healthy):
    //   ok = at least one decoded, non-black/non-zero frame within the stale window;
    //   URL fields are populated by the API layer.
    struct StreamHealth {
        uint8_t imageId = 0;
        std::string name;
        bool open = false;        // Capture session running
        bool live = false;        // Most recent fetch returned a valid image
        uint64_t frames = 0;      // Total output frames (including black frames)
        uint64_t validFrames = 0; // Valid frames
        int64_t lastValidNs = 0;
        double validFps = 0.0;    // Valid FPS in the recent window
        bool ok = false;          // Valid FPS meets minimum within the stale window
        std::string reason;       // Failure reason when ok is false
        std::string content;      // Latest frame classification: image/black/no_signal/placeholder
        bool frozen = false;      // Frozen frame detected (source seq/timestamp stalled and content unchanged)
        uint64_t frozenFrames = 0;
    };
    std::vector<StreamHealth> streamHealth(int64_t windowNs, double minFps) const;

    // Active output stream list (image_id / name / dimensions / fps / liveness).
    struct StreamStatus {
        uint8_t imageId = 0;
        std::string name;
        int width = 0;
        int height = 0;
        double fps = 0.0;
        bool live = false;          // Latest frame is valid (not black/stale)
        uint64_t frames = 0;        // Total sent frames (including black frames)
        uint64_t validFrames = 0;   // Valid frames (decoded and non-black/non-zero)
        int64_t lastValidNs = 0;    // Monotonic timestamp of the latest valid frame
        double validFps = 0.0;      // Valid FPS in the recent stats window
    };
    std::vector<StreamStatus> streamStatus() const;

private:
    enum class StreamKind { Jpeg, DepthZ16 };
    enum class SourceKind { Usb, RealsenseColor, RealsenseDepth };

    struct Stream {
        // ---- Static properties ----
        uint8_t imageId = 0;
        std::string name;                 // For logs and thread names: "head" / "left_rgb" / "left_depth" / ...
        StreamKind kind = StreamKind::Jpeg;
        SourceKind source = SourceKind::Usb;
        CameraPipeline* usb = nullptr;    // Non-owning; valid when source == Usb
        RealsensePipeline* rs = nullptr;  // Non-owning; valid when source == Realsense*
        int width = 0;
        int height = 0;
        int fps = 0;                      // Camera FPS
        std::string device;               // Configured device node or serial (for diagnostic logs)
        unsigned decimation = 1;          // Output 1 of every N camera frames (from configured FPS cap)
        double outFps = 0.0;              // Effective output FPS = fps / decimation

        // ---- Runtime ----
        std::unique_ptr<UdpSender> sender;
        JpegEncoder encoder;              // kind == Jpeg
        YuvFrame yuv;                     // source == Usb
        std::vector<uint8_t> mjpeg;       // Raw head-camera JPEG for passthrough
        std::vector<uint8_t> rgb;         // source == RealsenseColor: RGB8
        std::vector<uint8_t> depth;       // source == RealsenseDepth: Z16
        std::thread thread;

        // ---- Stats (written by output thread, read by stats printer) ----
        std::atomic<uint64_t> frames{0};
        std::atomic<uint64_t> bytes{0};
        std::atomic<uint64_t> sendFailures{0};
        std::atomic<uint64_t> encodes{0};
        std::atomic<uint64_t> encodeNs{0};
        std::atomic<bool> live{false};    // Whether the latest fetched frame is valid (non-black/non-stale)
        std::atomic<uint64_t> validFrames{0};  // Valid frame count (valid content, non-frozen/non-placeholder)
        std::atomic<uint64_t> frozenFrames{0}; // Frozen frame count (same content and stalled source seq/timestamp)
        std::atomic<int64_t> lastValidNs{0};   // Timestamp of the latest valid frame
        std::atomic<int64_t> firstValidNs{0};  // Timestamp of the first valid frame (for average valid FPS)
        uint64_t statValidFrames = 0;          // Stats-thread snapshot of previous window
        FrameHealthTracker health;             // Output thread only
        std::atomic<int> contentKind{0};       // Integer value of FrameContent (0=image)
        std::atomic<bool> frozen{false};       // Currently classified as frozen

        // Snapshot used by printStats (accessed only on the calling thread).
        uint64_t statFrames = 0;
        uint64_t statBytes = 0;
        uint64_t statFailures = 0;
        uint64_t statEncodes = 0;
        uint64_t statEncodeNs = 0;
        struct {
            uint64_t captured = 0;
            uint64_t decoded = 0;
            uint64_t decodeFailed = 0;
            uint64_t decodeNs = 0;
            uint64_t reconnects = 0;
        } camSnap;
    };

    // Build camera and stream objects from config without starting threads.
    void addUsbStream(const CameraSettings& cam, const char* name, ImageId id);
    void addRealsenseStreams(const CameraSettings& cam, const char* name, ImageId rgbId, ImageId depthId);
    void initStreamRate(Stream& s);

    // Output thread main loop.
    void runStream(Stream& s);
    // Wait until decimation frames are published past base, or until deadlineNs. Returns current published count.
    uint64_t waitForFrames(const Stream& s, uint64_t base, int64_t deadlineNs) const;
    // Fetch the latest frame into s's buffer; fills meta if non-null.
    FetchResult fetchFrame(Stream& s, uint64_t& seenSeq, int64_t nowNsValue, int64_t staleNs,
                           FrameMeta* meta = nullptr, bool* sourceBlack = nullptr,
                           FrameQuality* quality = nullptr);
    // Return raw MJPEG passthrough or encode s's buffer to JPEG.
    bool encodeFrame(Stream& s, const uint8_t*& jpeg, size_t& jpegSize, std::string& err);

    // Save a raw copy of each new depth frame for HTTP snapshot (separate from UDP sending).
    void keepDepthPreview(const Stream& s, const uint8_t* data, size_t size, const FrameMeta& meta);
    // Save a copy of each new RGB JPEG frame for HTTP snapshot (separate from UDP sending).
    void keepJpegPreview(const Stream& s, const uint8_t* data, size_t size);

    void printStats(double seconds);
    int64_t lastStatsNs_ = 0;  // Timer for printStatsIfDue (calling thread only)

    const AppConfig cfg_;
    PicoServer* pico_ = nullptr;
    std::vector<std::unique_ptr<CameraPipeline>> usbCameras_;
    std::vector<std::unique_ptr<RealsensePipeline>> rsCameras_;
    std::vector<std::unique_ptr<Stream>> streams_;
    // Depth preview cache indexed by stream.name, guarded by depthMutex_.
    struct DepthPreview {
        int width = 0;
        int height = 0;
        std::vector<uint8_t> raw;
        FrameMeta meta;
        bool valid = false;
    };
    mutable std::mutex depthMutex_;
    std::vector<std::pair<std::string, DepthPreview>> depthPreviews_;
    mutable std::mutex jpegMutex_;
    std::vector<std::pair<std::string, std::vector<uint8_t>>> jpegPreviews_;
    // Guards containers (streams_, rsCameras_, etc.) against concurrent API reads during stop().
    mutable std::mutex containersMutex_;

    std::atomic<bool> stop_{false};
    bool started_ = false;
};

}  // namespace nxis
