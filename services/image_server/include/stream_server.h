// Streaming server: encodes each camera stream independently and sends over UDP with image_id in the header.
//
//   head_camera (USB stereo) -> 0x01  JPEG (1280x480 side-by-side)
//   left_camera  RGB         -> 0x02  JPEG          (usb or realsense)
//   left_camera  depth       -> 0x03  Z16, optional Zstd (realsense only)
//   right_camera RGB         -> 0x04  JPEG          (usb or realsense)
//   right_camera depth       -> 0x05  Z16, optional Zstd (realsense only)
//   head_camera (D435i) RGB  -> 0x01  JPEG (1280x480 side-by-side: left=640x480 RGB, right=black)
//   head_camera (D435i) depth-> 0x05  Z16, optional Zstd (depth_1)
//
// Each output stream runs on its own thread: wait for new frame -> encode -> send.
#pragma once

#include <atomic>
#include <csignal>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "camera_pipeline.h"
#include "config.h"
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
    // Upstream splitHeadStereo() requires a 1280x480 side-by-side stereo frame.
    // D435i RGB is packed into the left 640x480 half with a black right 640x480 half.
    static constexpr int kStereoPadHalfWidth = 640;
    static constexpr int kStereoPadWidth = kStereoPadHalfWidth * 2;
    static constexpr int kStereoPadHeight = 480;

    // Pack an RGB8 image into a 1280x480 side-by-side buffer: left=RGB (640x480), right=black.
    // dst must hold kStereoPadWidth * kStereoPadHeight * 3 bytes.
    static void packStereoLeftRgb(const uint8_t* src, int srcWidth, int srcHeight, uint8_t* dst);

    explicit StreamServer(const AppConfig& cfg, PicoServer* pico = nullptr);
    ~StreamServer();
    StreamServer(const StreamServer&) = delete;
    StreamServer& operator=(const StreamServer&) = delete;

    // Validate config, open UDP sockets, and start all camera and output threads.
    bool start(std::string& err);

    // Run on the calling thread until *stopFlag is non-zero, printing stats at the configured interval.
    void run(const volatile std::sig_atomic_t* stopFlag);

    // Stop all output and camera threads.
    void stop();

private:
    enum class StreamKind { Jpeg, DepthZ16 };
    enum class SourceKind { Usb, RealsenseColor, RealsenseDepth };

    struct Stream {
        uint8_t imageId = 0;
        std::string name;
        StreamKind kind = StreamKind::Jpeg;
        SourceKind source = SourceKind::Usb;
        CameraPipeline* usb = nullptr;
        RealsensePipeline* rs = nullptr;
        int width = 0;
        int height = 0;
        int fps = 30;
        std::string device;

        // Output rate control (set by initStreamRate).
        unsigned decimation = 1;
        double outFps = 30.0;

        // Output-thread buffers (allocated in start()).
        YuvFrame yuv;
        std::vector<uint8_t> mjpeg;
        std::vector<uint8_t> rgb;
        bool stereoPad = false;
        std::vector<uint8_t> stereoRgb;
        std::vector<uint8_t> depth;
        JpegEncoder encoder;

        std::unique_ptr<UdpSender> sender;
        std::thread thread;

        // Cumulative counters read by printStats.
        std::atomic<uint64_t> frames{0};
        std::atomic<uint64_t> bytes{0};
        std::atomic<uint64_t> sendFailures{0};
        std::atomic<uint64_t> encodes{0};
        std::atomic<uint64_t> encodeNs{0};
        std::atomic<bool> live{false};

        // Last snapshot values for delta computation in printStats (main thread only).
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
        } camSnap;
    };

    void addUsbStream(const CameraSettings& cam, const char* name, ImageId id);
    void addRealsenseStreams(const CameraSettings& cam, const char* name, ImageId rgbId, ImageId depthId,
                             bool enableDepth = true, bool stereoPadRgb = false);
    void initStreamRate(Stream& s);
    void runStream(Stream& s);
    uint64_t waitForFrames(const Stream& s, uint64_t base, int64_t deadlineNs) const;
    FetchResult fetchFrame(Stream& s, uint64_t& seenSeq, int64_t nowNsValue, int64_t staleNs);
    bool encodeFrame(Stream& s, const uint8_t*& jpeg, size_t& jpegSize, std::string& err);
    void printStats(double seconds);

    const AppConfig cfg_;
    PicoServer* pico_ = nullptr;
    std::vector<std::unique_ptr<CameraPipeline>> usbCameras_;
    std::vector<std::unique_ptr<RealsensePipeline>> rsCameras_;
    std::vector<std::unique_ptr<Stream>> streams_;

    std::atomic<bool> stop_{false};
    bool started_ = false;
};

}  // namespace nxis
