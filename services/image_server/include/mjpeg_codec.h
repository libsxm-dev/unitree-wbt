// MJPEG decoder and JPEG encoder wrappers built on libjpeg-turbo (TurboJPEG 3 API).
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "yuv_frame.h"

namespace nxis {

// Decodes an MJPEG frame into a planar YUV image of the target size and subsampling.
//  - Fast path: when source dimensions match the destination, decodes directly to YUV
//    planes without color conversion; if subsampling differs (e.g. 4:2:2 to 4:2:0),
//    only the chroma planes are resampled.
//  - Fallback path: when dimensions differ or subsampling is uncommon, decodes to RGB,
//    center-crops/letterboxes, and converts to YUV.
// Not thread-safe; use one instance per decoding thread.
class MjpegDecoder {
public:
    enum class Result {
        Ok,
        OkWithWarning,  // Completed with libjpeg warnings (data may be corrupt); see lastMessage().
        Failed          // Unusable dst; see lastMessage().
    };

    MjpegDecoder();
    ~MjpegDecoder();
    MjpegDecoder(const MjpegDecoder&) = delete;
    MjpegDecoder& operator=(const MjpegDecoder&) = delete;

    // dst must already be allocated via allocate().
    Result decode(const uint8_t* jpeg, size_t size, YuvFrame& dst);

    const std::string& lastMessage() const { return message_; }

    // Source image metadata from the last decode().
    int srcWidth() const { return srcWidth_; }
    int srcHeight() const { return srcHeight_; }
    int srcSubsamp() const { return srcSubsamp_; }  // TJSAMP_*, or -1 if unknown.
    bool usedFastPath() const { return fastPath_; }

private:
    Result decodeImpl(const uint8_t* jpeg, size_t size, YuvFrame& dst);
    void resetDecompressor();
    Result decodeFast(const uint8_t* jpeg, size_t size, YuvFrame& dst, int w, int h, int subsamp);
    Result decodeViaRgb(const uint8_t* jpeg, size_t size, YuvFrame& dst, int w, int h);
    // Returns false on fatal TurboJPEG errors; sets warned = true on warnings.
    bool checkCall(void* handle, int rc, bool& warned);

    void* dec_ = nullptr;  // tjhandle (decoder)
    void* enc_ = nullptr;  // tjhandle (lazily created for fallback RGB->YUV conversion)
    std::vector<uint8_t> scratch_[2];  // Source U/V planes
    std::vector<uint8_t> rgb_;         // Fallback: source-sized RGB
    std::vector<uint8_t> rgbFit_;      // Fallback: cropped/padded target-sized RGB
    std::string message_;
    int srcWidth_ = 0;
    int srcHeight_ = 0;
    int srcSubsamp_ = -1;
    bool fastPath_ = false;
};

// Encodes planar YUV images to baseline 4:2:0 JPEG using default Huffman tables.
class JpegEncoder {
public:
    JpegEncoder();
    ~JpegEncoder();
    JpegEncoder(const JpegEncoder&) = delete;
    JpegEncoder& operator=(const JpegEncoder&) = delete;

    void setQuality(int quality);  // 1..100
    int quality() const { return quality_; }

    // Returns true on success; jpeg points to an internal buffer valid until the next encode().
    // Output subsampling is fixed to TJSAMP_420; non-4:2:0 input frames are rejected.
    bool encode(const YuvFrame& frame, const uint8_t*& jpeg, size_t& size, std::string& err);

    // Encodes a packed RGB8 image (row-major, 3 bytes/pixel, no padding) to 4:2:0 JPEG.
    // jpeg points to an internal buffer valid until the next encode()/encodeRgb().
    bool encodeRgb(const uint8_t* rgb, int width, int height, const uint8_t*& jpeg, size_t& size, std::string& err);

private:
    void* enc_ = nullptr;  // tjhandle
    int quality_ = 100;
    std::vector<uint8_t> buffer_;
};

// Human-readable name such as "4:2:0".
const char* subsampName(int subsamp);

}  // namespace nxis
