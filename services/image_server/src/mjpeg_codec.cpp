#include "mjpeg_codec.h"

#include <algorithm>
#include <cstring>

#include "turbojpeg.h"

namespace nxis {

namespace {

// Upper pixel limit for decoding (covers standard UVC resolutions) to prevent malformed headers from exhausting memory or stalling.
constexpr int kMaxPixels = 4096 * 2304;

// Non-fatal libjpeg warning prefixes (from libjpeg-turbo jerror.h).
// Needed because if a warning precedes a fatal error in the same call,
// tj3GetErrorCode() still returns TJERR_WARNING while the message describes the fatal error.
bool isLibjpegWarningText(const std::string& msg) {
    static const char* const prefixes[] = {
        "Corrupt JPEG data:",
        "Premature end of JPEG file",
        "Warning: unknown JFIF revision number",
        "Unknown Adobe color transform code",
        "Inconsistent progression sequence",
        "Invalid SOS parameters for sequential JPEG",
        "Application transferred too many scanlines",
    };
    for (const char* p : prefixes) {
        if (msg.compare(0, std::strlen(p), p) == 0) return true;
    }
    return false;
}

// Resample chroma planes (supports 1:1, 2:1 downsample, and 1:2 upsample per axis).
// srcShift/dstShift are subsampling shifts (0 or 1); downsampling averages, upsampling duplicates.
void resamplePlane(const uint8_t* src, int srcW, int srcH, int srcHShift, int srcVShift, uint8_t* dst, int dstW,
                   int dstH, int dstStride, int dstHShift, int dstVShift) {
    const int hMode = dstHShift - srcHShift;  // 0: same, 1: halve width, -1: double width
    const int vMode = dstVShift - srcVShift;

    for (int y = 0; y < dstH; ++y) {
        int y0, y1;
        if (vMode == 0) {
            y0 = y1 = y;
        } else if (vMode > 0) {
            y0 = 2 * y;
            y1 = 2 * y + 1;
        } else {
            y0 = y1 = y / 2;
        }
        y0 = std::min(y0, srcH - 1);
        y1 = std::min(y1, srcH - 1);
        const uint8_t* s0 = src + static_cast<size_t>(y0) * srcW;
        const uint8_t* s1 = src + static_cast<size_t>(y1) * srcW;
        uint8_t* d = dst + static_cast<size_t>(y) * dstStride;

        if (hMode == 0) {
            const int n = std::min(dstW, srcW);
            if (s0 == s1) {
                std::memcpy(d, s0, static_cast<size_t>(n));
            } else {
                for (int x = 0; x < n; ++x) d[x] = static_cast<uint8_t>((s0[x] + s1[x] + 1) >> 1);
            }
            for (int x = n; x < dstW; ++x) d[x] = 128;
        } else if (hMode > 0) {
            const int n = std::min(dstW, srcW / 2);
            for (int x = 0; x < n; ++x) {
                d[x] = static_cast<uint8_t>((s0[2 * x] + s0[2 * x + 1] + s1[2 * x] + s1[2 * x + 1] + 2) >> 2);
            }
            for (int x = n; x < dstW; ++x) d[x] = 128;
        } else {
            for (int x = 0; x < dstW; ++x) {
                const int sx = std::min(x / 2, srcW - 1);
                d[x] = static_cast<uint8_t>((s0[sx] + s1[sx] + 1) >> 1);
            }
        }
    }
}

}  // namespace

const char* subsampName(int subsamp) {
    switch (subsamp) {
        case TJSAMP_444: return "4:4:4";
        case TJSAMP_422: return "4:2:2";
        case TJSAMP_420: return "4:2:0";
        case TJSAMP_GRAY: return "gray";
        case TJSAMP_440: return "4:4:0";
        case TJSAMP_411: return "4:1:1";
        case TJSAMP_441: return "4:4:1";
        default: return "unknown";
    }
}

// ----------------------------------------------------------------------------
// MjpegDecoder
// ----------------------------------------------------------------------------

MjpegDecoder::MjpegDecoder() { resetDecompressor(); }

void MjpegDecoder::resetDecompressor() {
    if (dec_) tj3Destroy(dec_);
    dec_ = tj3Init(TJINIT_DECOMPRESS);
    if (dec_) tj3Set(dec_, TJPARAM_MAXPIXELS, kMaxPixels);
}

MjpegDecoder::~MjpegDecoder() {
    if (dec_) tj3Destroy(dec_);
    if (enc_) tj3Destroy(enc_);
}

bool MjpegDecoder::checkCall(void* handle, int rc, bool& warned) {
    if (rc == 0) return true;
    const char* s = tj3GetErrorStr(handle);
    message_ = s ? s : "unknown TurboJPEG error";
    if (tj3GetErrorCode(handle) == TJERR_WARNING && isLibjpegWarningText(message_)) {
        warned = true;
        return true;
    }
    return false;
}

MjpegDecoder::Result MjpegDecoder::decode(const uint8_t* jpeg, size_t size, YuvFrame& dst) {
    const Result r = decodeImpl(jpeg, size, dst);
    if (r == Result::Failed) {
        // Rebuild the decompressor after failure: tj3DecompressHeader() leaves internal state
        // stuck on header errors, causing subsequent valid frames to fail. Rebuild takes <1 us.
        resetDecompressor();
    }
    return r;
}

MjpegDecoder::Result MjpegDecoder::decodeImpl(const uint8_t* jpeg, size_t size, YuvFrame& dst) {
    message_.clear();
    fastPath_ = false;
    srcWidth_ = srcHeight_ = 0;
    srcSubsamp_ = -1;

    if (!dec_) {
        message_ = "TurboJPEG decompressor not initialized";
        return Result::Failed;
    }
    if (!jpeg || size < 4) {
        message_ = "frame too small";
        return Result::Failed;
    }
    if (dst.width() <= 0 || dst.height() <= 0) {
        message_ = "destination frame not allocated";
        return Result::Failed;
    }

    bool warned = false;
    if (!checkCall(dec_, tj3DecompressHeader(dec_, jpeg, size), warned)) return Result::Failed;

    const int w = tj3Get(dec_, TJPARAM_JPEGWIDTH);
    const int h = tj3Get(dec_, TJPARAM_JPEGHEIGHT);
    const int subsamp = tj3Get(dec_, TJPARAM_SUBSAMP);
    const int colorspace = tj3Get(dec_, TJPARAM_COLORSPACE);
    if (w <= 0 || h <= 0) {
        message_ = "invalid JPEG dimensions";
        return Result::Failed;
    }
    if (static_cast<int64_t>(w) * h > kMaxPixels) {
        message_ = "JPEG dimensions " + std::to_string(w) + "x" + std::to_string(h) + " exceed the supported size";
        return Result::Failed;
    }
    if (tj3Get(dec_, TJPARAM_PRECISION) != 8 || tj3Get(dec_, TJPARAM_LOSSLESS) == 1) {
        message_ = "unsupported JPEG type (only 8-bit lossy JPEG is supported)";
        return Result::Failed;
    }
    srcWidth_ = w;
    srcHeight_ = h;
    srcSubsamp_ = subsamp;

    // Fast path requires matching dimensions, YCbCr or grayscale, and 444/422/420/440/gray subsampling.
    bool fast = (w == dst.width() && h == dst.height());
    if (fast) {
        if (subsamp == TJSAMP_GRAY) {
            fast = (colorspace == TJCS_GRAY);
        } else {
            int hs = 0, vs = 0;
            fast = (colorspace == TJCS_YCbCr) && YuvFrame::chromaShift(subsamp, hs, vs) &&
                   (w & ((1 << hs) - 1)) == 0 && (h & ((1 << vs) - 1)) == 0;
        }
    }

    Result r = fast ? decodeFast(jpeg, size, dst, w, h, subsamp) : decodeViaRgb(jpeg, size, dst, w, h);
    fastPath_ = fast;
    if (r == Result::Ok && warned) r = Result::OkWithWarning;
    return r;
}

MjpegDecoder::Result MjpegDecoder::decodeFast(const uint8_t* jpeg, size_t size, YuvFrame& dst, int w, int h,
                                              int subsamp) {
    unsigned char* planes[3] = {dst.plane(0), nullptr, nullptr};
    int strides[3] = {dst.stride(0), 0, 0};

    const bool gray = (subsamp == TJSAMP_GRAY);
    const bool direct = (subsamp == dst.subsamp());
    int hs = 0, vs = 0, cw = 0, ch = 0;
    if (!gray) {
        YuvFrame::chromaShift(subsamp, hs, vs);
        cw = w >> hs;
        ch = h >> vs;
        if (direct) {
            planes[1] = dst.plane(1);
            planes[2] = dst.plane(2);
            strides[1] = dst.stride(1);
            strides[2] = dst.stride(2);
        } else {
            const size_t n = static_cast<size_t>(cw) * static_cast<size_t>(ch);
            if (scratch_[0].size() < n) scratch_[0].resize(n);
            if (scratch_[1].size() < n) scratch_[1].resize(n);
            planes[1] = scratch_[0].data();
            planes[2] = scratch_[1].data();
            strides[1] = cw;
            strides[2] = cw;
        }
    }

    bool warned = false;
    if (!checkCall(dec_, tj3DecompressToYUVPlanes8(dec_, jpeg, size, planes, strides), warned)) return Result::Failed;

    if (gray) {
        for (int i = 1; i < 3; ++i) {
            std::memset(dst.plane(i), 128, static_cast<size_t>(dst.planeWidth(i)) * dst.planeHeight(i));
        }
    } else if (!direct) {
        for (int i = 1; i < 3; ++i) {
            resamplePlane(scratch_[i - 1].data(), cw, ch, hs, vs, dst.plane(i), dst.planeWidth(i), dst.planeHeight(i),
                          dst.stride(i), dst.hShift(), dst.vShift());
        }
    }
    return warned ? Result::OkWithWarning : Result::Ok;
}

MjpegDecoder::Result MjpegDecoder::decodeViaRgb(const uint8_t* jpeg, size_t size, YuvFrame& dst, int w, int h) {
    const int outW = dst.width();
    const int outH = dst.height();

    const size_t srcBytes = static_cast<size_t>(w) * static_cast<size_t>(h) * 3;
    if (rgb_.size() < srcBytes) rgb_.resize(srcBytes);

    bool warned = false;
    if (!checkCall(dec_, tj3Decompress8(dec_, jpeg, size, rgb_.data(), w * 3, TJPF_RGB), warned)) {
        return Result::Failed;
    }
    std::string warning = message_;

    // Center-crop or pad with black when dimensions differ.
    const uint8_t* src = rgb_.data();
    if (w != outW || h != outH) {
        rgbFit_.assign(static_cast<size_t>(outW) * static_cast<size_t>(outH) * 3, 0);
        const int copyW = std::min(w, outW);
        const int copyH = std::min(h, outH);
        const int sx = (w - copyW) / 2, sy = (h - copyH) / 2;
        const int dx = (outW - copyW) / 2, dy = (outH - copyH) / 2;
        for (int y = 0; y < copyH; ++y) {
            std::memcpy(rgbFit_.data() + (static_cast<size_t>(dy + y) * outW + dx) * 3,
                        rgb_.data() + (static_cast<size_t>(sy + y) * w + sx) * 3, static_cast<size_t>(copyW) * 3);
        }
        src = rgbFit_.data();
    }

    if (!enc_) {
        enc_ = tj3Init(TJINIT_COMPRESS);
        if (!enc_) {
            message_ = "failed to create TurboJPEG compressor for color conversion";
            return Result::Failed;
        }
    }
    tj3Set(enc_, TJPARAM_SUBSAMP, dst.subsamp());
    unsigned char* planes[3] = {dst.plane(0), dst.plane(1), dst.plane(2)};
    int strides[3] = {dst.stride(0), dst.stride(1), dst.stride(2)};
    bool encWarned = false;
    if (!checkCall(enc_, tj3EncodeYUVPlanes8(enc_, src, outW, outW * 3, outH, TJPF_RGB, planes, strides), encWarned)) {
        return Result::Failed;
    }

    if (warned) {
        message_ = warning;
        return Result::OkWithWarning;
    }
    return Result::Ok;
}

// ----------------------------------------------------------------------------
// JpegEncoder
// ----------------------------------------------------------------------------

JpegEncoder::JpegEncoder() { enc_ = tj3Init(TJINIT_COMPRESS); }

JpegEncoder::~JpegEncoder() {
    if (enc_) tj3Destroy(enc_);
}

void JpegEncoder::setQuality(int quality) { quality_ = std::max(1, std::min(100, quality)); }

bool JpegEncoder::encode(const YuvFrame& frame, const uint8_t*& jpeg, size_t& size, std::string& err) {
    if (!enc_) {
        err = "TurboJPEG compressor not initialized";
        return false;
    }
    if (frame.width() <= 0 || frame.height() <= 0) {
        err = "frame not allocated";
        return false;
    }
    // Output is fixed to 4:2:0; TurboJPEG interprets input chroma planes accordingly.
    if (frame.subsamp() != TJSAMP_420) {
        err = "encode() needs a 4:2:0 frame (the output subsampling is fixed to 4:2:0)";
        return false;
    }

    // Preallocate worst-case output buffer and disable reallocation to avoid steady-state allocations.
    const size_t need = tj3JPEGBufSize(frame.width(), frame.height(), TJSAMP_420);
    if (need == 0) {
        err = "invalid frame size for JPEG";
        return false;
    }
    if (buffer_.size() < need) buffer_.resize(need);

    if (tj3Set(enc_, TJPARAM_SUBSAMP, TJSAMP_420) != 0 || tj3Set(enc_, TJPARAM_QUALITY, quality_) != 0 ||
        tj3Set(enc_, TJPARAM_NOREALLOC, 1) != 0) {
        const char* s = tj3GetErrorStr(enc_);
        err = s ? s : "tj3Set failed";
        return false;
    }

    const unsigned char* planes[3] = {frame.plane(0), frame.plane(1), frame.plane(2)};
    const int strides[3] = {frame.stride(0), frame.stride(1), frame.stride(2)};
    unsigned char* out = buffer_.data();
    size_t outSize = buffer_.size();
    if (tj3CompressFromYUVPlanes8(enc_, planes, frame.width(), strides, frame.height(), &out, &outSize) != 0) {
        const char* s = tj3GetErrorStr(enc_);
        err = s ? s : "tj3CompressFromYUVPlanes8 failed";
        return false;
    }
    jpeg = out;
    size = outSize;
    return true;
}

bool JpegEncoder::encodeRgb(const uint8_t* rgb, int width, int height, const uint8_t*& jpeg, size_t& size,
                            std::string& err) {
    if (!enc_) {
        err = "TurboJPEG compressor not initialized";
        return false;
    }
    if (!rgb || width <= 0 || height <= 0) {
        err = "invalid RGB frame";
        return false;
    }

    const size_t need = tj3JPEGBufSize(width, height, TJSAMP_420);
    if (need == 0) {
        err = "invalid frame size for JPEG";
        return false;
    }
    if (buffer_.size() < need) buffer_.resize(need);

    if (tj3Set(enc_, TJPARAM_SUBSAMP, TJSAMP_420) != 0 || tj3Set(enc_, TJPARAM_QUALITY, quality_) != 0 ||
        tj3Set(enc_, TJPARAM_NOREALLOC, 1) != 0) {
        const char* s = tj3GetErrorStr(enc_);
        err = s ? s : "tj3Set failed";
        return false;
    }

    unsigned char* out = buffer_.data();
    size_t outSize = buffer_.size();
    // Pass pitch 0 so TurboJPEG assumes tightly packed RGB8 (width * 3).
    if (tj3Compress8(enc_, rgb, width, 0, height, TJPF_RGB, &out, &outSize) != 0) {
        const char* s = tj3GetErrorStr(enc_);
        err = s ? s : "tj3Compress8 failed";
        return false;
    }
    jpeg = out;
    size = outSize;
    return true;
}

}  // namespace nxis
