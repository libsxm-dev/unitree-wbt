#include "frame_health.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace nxis {

constexpr int kMaxSamples = 16384;

struct PixelStats {
    size_t samples = 0;
    size_t nearBlack = 0;
    size_t red = 0;
    size_t lightNeutral = 0;
    size_t cardBackground = 0;
};

int clampByte(double value) {
    if (value < 0.0) return 0;
    if (value > 255.0) return 255;
    return static_cast<int>(std::lround(value));
}

void addRgb(PixelStats& stats, int r, int g, int b) {
    ++stats.samples;
    const int maxc = std::max({r, g, b});
    const int minc = std::min({r, g, b});
    if (maxc <= 28) ++stats.nearBlack;
    if (r >= 90 && r - g >= 50 && r - b >= 50) ++stats.red;
    if (maxc >= 150 && maxc - minc <= 35) ++stats.lightNeutral;
    // Background color RGB(34,38,45) from wbc_web makePlaceholder, allowing JPEG compression tolerance.
    if (std::abs(r - 34) <= 14 && std::abs(g - 38) <= 14 && std::abs(b - 45) <= 14) ++stats.cardBackground;
}

void addYuv(PixelStats& stats, int y, int u, int v) {
    // Full-range JPEG YCbCr-to-RGB approximation; sufficient to distinguish NO SIGNAL and placeholder cards.
    const double cb = static_cast<double>(u) - 128.0;
    const double cr = static_cast<double>(v) - 128.0;
    const double r = static_cast<double>(y) + 1.402 * cr;
    const double g = static_cast<double>(y) - 0.344136 * cb - 0.714136 * cr;
    const double b = static_cast<double>(y) + 1.772 * cb;
    addRgb(stats, clampByte(r), clampByte(g), clampByte(b));
}

FrameContent classifyStats(const PixelStats& stats) {
    if (stats.samples == 0) return FrameContent::Black;
    const double n = static_cast<double>(stats.samples);
    if (static_cast<double>(stats.nearBlack) / n >= 0.985) return FrameContent::Black;
    // Legacy image_server NO SIGNAL frame: black background with a small fraction of red text.
    if (static_cast<double>(stats.nearBlack) / n >= 0.80 &&
        static_cast<double>(stats.red) / n >= 0.002) {
        return FrameContent::NoSignal;
    }
    // wbc_web waiting placeholder card: dark gray background with light text/border.
    if (static_cast<double>(stats.cardBackground) / n >= 0.75 &&
        static_cast<double>(stats.lightNeutral) / n >= 0.002) {
        return FrameContent::Placeholder;
    }
    return FrameContent::Image;
}

uint64_t fnv1a(uint64_t hash, uint8_t value) {
    hash ^= value;
    return hash * 1099511628211ULL;
}

int sampleStep(int width, int height) {
    const long long pixels = static_cast<long long>(width) * height;
    if (pixels <= kMaxSamples) return 1;
    const int step = static_cast<int>(std::sqrt(static_cast<double>(pixels) / kMaxSamples));
    return std::max(1, step);
}

FrameQuality classifyRgb(const uint8_t* rgb, int width, int height) {
    FrameQuality quality;
    if (rgb == nullptr || width <= 0 || height <= 0) {
        quality.content = FrameContent::Black;
        return quality;
    }
    const int step = sampleStep(width, height);
    PixelStats stats;
    uint64_t hash = 1469598103934665603ULL;
    for (int y = 0; y < height; y += step) {
        const uint8_t* row = rgb + static_cast<size_t>(y) * width * 3;
        for (int x = 0; x < width; x += step) {
            const uint8_t r = row[x * 3];
            const uint8_t g = row[x * 3 + 1];
            const uint8_t b = row[x * 3 + 2];
            addRgb(stats, r, g, b);
            hash = fnv1a(hash, r);
            hash = fnv1a(hash, g);
            hash = fnv1a(hash, b);
        }
    }
    quality.content = classifyStats(stats);
    quality.fingerprint = hash;
    return quality;
}

FrameQuality classifyYuv(const YuvFrame& frame) {
    FrameQuality quality;
    if (frame.width() <= 0 || frame.height() <= 0) {
        quality.content = FrameContent::Black;
        return quality;
    }
    const int width = frame.width();
    const int height = frame.height();
    const int step = sampleStep(width, height);
    const uint8_t* y_plane = frame.plane(0);
    const uint8_t* u_plane = frame.plane(1);
    const uint8_t* v_plane = frame.plane(2);
    const int h_shift = frame.hShift();
    const int v_shift = frame.vShift();
    PixelStats stats;
    uint64_t hash = 1469598103934665603ULL;
    for (int y = 0; y < height; y += step) {
        const int chroma_y = y >> v_shift;
        const uint8_t* y_row = y_plane + static_cast<size_t>(y) * frame.stride(0);
        const uint8_t* u_row = u_plane + static_cast<size_t>(chroma_y) * frame.stride(1);
        const uint8_t* v_row = v_plane + static_cast<size_t>(chroma_y) * frame.stride(2);
        for (int x = 0; x < width; x += step) {
            const int chroma_x = x >> h_shift;
            const int yy = y_row[x];
            addYuv(stats, yy, u_row[chroma_x], v_row[chroma_x]);
            hash = fnv1a(hash, y_row[x]);
        }
    }
    quality.content = classifyStats(stats);
    quality.fingerprint = hash;
    return quality;
}

FrameQuality classifyZ16(const uint8_t* z16, int width, int height) {
    FrameQuality quality;
    if (z16 == nullptr || width <= 0 || height <= 0) {
        quality.content = FrameContent::Black;
        return quality;
    }
    const int step = sampleStep(width, height);
    size_t samples = 0;
    size_t nonzero = 0;
    uint64_t hash = 1469598103934665603ULL;
    const auto* data = reinterpret_cast<const uint16_t*>(z16);
    for (int y = 0; y < height; y += step) {
        const uint16_t* row = data + static_cast<size_t>(y) * width;
        for (int x = 0; x < width; x += step) {
            const uint16_t v = row[x];
            ++samples;
            if (v != 0) ++nonzero;
            hash = fnv1a(hash, static_cast<uint8_t>(v & 0xff));
            hash = fnv1a(hash, static_cast<uint8_t>(v >> 8));
        }
    }
    // All-zero depth indicates no valid measurements; non-zero static scenes still count as valid.
    quality.content = (samples == 0 || nonzero == 0) ? FrameContent::Black : FrameContent::Image;
    quality.fingerprint = hash;
    return quality;
}

const char* frameContentName(FrameContent content) {
    switch (content) {
        case FrameContent::Image: return "image";
        case FrameContent::Black: return "black";
        case FrameContent::NoSignal: return "no_signal";
        case FrameContent::Placeholder: return "placeholder";
    }
    return "unknown";
}

void FrameHealthTracker::reset() {
    havePrev_ = false;
    content_ = FrameContent::Black;
    fingerprint_ = 0;
    lastSourceSeq_ = 0;
    lastDeviceTimestamp_ = 0.0;
    stallSinceNs_ = 0;
    frozen_ = false;
}

bool FrameHealthTracker::accept(const FrameQuality& quality, uint64_t sourceSeq, double deviceTimestamp,
                                int64_t nowNs, int64_t freezeTimeoutNs) {
    content_ = quality.content;
    if (quality.content != FrameContent::Image) {
        havePrev_ = false;
        stallSinceNs_ = 0;
        frozen_ = false;
        fingerprint_ = quality.fingerprint;
        return false;
    }

    bool sourceAdvancing = true;
    if (havePrev_) {
        if (sourceSeq != 0 && lastSourceSeq_ != 0) {
            sourceAdvancing = sourceSeq != lastSourceSeq_;
        } else if (deviceTimestamp > 0.0 && lastDeviceTimestamp_ > 0.0) {
            sourceAdvancing = deviceTimestamp != lastDeviceTimestamp_;
        } else {
            // Without source sequence or timestamp, a frozen stream cannot be distinguished from a static scene.
            sourceAdvancing = true;
        }
    }
    const bool sameContent = havePrev_ && quality.fingerprint == fingerprint_;
    if (sameContent && !sourceAdvancing) {
        if (stallSinceNs_ == 0) stallSinceNs_ = nowNs;
        frozen_ = freezeTimeoutNs > 0 && nowNs - stallSinceNs_ >= freezeTimeoutNs;
    } else {
        stallSinceNs_ = 0;
        frozen_ = false;
    }
    havePrev_ = true;
    fingerprint_ = quality.fingerprint;
    if (sourceSeq != 0) lastSourceSeq_ = sourceSeq;
    if (deviceTimestamp > 0.0) lastDeviceTimestamp_ = deviceTimestamp;
    return !frozen_;
}

}  // namespace nxis
