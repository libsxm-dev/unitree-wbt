// Frame content classification and freeze detection.
// Detects black/zero placeholders, NO SIGNAL frames, and wbc_web waiting cards.
// A frame is marked frozen only when content is unchanged AND source sequence/timestamp
// do not advance, avoiding false positives on static scenes.
#pragma once

#include <cstdint>

#include "yuv_frame.h"

namespace nxis {

enum class FrameContent : uint8_t {
    Image = 0,
    Black,        // All-black / all-zero placeholder
    NoSignal,     // Red-on-black NO SIGNAL frame
    Placeholder,  // wbc_web waiting placeholder card
};

const char* frameContentName(FrameContent content);

struct FrameQuality {
    FrameContent content = FrameContent::Image;
    uint64_t fingerprint = 0;  // Sampled content fingerprint for freeze comparison
    bool usable() const { return content == FrameContent::Image; }
};

FrameQuality classifyRgb(const uint8_t* rgb, int width, int height);
FrameQuality classifyYuv(const YuvFrame& frame);
FrameQuality classifyZ16(const uint8_t* z16, int width, int height);

// Per-camera health state (output thread only).
class FrameHealthTracker {
public:
    void reset();
    // Call once per new frame. Pass sourceSeq/deviceTimestamp = 0 if unavailable
    // (disables freeze detection to avoid false positives on static scenes).
    // Returns true if the frame is valid and not frozen.
    bool accept(const FrameQuality& quality, uint64_t sourceSeq, double deviceTimestamp, int64_t nowNs,
                int64_t freezeTimeoutNs);
    FrameContent content() const { return content_; }
    bool frozen() const { return frozen_; }
    uint64_t fingerprint() const { return fingerprint_; }

private:
    bool havePrev_ = false;
    FrameContent content_ = FrameContent::Black;
    uint64_t fingerprint_ = 0;
    uint64_t lastSourceSeq_ = 0;
    double lastDeviceTimestamp_ = 0.0;
    int64_t stallSinceNs_ = 0;
    bool frozen_ = false;
};

}  // namespace nxis
