// Planar YUV (full-range JPEG YCbCr) buffer.
// Keeps the pipeline in YUV domain (MJPEG decode -> row-copy stitch -> JPEG encode)
// to avoid redundant RGB<->YUV conversions.
#pragma once

#include <cstdint>
#include <vector>

namespace nxis {

class YuvFrame {
public:
    // Chroma subsampling shifts: 444 -> (0,0), 422 -> (1,0), 420 -> (1,1), 440 -> (0,1).
    // Uses TurboJPEG TJSAMP_* values; returns false for unsupported formats.
    static bool chromaShift(int subsamp, int& hShift, int& vShift);

    // Allocates planes. Supports TJSAMP_444 / TJSAMP_422 / TJSAMP_420; width (422/420)
    // and height (420) must be even. Returns false on failure.
    bool allocate(int width, int height, int subsamp);

    int width() const { return width_; }
    int height() const { return height_; }
    int subsamp() const { return subsamp_; }
    int hShift() const { return hShift_; }
    int vShift() const { return vShift_; }

    int planeWidth(int i) const { return i == 0 ? width_ : width_ >> hShift_; }
    int planeHeight(int i) const { return i == 0 ? height_ : height_ >> vShift_; }
    int stride(int i) const { return planeWidth(i); }  // Tightly packed rows

    uint8_t* plane(int i) { return planes_[i].data(); }
    const uint8_t* plane(int i) const { return planes_[i].data(); }

    // Fills frame with black (Y=0, U=V=128).
    void fillBlack();

private:
    int width_ = 0;
    int height_ = 0;
    int subsamp_ = -1;
    int hShift_ = 0;
    int vShift_ = 0;
    std::vector<uint8_t> planes_[3];
};

}  // namespace nxis
