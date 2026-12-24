// UDP packet header image_id field identifying each camera stream.
#pragma once

#include <cstdint>

namespace nxis {

enum class ImageId : uint8_t {
    HeadStereo = 0x01,  // head_camera side-by-side stereo image (or D435i RGB -> color_0)
    LeftRgb = 0x02,     // left_camera RGB
    LeftDepth = 0x03,   // left_camera depth (RealSense only)
    RightRgb = 0x04,    // right_camera RGB
    RightDepth = 0x05,  // right_camera depth (RealSense only, or D435i depth -> depth_1)
};

inline const char* imageIdName(uint8_t id) {
    switch (id) {
        case static_cast<uint8_t>(ImageId::HeadStereo): return "head";
        case static_cast<uint8_t>(ImageId::LeftRgb): return "left_rgb";
        case static_cast<uint8_t>(ImageId::LeftDepth): return "left_depth";
        case static_cast<uint8_t>(ImageId::RightRgb): return "right_rgb";
        case static_cast<uint8_t>(ImageId::RightDepth): return "right_depth";
        default: return "unknown";
    }
}

}  // namespace nxis
