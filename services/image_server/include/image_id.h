// UDP packet header image_id field identifying each camera stream.
#pragma once

#include <cstdint>

namespace nxis {

enum class ImageId : uint8_t {
    HeadStereo = 0x01,  // head_camera side-by-side stereo image
    LeftRgb = 0x02,     // left_camera RGB
    LeftDepth = 0x03,   // left_camera depth (RealSense only)
    RightRgb = 0x04,    // right_camera RGB
    RightDepth = 0x05,  // right_camera depth (RealSense only)
    // Head D435i RGB and depth (only when head_camera_type=realsense).
    // Kept separate from 0x01 (1280x480 side-by-side stereo) so legacy receivers ignore unknown IDs.
    HeadRgb = 0x06,
    HeadDepth = 0x07,
};

inline const char* imageIdName(uint8_t id) {
    switch (id) {
        case static_cast<uint8_t>(ImageId::HeadStereo): return "head";
        case static_cast<uint8_t>(ImageId::LeftRgb): return "left_rgb";
        case static_cast<uint8_t>(ImageId::LeftDepth): return "left_depth";
        case static_cast<uint8_t>(ImageId::RightRgb): return "right_rgb";
        case static_cast<uint8_t>(ImageId::RightDepth): return "right_depth";
        case static_cast<uint8_t>(ImageId::HeadRgb): return "head_rgb";
        case static_cast<uint8_t>(ImageId::HeadDepth): return "head_depth";
        default: return "unknown";
    }
}

}  // namespace nxis
