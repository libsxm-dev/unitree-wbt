#pragma once

#include <cstdint>

#include "image_id.h"

namespace nxis::wire {

// UDP header offset 21. Legacy packets leave bytes 21..23 as 0.
constexpr std::uint8_t kUncompressed = 0;
constexpr std::uint8_t kDepthZstd = 1;

constexpr bool isDepth(std::uint8_t id) {
    return id == static_cast<std::uint8_t>(ImageId::LeftDepth) ||
           id == static_cast<std::uint8_t>(ImageId::RightDepth) ||
           id == static_cast<std::uint8_t>(ImageId::HeadDepth);
}

constexpr bool isHeadRgb(std::uint8_t id) { return id == static_cast<std::uint8_t>(ImageId::HeadRgb); }

constexpr bool validEncoding(std::uint8_t id, std::uint8_t encoding) {
    return encoding == kUncompressed || (encoding == kDepthZstd && isDepth(id));
}

}  // namespace nxis::wire
