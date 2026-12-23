#pragma once
// RGB 图像的公共类型：各模块之间传递解码后的图像时使用。

#include <cstdint>
#include <memory>
#include <vector>

namespace wbc {

// 一幅 RGB 图像：每像素 3 字节（R、G、B），行优先，无填充。
struct RgbImage {
  int width = 0;
  int height = 0;
  std::vector<uint8_t> rgb;
};

// 只读共享指针：采集器与视频接收模块之间零拷贝传递图像。
using RgbImagePtr = std::shared_ptr<const RgbImage>;

}  // namespace wbc
