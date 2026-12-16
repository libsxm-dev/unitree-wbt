#pragma once
// 图像编解码与 Base64 工具。
//
//   - JPEG 解码 / 编码：基于 TurboJPEG，用于把头部双目图拆成左右两幅；
//   - 16 位 PNG 编码：基于 zlib，无损保存 Z16 深度图；
//   - Base64：图像数据在数据集 JSON 中的存储形式。

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace wbc::record {

// 标准 Base64 编码（含 '=' 填充）。
std::string base64Encode(const uint8_t* data, size_t size);

// 解码 JPEG，输出 RGB 三通道像素（每像素 3 字节，行优先）。失败返回 false。
bool decodeJpeg(const uint8_t* data, size_t size, int& width, int& height,
                std::vector<uint8_t>& rgb);

// 把 RGB 三通道像素编码为 JPEG。quality 取值 1~100。失败返回 false。
bool encodeJpeg(const uint8_t* rgb, int width, int height, int quality,
                std::vector<uint8_t>& jpeg);

// 把 16 位单通道深度图编码为 16 位 PNG（无损，大端存储，符合 PNG 规范）。失败返回 false。
bool encodePng16(const uint16_t* depth, int width, int height, std::vector<uint8_t>& png);

}  // namespace wbc::record
