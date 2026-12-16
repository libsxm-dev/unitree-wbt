#pragma once
// 深度数据在数据集中的存储格式约定。
//
// depths 条目的 data 是 base64，encoding 字段说明这份字节该怎么解读（两种 encoding 并存，
// 采集器按 image_server 广播的格式逐帧自动选择）：
//   - "png" ：image_server 发来的是未压缩的原始 Z16（帧长恰为 kRawDepthBytes），采集器用
//             encodePng16 编码成 16 位无损 PNG（640x480，单通道，大端存储）；
//   - "zstd"：image_server 发来的是 zstd 压缩帧（开头 4 字节为 kZstdMagic），采集器原样保存
//             zstd 字节，不解压、不重编码。
// 两种 encoding 解码后都是 640x480 个 uint16 小端（单位 0.1 mm），共 kRawDepthBytes 字节。
//
// 占位帧（某一帧过期、缺失、无效或编码失败时替代真实深度）按该路流的形式选择：
//   - 该路流"出现过 zstd 帧"（粘性标志：采样线程在录制中快照到过以 kZstdMagic 开头的帧就置位，
//     之后不再清除）→ 全 0 的 zstd 帧 kZeroDepthZstdBase64，encoding 为 "zstd"；
//   - 否则（未压缩流，或只收到过长度不符的帧）→ 全 0 的 16 位 PNG，encoding 为 "png"。
// 粘性标志在采样线程取图像快照时更新，随帧传给写盘线程；未录制 / 暂停期间收到、并在被采样到
// 之前就已过期的 zstd 帧不会置位（该路此后的占位帧仍是全 0 的 PNG）。
//
// 是否写某个键按"该路深度流自采集器启动以来是否收到过完整帧"判断（跨 episode 累计）：
// 从未收到过的一路不写键；中途才出现的一路，键从出现的那一帧起才有，之后不再消失。
//
// 机器人上实际运行的 image_server 发的是 zstd 压缩帧（每帧约 13~16 万字节）；
// reference/image_server 发的是未压缩的原始 Z16，两种都兼容。

#include <cstddef>
#include <cstdint>

namespace wbc::record {

constexpr int kDepthWidth = 640;
constexpr int kDepthHeight = 480;
constexpr int kDepthChannels = 1;

// 一帧未压缩深度（640x480 个 uint16 小端）的字节数：614400。
constexpr size_t kRawDepthBytes =
    static_cast<size_t>(kDepthWidth) * static_cast<size_t>(kDepthHeight) * 2;

// zstd 帧的标识：帧的前 4 个字节（小端 0xFD2FB528）。
constexpr uint8_t kZstdMagic[4] = {0x28, 0xB5, 0x2F, 0xFD};

// 全 0 深度占位帧（zstd 形式）：614400 个 0 字节经 zstd level 3 压缩后的帧（38 字节）的 base64。
// 生成方法（Python）：
//   import base64, zstandard
//   base64.b64encode(zstandard.ZstdCompressor(level=3).compress(bytes(614400)))
// 解压后是 614400 个 0 字节。只用于"出现过 zstd 帧"的深度流；全 0 的 PNG 占位帧由采集器
// 首次使用时用 encodePng16 现场编码并缓存。
constexpr const char* kZeroDepthZstdBase64 = "KLUv/aAAYAkAVAAAEAAAAQD7/znAAgIAEAACABAAAgAQAAMACwA=";

}  // namespace wbc::record
