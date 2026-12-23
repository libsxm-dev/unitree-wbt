#pragma once
// Unitree hg 状态 / 指令帧（LowState_ / LowCmd_）的 CRC。
//
// 算法：把帧按 32 位字（主机字节序）依次送入 MSB 优先的 CRC-32，
// 多项式 0x04c11db7，初值 0xFFFFFFFF，不做最终异或；
// 帧末尾的最后一个字是 crc 字段本身，不参与计算。

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace wbc::robot {

// 计算帧的 CRC。size_bytes 必须是 4 的倍数且不小于 8。
inline uint32_t frameCrc(const void* frame, size_t size_bytes) {
  const size_t words = size_bytes / 4 - 1;
  const auto* bytes = static_cast<const uint8_t*>(frame);
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < words; ++i) {
    uint32_t word = 0;
    std::memcpy(&word, bytes + i * 4, sizeof(word));
    uint32_t bit = 1u << 31;
    for (int j = 0; j < 32; ++j) {
      crc = (crc & 0x80000000u) ? ((crc << 1) ^ 0x04c11db7u) : (crc << 1);
      if (word & bit) {
        crc ^= 0x04c11db7u;
      }
      bit >>= 1;
    }
  }
  return crc;
}

}  // namespace wbc::robot
