// 职责：图像编解码与 Base64 工具的实现。
//   - Base64：标准字母表 + '=' 填充；
//   - JPEG：TurboJPEG 3 API。每次调用都新建句柄、出错即销毁，
//           避免头部解析失败后句柄内部状态不复位、连带拒绝后续正常帧；
//   - 16 位 PNG：自写编码器（zlib 压缩），不依赖 OpenCV。

#include "record/image_codec.h"

#include <array>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include <turbojpeg.h>
#include <zlib.h>

#include "common/logging.h"

namespace wbc::record {
namespace {

// 本模块日志的模块标签（WBC_LOG_* 的第一个参数）。
constexpr const char* kLogTag = "record";

// 单幅图像的像素数上限：防止异常 JPEG 头部导致巨量内存分配。
constexpr int64_t kMaxPixels = 64'000'000;

constexpr char kBase64Alphabet[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

// PNG 固定参数。
constexpr uint8_t kPngSignature[8] = {0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A};
constexpr size_t kPngBytesPerSample = 2;  // 16 位灰度
constexpr size_t kPngHeaderBytes = 13;    // IHDR 数据长度
constexpr int kPngFilterCount = 5;
constexpr int kPngCompressionLevel = 3;

void appendBe32(std::vector<uint8_t>& out, uint32_t value) {
  out.push_back(static_cast<uint8_t>(value >> 24));
  out.push_back(static_cast<uint8_t>(value >> 16));
  out.push_back(static_cast<uint8_t>(value >> 8));
  out.push_back(static_cast<uint8_t>(value));
}

// 追加一个 PNG 块：长度 + 类型 + 数据 + CRC32（覆盖类型与数据）。
void appendChunk(std::vector<uint8_t>& out, const char* type, const uint8_t* data, size_t size) {
  appendBe32(out, static_cast<uint32_t>(size));
  const size_t crc_begin = out.size();
  out.insert(out.end(), type, type + 4);
  if (size > 0) {
    out.insert(out.end(), data, data + size);
  }
  uLong crc = crc32(0L, Z_NULL, 0);
  crc = crc32(crc, out.data() + crc_begin, static_cast<uInt>(out.size() - crc_begin));
  appendBe32(out, static_cast<uint32_t>(crc));
}

int paethPredictor(int a, int b, int c) {
  const int p = a + b - c;
  const int pa = std::abs(p - a);
  const int pb = std::abs(p - b);
  const int pc = std::abs(p - c);
  if (pa <= pb && pa <= pc) {
    return a;
  }
  return pb <= pc ? b : c;
}

// PNG 滤波器对当前字节的预测值。a = 左侧，b = 上方，c = 左上方。
int predict(int filter, int a, int b, int c) {
  switch (filter) {
    case 1:
      return a;
    case 2:
      return b;
    case 3:
      return (a + b) / 2;
    case 4:
      return paethPredictor(a, b, c);
    default:
      return 0;
  }
}

// 对一行字节依次尝试 5 种滤波器，选"绝对值之和"最小的一种（并列时取编号小的）。
// 绝对值按有符号 8 位解释，与 PNG 规范推荐的启发式一致。
// prior 为上一行的原始字节；第一行传 nullptr（按全 0 处理）。
int filterRow(const uint8_t* row, const uint8_t* prior, size_t row_bytes,
              std::array<std::vector<uint8_t>, kPngFilterCount>& scratch, uint8_t* out) {
  uint64_t best_sum = UINT64_MAX;
  int best_filter = 0;
  for (int filter = 0; filter < kPngFilterCount; ++filter) {
    std::vector<uint8_t>& candidate = scratch[static_cast<size_t>(filter)];
    uint64_t sum = 0;
    for (size_t i = 0; i < row_bytes; ++i) {
      const bool has_left = i >= kPngBytesPerSample;
      const int a = has_left ? row[i - kPngBytesPerSample] : 0;
      const int b = prior != nullptr ? prior[i] : 0;
      const int c = (has_left && prior != nullptr) ? prior[i - kPngBytesPerSample] : 0;
      const uint8_t value = static_cast<uint8_t>(row[i] - predict(filter, a, b, c));
      candidate[i] = value;
      sum += static_cast<uint64_t>(std::abs(static_cast<int8_t>(value)));
    }
    if (sum < best_sum) {
      best_sum = sum;
      best_filter = filter;
    }
  }
  std::memcpy(out, scratch[static_cast<size_t>(best_filter)].data(), row_bytes);
  return best_filter;
}

// 把 16 位样本按大端顺序展开，供滤波器在字节层面处理。
void toBigEndian(const uint16_t* depth, size_t count, std::vector<uint8_t>& raw) {
  raw.resize(count * kPngBytesPerSample);
  for (size_t i = 0; i < count; ++i) {
    raw[2 * i] = static_cast<uint8_t>(depth[i] >> 8);
    raw[2 * i + 1] = static_cast<uint8_t>(depth[i] & 0xFF);
  }
}

// 逐行滤波：每行 = 1 字节滤波器编号 + 滤波后的字节。
void filterScanlines(const std::vector<uint8_t>& raw, size_t row_bytes, size_t height,
                     std::vector<uint8_t>& filtered) {
  std::array<std::vector<uint8_t>, kPngFilterCount> scratch;
  for (std::vector<uint8_t>& candidate : scratch) {
    candidate.resize(row_bytes);
  }
  filtered.clear();
  filtered.reserve(height * (row_bytes + 1));
  for (size_t y = 0; y < height; ++y) {
    const uint8_t* row = raw.data() + y * row_bytes;
    const uint8_t* prior = y == 0 ? nullptr : row - row_bytes;
    const size_t begin = filtered.size();
    filtered.push_back(0);  // 占位，滤波器编号稍后填入
    filtered.resize(begin + 1 + row_bytes);
    const int filter = filterRow(row, prior, row_bytes, scratch, filtered.data() + begin + 1);
    filtered[begin] = static_cast<uint8_t>(filter);
  }
}

// zlib 压缩（level 3）。失败返回 false。
bool zlibCompress(const std::vector<uint8_t>& input, std::vector<uint8_t>& output) {
  uLongf capacity = compressBound(static_cast<uLong>(input.size()));
  output.resize(capacity);
  const int rc = compress2(output.data(), &capacity, input.data(),
                           static_cast<uLong>(input.size()), kPngCompressionLevel);
  if (rc != Z_OK) {
    WBC_LOG_ERROR(kLogTag, "PNG 压缩失败: zlib 返回 {}", rc);
    return false;
  }
  output.resize(capacity);
  return true;
}

void writeIhdr(std::vector<uint8_t>& png, int width, int height) {
  std::vector<uint8_t> ihdr;
  ihdr.reserve(kPngHeaderBytes);
  appendBe32(ihdr, static_cast<uint32_t>(width));
  appendBe32(ihdr, static_cast<uint32_t>(height));
  ihdr.push_back(16);  // 位深 16
  ihdr.push_back(0);   // 颜色类型 0：灰度
  ihdr.push_back(0);   // 压缩方法 0：zlib
  ihdr.push_back(0);   // 滤波方法 0：自适应滤波
  ihdr.push_back(0);   // 隔行扫描 0：不隔行
  appendChunk(png, "IHDR", ihdr.data(), ihdr.size());
}

}  // namespace

std::string base64Encode(const uint8_t* data, size_t size) {
  std::string out;
  if (data == nullptr || size == 0) {
    return out;
  }
  out.reserve(((size + 2) / 3) * 4);
  for (size_t i = 0; i < size; i += 3) {
    const uint32_t a = data[i];
    const uint32_t b = i + 1 < size ? data[i + 1] : 0;
    const uint32_t c = i + 2 < size ? data[i + 2] : 0;
    const uint32_t value = (a << 16) | (b << 8) | c;
    out.push_back(kBase64Alphabet[(value >> 18) & 0x3F]);
    out.push_back(kBase64Alphabet[(value >> 12) & 0x3F]);
    out.push_back(i + 1 < size ? kBase64Alphabet[(value >> 6) & 0x3F] : '=');
    out.push_back(i + 2 < size ? kBase64Alphabet[value & 0x3F] : '=');
  }
  return out;
}

bool decodeJpeg(const uint8_t* data, size_t size, int& width, int& height,
                std::vector<uint8_t>& rgb) {
  width = 0;
  height = 0;
  rgb.clear();
  if (data == nullptr || size == 0) {
    WBC_LOG_DEBUG(kLogTag, "JPEG 解码失败：输入为空");
    return false;
  }

  tjhandle handle = tj3Init(TJINIT_DECOMPRESS);
  if (handle == nullptr) {
    WBC_LOG_ERROR(kLogTag, "JPEG 解码失败：无法创建 TurboJPEG 句柄");
    return false;
  }

  bool ok = false;
  do {
    if (tj3DecompressHeader(handle, data, size) != 0) {
      break;
    }
    const int jpeg_width = tj3Get(handle, TJPARAM_JPEGWIDTH);
    const int jpeg_height = tj3Get(handle, TJPARAM_JPEGHEIGHT);
    if (jpeg_width <= 0 || jpeg_height <= 0 ||
        static_cast<int64_t>(jpeg_width) * jpeg_height > kMaxPixels) {
      WBC_LOG_DEBUG(kLogTag, "JPEG 尺寸异常: {}x{}", jpeg_width, jpeg_height);
      break;
    }
    rgb.resize(static_cast<size_t>(jpeg_width) * static_cast<size_t>(jpeg_height) * 3);
    if (tj3Decompress8(handle, data, size, rgb.data(), 0, TJPF_RGB) != 0) {
      break;
    }
    width = jpeg_width;
    height = jpeg_height;
    ok = true;
  } while (false);

  if (!ok) {
    WBC_LOG_DEBUG(kLogTag, "JPEG 解码失败: {}", tj3GetErrorStr(handle));
    rgb.clear();
  }
  // 无论成败都销毁句柄：出错后句柄内部状态不复位，下一次调用必须用新句柄。
  tj3Destroy(handle);
  return ok;
}

bool encodeJpeg(const uint8_t* rgb, int width, int height, int quality,
                std::vector<uint8_t>& jpeg) {
  jpeg.clear();
  if (rgb == nullptr || width <= 0 || height <= 0 || quality < 1 || quality > 100 ||
      static_cast<int64_t>(width) * height > kMaxPixels) {
    WBC_LOG_DEBUG(kLogTag, "JPEG 编码失败：参数非法 ({}x{}, quality={})", width, height, quality);
    return false;
  }

  tjhandle handle = tj3Init(TJINIT_COMPRESS);
  if (handle == nullptr) {
    WBC_LOG_ERROR(kLogTag, "JPEG 编码失败：无法创建 TurboJPEG 句柄");
    return false;
  }

  bool ok = false;
  do {
    if (tj3Set(handle, TJPARAM_QUALITY, quality) != 0 ||
        tj3Set(handle, TJPARAM_SUBSAMP, TJSAMP_420) != 0 ||
        tj3Set(handle, TJPARAM_NOREALLOC, 1) != 0) {
      break;
    }
    // 缓冲区按 TurboJPEG 给出的最坏情况分配，并禁止其重新分配，压缩结果直接落在 vector 里。
    const size_t capacity = tj3JPEGBufSize(width, height, TJSAMP_420);
    jpeg.resize(capacity);
    unsigned char* buffer = jpeg.data();
    size_t out_size = capacity;
    if (tj3Compress8(handle, rgb, width, 0, height, TJPF_RGB, &buffer, &out_size) != 0) {
      break;
    }
    jpeg.resize(out_size);
    ok = true;
  } while (false);

  if (!ok) {
    WBC_LOG_DEBUG(kLogTag, "JPEG 编码失败: {}", tj3GetErrorStr(handle));
    jpeg.clear();
  }
  tj3Destroy(handle);
  return ok;
}

bool encodePng16(const uint16_t* depth, int width, int height, std::vector<uint8_t>& png) {
  png.clear();
  if (depth == nullptr || width <= 0 || height <= 0 ||
      static_cast<int64_t>(width) * height > kMaxPixels) {
    WBC_LOG_DEBUG(kLogTag, "PNG 编码失败：参数非法 ({}x{})", width, height);
    return false;
  }

  const size_t row_bytes = static_cast<size_t>(width) * kPngBytesPerSample;
  const size_t sample_count = static_cast<size_t>(width) * static_cast<size_t>(height);

  std::vector<uint8_t> raw;
  toBigEndian(depth, sample_count, raw);

  std::vector<uint8_t> filtered;
  filterScanlines(raw, row_bytes, static_cast<size_t>(height), filtered);

  std::vector<uint8_t> compressed;
  if (!zlibCompress(filtered, compressed)) {
    return false;
  }

  png.reserve(compressed.size() + 64);
  png.insert(png.end(), kPngSignature, kPngSignature + sizeof(kPngSignature));
  writeIhdr(png, width, height);
  appendChunk(png, "IDAT", compressed.data(), compressed.size());
  appendChunk(png, "IEND", nullptr, 0);
  return true;
}

}  // namespace wbc::record
