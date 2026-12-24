// 头显视频推流的应用层胶水：H2D 双目两只眼睛的拼接、缩放与 JPEG 编码。

#include "app/vr_stream_bridge.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstring>

#include "common/logging.h"
#include "record/image_codec.h"

namespace wbc::app {
namespace {

// image_server 的头部双目帧：左右两只眼睛各 640×480，并排成 1280×480。
constexpr int kEyeWidth = 640;
constexpr int kEyeHeight = 480;
// H2D 的画面本身是低码率 H.264 解出来的，JPEG 质量 90 已经看不出差别，包数也更少（WiFi 更稳）。
constexpr int kJpegQuality = 90;

// 头显 APP（UnitreeDataCollector）的 JNI 解码路径在 copyPixelsToBuffer 之后无条件交换红、蓝通道
// （它假定 Android 内存序是 B,G,R,A），而这台头显返回的本来就是 R,G,B,A，结果推流画面红蓝对调。
// APP 源码不能改，所以推给头显的画面都预先把红蓝对调，抵消 APP 的交换：
//   - H2D：合成帧编码前对调；
//   - wbc / g1d：image_server 的 JPEG 解码、对调、再按 image_server 的参数重新编码。
// 采集下来的图像不受影响。APP 修好这个交换之后，把它改回 false。
constexpr bool kSwapRedBlueForHeadsetApp = true;

// 转发 image_server 的头部双目帧时重新编码的质量：与 image_server 一致（100，4:2:0）。
constexpr int kRelayJpegQuality = 100;
// 转发帧解码 / 编码失败时的日志间隔。
constexpr auto kRelayErrorLogInterval = std::chrono::seconds(5);

constexpr const char* kLogTag = "vr_stream";

// 记一次"已按头显 APP 的解码顺序交换红蓝通道"的提示（进程内只记一次）。
void logSwapOnce() {
  static std::atomic<bool> logged{false};
  if (!logged.exchange(true)) {
    WBC_LOG_INFO(kLogTag, "推给头显的画面已按头显 APP 的解码顺序预先交换红蓝通道"
                          "（APP 修好它的红蓝交换后，请把 kSwapRedBlueForHeadsetApp 改回 false）");
  }
}

// 把一幅 RGB 图像居中裁剪到目标宽高比后双线性缩放到 dst（dst_width × dst_height，每像素 3 字节）。
// dst 的行距是 dst_stride 字节：左右眼并排时两只眼睛写进同一幅 1280×480 的画面，
// 行距是整幅画面的行宽（1280×3），每只眼睛只占其中 640 像素宽的一段。
// 源图比例与目标不同时裁掉多出来的边，而不是拉伸，画面不会变形。
void resizeRgb(const wbc::RgbImage& src, uint8_t* dst, size_t dst_stride, int dst_width,
               int dst_height) {
  const int src_width = src.width;
  const int src_height = src.height;
  const size_t src_row = static_cast<size_t>(src_width) * 3;

  // 居中裁剪区域：源图比目标窄（偏高）时裁上下，比目标宽时裁左右。
  const double target_aspect = static_cast<double>(dst_width) / static_cast<double>(dst_height);
  const double source_aspect = static_cast<double>(src_width) / static_cast<double>(src_height);
  int crop_width = src_width;
  int crop_height = src_height;
  int crop_x = 0;
  int crop_y = 0;
  if (source_aspect < target_aspect) {
    crop_height = std::min(src_height, static_cast<int>(std::lround(src_width / target_aspect)));
    crop_y = (src_height - crop_height) / 2;
  } else if (source_aspect > target_aspect) {
    crop_width = std::min(src_width, static_cast<int>(std::lround(src_height * target_aspect)));
    crop_x = (src_width - crop_width) / 2;
  }
  // 快速路径只给"尺寸正好等于目标"的源图：源图宽 1 像素（641×480）时裁剪结果也等于目标，
  // 但一行的字节数比目标列宽多 3 字节，按源行宽拷贝会写进相邻的一列甚至越界。
  if (src_width == dst_width && src_height == dst_height) {
    const size_t row_bytes = static_cast<size_t>(dst_width) * 3;
    for (int y = 0; y < dst_height; ++y) {
      std::memcpy(dst + static_cast<size_t>(y) * dst_stride,
                  src.rgb.data() + static_cast<size_t>(y) * row_bytes, row_bytes);
    }
    return;
  }

  // 目标列到源列的映射只与宽度有关，先算好；行在循环里现算。
  std::vector<int> left(dst_width);
  std::vector<int> right(dst_width);
  std::vector<float> weight(dst_width);
  const float scale_x = static_cast<float>(crop_width) / static_cast<float>(dst_width);
  for (int x = 0; x < dst_width; ++x) {
    const float source = (static_cast<float>(x) + 0.5f) * scale_x - 0.5f;
    const float floored = std::floor(source);
    left[x] = std::clamp(crop_x + static_cast<int>(floored), crop_x, crop_x + crop_width - 1);
    right[x] = std::clamp(crop_x + static_cast<int>(floored) + 1, crop_x, crop_x + crop_width - 1);
    weight[x] = std::clamp(source - floored, 0.0f, 1.0f);
  }

  const float scale_y = static_cast<float>(crop_height) / static_cast<float>(dst_height);
  for (int y = 0; y < dst_height; ++y) {
    const float source = (static_cast<float>(y) + 0.5f) * scale_y - 0.5f;
    const float floored = std::floor(source);
    const int top = std::clamp(crop_y + static_cast<int>(floored), crop_y, crop_y + crop_height - 1);
    const int bottom = std::clamp(crop_y + static_cast<int>(floored) + 1, crop_y, crop_y + crop_height - 1);
    const float weight_y = std::clamp(source - floored, 0.0f, 1.0f);
    const uint8_t* row_top = src.rgb.data() + static_cast<size_t>(top) * src_row;
    const uint8_t* row_bottom = src.rgb.data() + static_cast<size_t>(bottom) * src_row;
    uint8_t* out = dst + static_cast<size_t>(y) * dst_stride;
    for (int x = 0; x < dst_width; ++x) {
      const size_t l = static_cast<size_t>(left[x]) * 3;
      const size_t r = static_cast<size_t>(right[x]) * 3;
      const float weight_x = weight[x];
      for (size_t c = 0; c < 3; ++c) {
        const float upper = static_cast<float>(row_top[l + c]) +
                            (static_cast<float>(row_top[r + c]) - static_cast<float>(row_top[l + c])) * weight_x;
        const float lower = static_cast<float>(row_bottom[l + c]) +
                            (static_cast<float>(row_bottom[r + c]) - static_cast<float>(row_bottom[l + c])) * weight_x;
        out[static_cast<size_t>(x) * 3 + c] =
            static_cast<uint8_t>(std::clamp(upper + (lower - upper) * weight_y + 0.5f, 0.0f, 255.0f));
      }
    }
  }
}

bool validImage(const wbc::RgbImagePtr& image) {
  return image && image->width > 0 && image->height > 0 &&
         image->rgb.size() == static_cast<size_t>(image->width) * static_cast<size_t>(image->height) * 3;
}

}  // namespace

bool composeHeadStereoJpeg(const wbc::RgbImagePtr& left, const wbc::RgbImagePtr& right,
                           std::vector<uint8_t>& jpeg, bool swap_red_blue) {
  if (!validImage(left) || !validImage(right)) {
    return false;
  }
  const int width = kEyeWidth * 2;
  const size_t stride = static_cast<size_t>(width) * 3;
  std::vector<uint8_t> rgb(stride * static_cast<size_t>(kEyeHeight));
  // 左眼写在每行前 640 像素，右眼写在后 640 像素：左右并排（与 image_server 的头部双目帧一致）。
  resizeRgb(*left, rgb.data(), stride, kEyeWidth, kEyeHeight);
  resizeRgb(*right, rgb.data() + static_cast<size_t>(kEyeWidth) * 3, stride, kEyeWidth, kEyeHeight);

  if (swap_red_blue && kSwapRedBlueForHeadsetApp) {
    logSwapOnce();
    for (size_t i = 0; i < rgb.size(); i += 3) {
      std::swap(rgb[i], rgb[i + 2]);
    }
  }
  return record::encodeJpeg(rgb.data(), width, kEyeHeight, kJpegQuality, jpeg);
}

bool swapRedBlueJpeg(const std::vector<uint8_t>& source, std::vector<uint8_t>& jpeg) {
  if (!kSwapRedBlueForHeadsetApp) {
    jpeg = source;  // 不需要对调：原样转发
    return true;
  }
  // 解码缓冲按线程复用：每帧 1280×480×3 字节，不反复分配。
  thread_local std::vector<uint8_t> rgb;
  int width = 0;
  int height = 0;
  if (!record::decodeJpeg(source.data(), source.size(), width, height, rgb) || width <= 0 ||
      height <= 0 || rgb.size() != static_cast<size_t>(width) * static_cast<size_t>(height) * 3) {
    static std::atomic<int64_t> last_log_ms{0};
    const int64_t now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                               std::chrono::steady_clock::now().time_since_epoch())
                               .count();
    int64_t previous = last_log_ms.load();
    if (now_ms - previous >= kRelayErrorLogInterval.count() * 1000 &&
        last_log_ms.compare_exchange_strong(previous, now_ms)) {
      WBC_LOG_WARN(kLogTag, "转发帧解码失败（{} 字节），已跳过这一帧", source.size());
    }
    return false;
  }
  logSwapOnce();
  for (size_t i = 0; i < rgb.size(); i += 3) {
    std::swap(rgb[i], rgb[i + 2]);
  }
  return record::encodeJpeg(rgb.data(), width, height, kRelayJpegQuality, jpeg);
}

}  // namespace wbc::app
