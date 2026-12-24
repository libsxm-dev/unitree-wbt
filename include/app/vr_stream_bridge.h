#pragma once
// 头显视频推流的应用层胶水：把 H2D 双目的两只眼睛拼成 image_server 头部双目那样的一幅 JPEG。

#include <cstdint>
#include <vector>

#include "common/rgb_image.h"

namespace wbc::app {

// H2D 双目：把左右眼两幅 RGB 图像拼成左右并排的一幅（每只眼睛先居中裁剪到 4:3，再双线性缩放到 640×480，
// 共 1280×480，左眼在左、右眼在右，与 image_server 的头部双目帧同尺寸；裁剪而不是拉伸，画面不会变形），
// 再编码成 JPEG（4:2:0）。任一幅为空、尺寸非法或编码失败时返回 false。
// swap_red_blue 为 true（默认）时，为了抵消头显 APP 解码时对红蓝通道的交换
// （见 .cpp 里的 kSwapRedBlueForHeadsetApp），编码前的红蓝通道是预先对调过的；
// 采集用的帧传 false，颜色保持原样。
bool composeHeadStereoJpeg(const wbc::RgbImagePtr& left, const wbc::RgbImagePtr& right,
                           std::vector<uint8_t>& jpeg, bool swap_red_blue = true);

// wbc / g1d 转发 image_server 的头部双目 JPEG：解码后交换红、蓝通道，再按 image_server 的参数
// （质量 100，4:2:0）重新编码成 JPEG，用来抵消头显 APP 解码时的红蓝交换。
// kSwapRedBlueForHeadsetApp 为 false 时原样复制，不解码。解码或编码失败时返回 false。
bool swapRedBlueJpeg(const std::vector<uint8_t>& source, std::vector<uint8_t>& jpeg);

}  // namespace wbc::app
