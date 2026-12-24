// 偏航锚定：首帧偏航记为 0，之后输出 offset + 展开后的相对偏航。
//
// 对应旧版 processTeleopPose（reference/wbc_nx/src/main.cpp:1251-1303）：
//   暂停时 setOutputOffset(当前输出偏航)，恢复时 reset() 清空锚点但保留 offset，
//   这样恢复后的第一帧从暂停前的偏航继续，机器人不会突然转向。
//   重新进入遥操时用 resetAll()：锚点与 offset 一起清零，首帧输出偏航为 0。
//   注意：setOutputOffset 之后、reset() 之前如果继续 apply()，输出偏航会平移 yaw。
#include "retarget/yaw_anchor.h"

#include <cmath>

#include "common/logging.h"

namespace wbc::retarget {

namespace {

constexpr const char* kTag = "retarget";

}  // namespace

void YawAnchor::reset() {
  has_anchor_ = false;
  anchor_yaw_ = 0.0;
  rel_unwrapped_ = 0.0;
}

void YawAnchor::resetAll() {
  reset();
  output_offset_ = 0.0;
  output_yaw_ = 0.0;
}

void YawAnchor::setOutputOffset(double yaw) {
  if (!std::isfinite(yaw)) {
    WBC_LOG_WARN(kTag, "输出偏航 {} 无效，忽略", yaw);
    return;
  }
  // offset 是输出偏航的基准：恢复（reset）后下一帧的相对偏航为 0，输出偏航即为 yaw。
  output_offset_ = yaw;
  output_yaw_ = yaw;
}

double YawAnchor::rawYaw(const Quat& q) const {
  return axis_ == Axis::Z ? yawFromQuatZ(q) : yawFromQuatY(q);
}

Quat YawAnchor::yawQuat(double yaw) const {
  return axis_ == Axis::Z ? yawQuatZ(yaw) : yawQuatY(yaw);
}

Quat YawAnchor::apply(const Quat& raw) {
  if (!isFinite(raw)) {
    WBC_LOG_WARN(kTag, "输入姿态含非有限值，返回单位四元数");
    return {};
  }
  const Quat q = normalized(raw);
  const double raw_yaw = rawYaw(q);
  if (!has_anchor_) {
    has_anchor_ = true;
    anchor_yaw_ = raw_yaw;
    rel_unwrapped_ = 0.0;
  } else {
    rel_unwrapped_ = unwrapNear(raw_yaw - anchor_yaw_, rel_unwrapped_);
  }
  output_yaw_ = output_offset_ + rel_unwrapped_;

  // twist-swing 分解：twist 为绕竖直轴的分量，swing = conj(twist) ⊗ q。
  const Quat twist = axis_ == Axis::Z ? normalized({q.w, 0.0, 0.0, q.z})
                                      : normalized({q.w, 0.0, q.y, 0.0});
  const Quat swing = conjugate(twist) * q;
  return normalized(yawQuat(output_yaw_) * swing);
}

}  // namespace wbc::retarget
