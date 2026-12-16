#pragma once
// 偏航锚定：让输出的根姿态偏航从 0 开始并连续变化。
//
// 旧版遥操作在进入 505 时把第一帧的偏航记为 0，之后只输出相对偏航；
// 暂停时记住当前输出偏航，恢复后从该偏航继续，避免机器人突然转向。

#include "common/math.h"

namespace wbc::retarget {

class YawAnchor {
 public:
  // Z：Z-up 坐标系（机器人根姿态）；Y：Y-up 坐标系（SMPL 全局旋转）。
  enum class Axis { Z, Y };

  explicit YawAnchor(Axis axis) : axis_(axis) {}

  // 重新锚定：下一帧的偏航作为 0。输出偏航基准（output_offset_）保留，
  // 用于"暂停 → 恢复"时从暂停前的偏航继续。
  void reset();

  // 完全复位：锚点与输出偏航基准都清零，下一帧的输出偏航从 0 开始。
  // 用于"重新进入遥操"（与旧版 resetYawState 一致）。
  void resetAll();

  // 把输出偏航设置为指定值（暂停时使用）。
  void setOutputOffset(double yaw);

  // 当前输出偏航。
  double outputYaw() const { return output_yaw_; }

  // 输入原始姿态，返回偏航锚定后的姿态（摆动部分保持不变）。
  Quat apply(const Quat& raw);

 private:
  double rawYaw(const Quat& q) const;
  Quat yawQuat(double yaw) const;

  Axis axis_;
  bool has_anchor_ = false;
  double anchor_yaw_ = 0.0;      // 首帧偏航
  double rel_unwrapped_ = 0.0;   // 相对首帧的展开偏航
  double output_offset_ = 0.0;   // 输出偏航的基准
  double output_yaw_ = 0.0;      // 最近一次输出偏航
};

}  // namespace wbc::retarget
