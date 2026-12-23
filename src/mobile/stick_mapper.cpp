// 职责：摇杆映射（ControlDataMapper 的移植）。
//
// 只做数值换算，不创建线程、不访问 DDS：主循环每个周期调用一次 update()，
// 得到底盘速度、升降立柱指令与腰部俯仰方向。

#include "mobile/stick_mapper.h"

#include <algorithm>
#include <cmath>

namespace wbc::mobile {
namespace {

// 死区：|value| 小于它时输出 0。
constexpr double kDeadZone = 0.05;

// 各输出的满量程。
constexpr double kChassisVxMax = 0.2;    // m/s
constexpr double kChassisVyawMax = 0.6;  // rad/s
constexpr double kLiftMax = 1.0;         // 立柱指令

// 参考实现（30 Hz、每帧调用一次）的参数；这里换算成"每秒"的等价量。
constexpr double kReferenceFps = 30.0;
constexpr double kReferenceAlpha = 0.15;     // 每帧低通系数
constexpr double kReferenceMaxAccel = 1.0;   // 每帧目标变化量上限

// dt 的上限（秒）：主循环卡顿后不追赶，避免输出突然跳变。
constexpr double kMaxDt = 0.1;

// 腰部俯仰方向的摇杆阈值：|rx| 不小于它才认为摇杆被推到了头。
constexpr double kWaistPitchStickThreshold = 0.5;
// 方向与符号：右摇杆向右推（rx < 0，StickInput 约定左推为正）时俯身，向左推时抬起。
// 这个方向约定来自需求文档，尚未在真机上确认：上机前必须先验证哪一侧对应俯身，
// 若相反只需交换下面两个常量。
constexpr double kWaistPitchBend = 1.0;
constexpr double kWaistPitchRaise = -1.0;

// 非有限值（NaN / Inf）一律按 0 处理。
double finiteOrZero(double value) {
  return std::isfinite(value) ? value : 0.0;
}

}  // namespace

StickMapper::StickMapper() = default;

void StickMapper::reset() {
  vx_ = 0.0;
  vyaw_ = 0.0;
}

void StickMapper::update(const StickInput& input, double dt, StickOutput& output) {
  dt = std::clamp(finiteOrZero(dt), 0.0, kMaxDt);

  const double vx_target = smoothMap(input.lx, -kChassisVxMax, kChassisVxMax, kDeadZone);
  const double vyaw_target = smoothMap(input.ly, -kChassisVyawMax, kChassisVyawMax, kDeadZone);
  vx_ = lowPass(vx_, vx_target, dt);
  vyaw_ = lowPass(vyaw_, vyaw_target, dt);

  output.chassis_vx = vx_;
  output.chassis_vyaw = vyaw_;
  output.lift_speed = smoothMap(input.ry, -kLiftMax, kLiftMax, kDeadZone);
  output.waist_pitch_direction = pitchDirection(input.rx);
}

double StickMapper::smoothMap(double value, double out_min, double out_max, double deadzone) {
  value = finiteOrZero(value);
  if (std::fabs(value) < deadzone) {
    return 0.0;
  }
  if (deadzone >= 1.0) {
    return 0.0;  // 死区覆盖了整个输入范围（此时下面的归一化会除以 0）
  }
  const double t =
      std::clamp((std::fabs(value) - deadzone) / (1.0 - deadzone), 0.0, 1.0);
  // 6t^5 - 15t^4 + 10t^3，按 t 的幂次展开以减少乘法次数。
  const double smooth = t * t * t * (t * (t * 6.0 - 15.0) + 10.0);
  return smooth * (value > 0 ? out_max : out_min);
}

double StickMapper::lowPass(double state, double target, double dt) {
  // 与帧率无关的低通系数：经过 dt 秒后的衰减恒为 0.85^30。
  const double alpha = 1.0 - std::pow(1.0 - kReferenceAlpha, dt * kReferenceFps);
  // 与帧率无关的变化量限幅：每秒 1.0 * 30。
  const double max_delta = kReferenceMaxAccel * kReferenceFps * dt;
  const double delta = std::clamp(target - state, -max_delta, max_delta);
  // 参考实现里 _last_value 与 _value 每帧都写成同一个值，因此等价于 state + alpha * delta。
  return state + alpha * delta;
}

double StickMapper::pitchDirection(double rx) {
  rx = finiteOrZero(rx);
  if (rx < -kWaistPitchStickThreshold) {
    return kWaistPitchBend;  // 向右推：俯身
  }
  if (rx > kWaistPitchStickThreshold) {
    return kWaistPitchRaise;  // 向左推：抬起
  }
  return 0.0;
}

}  // namespace wbc::mobile
