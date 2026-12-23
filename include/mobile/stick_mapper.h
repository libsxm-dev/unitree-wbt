#pragma once
// 摇杆映射：把 XR 手柄的两个摇杆换算成底盘速度、升降立柱速度与腰部俯仰方向。
//
// 移植自 reference/xr_teleoperate/teleop/utils/instruction_map.py 的 ControlDataMapper
// （XR 手柄分支）。参考实现每个主循环帧（30 Hz）调用一次 update()，低通滤波、
// 加速度限幅都是"每帧"的量；本工程的主循环是 50 Hz，因此 update() 接收本周期
// 的时长 dt，并改用"每秒"的等价量，使行为与帧率无关：
//
//   - 低通系数：alpha = 1 - (1 - 0.15)^(dt * 30)。
//     30 Hz 下每帧 alpha = 0.15；无论帧率是多少，经过 dt 秒后的衰减
//     (1 - alpha)^(1 / dt) 都等于 0.85^30，时间常数约 0.205 s。
//   - 加速度限幅：参考实现每帧最多让目标变化 1.0，这里是每秒 1.0 * 30 = 30，
//     即每周期最多变化 30 * dt。
//
// 腰部只通过俯仰电机（rt/waistpitchcmd）控制，没有腰部偏航关节，因此这里不做
// 任何腰部偏航的映射。
//
// 线程结构：本类不创建线程，由主循环线程每个周期调用一次。

namespace wbc::mobile {

// 摇杆输入，范围 [-1, 1]。非有限值（NaN / Inf）一律按 0 处理。
struct StickInput {
  double lx = 0;  // 左摇杆：前推为正
  double ly = 0;  // 左摇杆：左推为正
  double rx = 0;  // 右摇杆：左推为正
  double ry = 0;  // 右摇杆：前推为正
};

struct StickOutput {
  double chassis_vx = 0;              // 底盘前向速度（m/s），范围 [-0.2, 0.2]，已低通
  double chassis_vyaw = 0;            // 底盘偏航速度（rad/s），范围 [-0.6, 0.6]，已低通
  double lift_speed = 0;              // 升降立柱指令，范围 [-1, 1]，无滤波
  double waist_pitch_direction = 0;  // 腰部俯仰方向：+1 俯身，-1 抬起，0 保持
};

class StickMapper {
 public:
  StickMapper();

  // 滤波器状态清零。
  void reset();

  // 每个主循环周期调用一次。dt 为距离上次调用的时间（秒）。
  // dt 非有限或不大于 0 时按 0 处理（滤波器不前进）；dt 超过 0.1 秒时按 0.1 秒
  // 处理，避免主循环卡顿后输出突然跳变。
  void update(const StickInput& input, double dt, StickOutput& output);

  // 平滑映射：死区 deadzone 之内输出 0；死区之外按五次多项式
  // 6t^5 - 15t^4 + 10t^3（t 为扣除死区后归一化到 [0, 1] 的输入）映射到
  // [out_min, out_max]。value 为正取 out_max，为负取 out_min。
  static double smoothMap(double value, double out_min, double out_max, double deadzone = 0.05);

 private:
  // 一阶低通 + 变化量限幅。state 为当前输出，target 为本周期映射后的目标。
  static double lowPass(double state, double target, double dt);

  // 腰部俯仰方向（+1 / -1 / 0）。
  static double pitchDirection(double rx);

  double vx_ = 0.0;    // 前向速度的低通状态
  double vyaw_ = 0.0;  // 偏航速度的低通状态
};

}  // namespace wbc::mobile
