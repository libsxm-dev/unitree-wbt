#pragma once
// lowcmd 手臂控制：独立线程以 250 Hz 向 rt/lowcmd 发布 unitree_hg LowCmd_。
//
// 与 reference/xr_teleoperate 的 G1_29_ArmController / H2_ArmController 相同的部分：
//   - 只对受控电机写入 mode=1、q、dq=0、tau（重力前馈）、kp、kd；
//   - 每个周期按实测关节角做速度限幅：max|Δ| ≤ 速度上限 × control_dt（整组缩放）；
//     手臂与头部分别成组，各用自己的速度上限；
//   - 指令带 CRC，mode_machine 取自 lowstate。
// 为了安全而不同的部分：
//   - 不向未受控的电机写任何指令（mode 保持 0），参考实现会把全部 35 个电机锁在启动角度；
//   - 状态超过 stale_state_ms 没有更新时停止下发；
//   - 目标含非有限值时改为保持当前位置，并且不下发力矩。
// 夹爪（gripper_motors 非空时）与参考实现的 G1_29_Arm_Internal_Dex1_Controller 相同：
//   每个周期按夹爪控制律（见 eef/dex1_gripper_law.h）算出指令位置，写入夹爪电机。
//
// 线程：
//   - 发布线程（250 Hz）：取目标、限幅、写 lowcmd；
//   - 调用方线程（50 Hz 主循环）：setArmTarget / setHeadTarget / 读状态，全部立即返回。

#include <array>
#include <chrono>
#include <memory>
#include <vector>

#include "manip/arm_model.h"
#include "robot/robot_state.h"

namespace wbc::manip {

struct ArmControllerConfig {
  // 14 个手臂电机（G1D / H2D 都是 15..28，顺序即手臂关节顺序）。
  std::vector<int> arm_motors;
  // 头部电机（H2D：29 俯仰、30 偏航；G1D 留空）。
  std::vector<int> head_motors;
  // 夹爪电机（dex1 / dex1_internal：31 左手、33 右手；不用 lowcmd 控制夹爪时留空）。
  // 填两个电机时，发布线程按 xr_teleoperate 的夹爪控制律每个周期计算指令位置并写入这两个电机，
  // 增益取下面 kp / kd 里对应电机的值，dq、tau 为 0。
  std::vector<int> gripper_motors;
  // 每个电机的增益；未受控的电机保持 0。
  std::array<double, robot::kMotorCount> kp{};
  std::array<double, robot::kMotorCount> kd{};
  double control_dt = 1.0 / 250.0;    // 发布周期（秒）
  double velocity_limit = 30.0;       // 手臂关节速度上限（rad/s）
  double head_velocity_limit = 20.0;  // 头部关节速度上限（rad/s）；H2.urdf 的额定速度是 10，见 kHeadVelocityLimit
  int state_timeout_ms = 5000;      // 等待首帧状态的最长时间
  int stale_state_ms = 200;         // 状态超过这个时间没有更新就停止下发
};

class ArmController {
 public:
  // 配置非法时抛出 std::invalid_argument。
  ArmController(const ArmControllerConfig& config, const robot::RobotStateMonitor& robot_state);
  ~ArmController();  // 调用 stop()

  ArmController(const ArmController&) = delete;
  ArmController& operator=(const ArmController&) = delete;

  // 等待首帧状态、记录启动姿态并启动发布线程。失败返回 false 并已记日志。
  bool start();
  // 停止发布线程（幂等）。停止后不再下发任何指令。
  void stop();
  bool running() const;

  // 设置手臂目标（14 个关节角与重力前馈力矩）。立即返回。
  void setArmTarget(const std::array<double, kArmDof>& q, const std::array<double, kArmDof>& tau_ff);
  // 设置头部目标（俯仰、偏航，rad）。立即返回。
  void setHeadTarget(double pitch, double yaw);
  // 设置夹爪值（xr_teleoperate 的 left_gripper_value / right_gripper_value）与两侧数据是否就绪。
  // 仅在 gripper_motors 非空时有效；立即返回，发布线程在下一个周期取走。
  void setGripperValues(double left, double right, bool left_ready, bool right_ready);

  // 下发一次"全零"lowcmd：所有电机的 mode、q、dq、tau、kp、kd 都是 0。之后停止下发，
  // 直到再次调用 setArmTarget / setHeadTarget。立即返回。用于 VR 端退出遥操时释放关节。
  // gripper_motors 非空时夹爪电机也在全零指令里，一起释放；释放期间夹爪值照常记录但不生效。
  void release();

  // 最新状态（CRC 校验通过）。尚未收到有效状态时返回 false。
  bool currentArmQ(std::array<double, kArmDof>& q) const;
  bool currentArmDq(std::array<double, kArmDof>& dq) const;
  bool currentMotorQ(int motor, double& q) const;

  // 启动时记录的姿态。
  const std::array<double, kArmDof>& startupArmQ() const;
  std::array<double, 2> startupHeadQ() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wbc::manip
