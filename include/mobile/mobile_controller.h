#pragma once
// G1D / H2D 下半身控制：底盘、升降立柱与腰部俯仰。
//
// 移植自 reference/xr_teleoperate/teleop/robot_control/mobile_control.py 的
// G1D_Mobile_Lift_Controller 与 G1D_Mobile_Waist_Pitch_Controller。
//
// 话题：
//   - 底盘速度   发布 rt/cmd_vel_no_limit（Twist_，只写 linear.x 与 angular.z）
//                订阅 rt/slamware_ros_sdk_server_node/odom（Odometry_ 的 twist.twist）
//   - 升降立柱   发布 rt/cmd_hispeed（Point32_，只写 z）
//                订阅 rt/hispeed_state（Point32_，y 为高度 m，z 为速度）
//   - 腰部俯仰   发布 rt/waistpitchcmd（MotorCmd_），订阅 rt/waistpitchstate（MotorState_.q）
//
// 线程结构：
//   - 底盘 / 立柱线程：按 publish_fps（默认 30 Hz）周期发布两个指令；
//   - 腰部俯仰线程：按 waist_pitch_fps（默认 200 Hz）周期发布关节指令；
//   - 订阅回调线程：由 SDK 管理，回调里只做"加锁、拷贝、返回"；
//   - 主循环线程：调用 setXxx() 写目标（原子量，立即返回），调用状态快照读数。
//   三个指令话题的发布互相独立，每个发布者只被一个线程使用。
//
// 与参考实现的两处有意差异：
//   1. 参考实现退出时不处理底盘与立柱；这里 stop() 会先发若干周期零指令再停线程；
//   2. 腰部俯仰不做重力补偿（tau = 0）；MobileConfig::waist_pitch_tau_ff 回调保留，
//      调用方不设置时 tau = 0。
//
// 所有公开方法都不会抛出异常：DDS 通道创建失败、线程创建失败都只记日志，
// 并让 start() 返回 false。必须在 wbc::robot::initializeDds() 之后调用 start()。

#include <array>
#include <functional>
#include <memory>

namespace wbc::mobile {

struct MobileConfig {
  bool chassis = true;                     // false：只有升降立柱（reference 的 base_type="lift"）
  bool waist_pitch = true;                 // 是否控制腰部俯仰
  bool return_waist_pitch_on_stop = true;  // stop() 时把腰部俯仰抬回 0
  double publish_fps = 30.0;               // 底盘 / 立柱指令发布频率
  double waist_pitch_fps = 200.0;          // 腰部俯仰指令发布频率
  double waist_pitch_max = 2.3562;         // 腰部俯仰最大角度（rad）：G1D 为 2.3562；H2D 由调用方传 2.0
  // 指令最多领先实测角度的量（rad）：控制器能给出的最大力矩是 kp × 该值。不做重力补偿时，
  // 躯干靠位置误差撑住，该值要大于"最大重力矩 / kp"。默认 0.10；H2D 由调用方传 0.20。
  double waist_pitch_lead = 0.10;
  int state_timeout_ms = 5000;             // 等待各状态话题首帧的最长时间
  // 腰部俯仰重力前馈（N·m），可为空。为空时 tau = 0。
  // 由腰部俯仰线程在每次发布前调用（200 Hz），因此回调必须很快返回、不得阻塞；
  // 回调捕获的对象必须在控制器析构之后才失效。回调抛异常或返回非有限值时按 0 处理。
  std::function<double()> waist_pitch_tau_ff;
};

class MobileController {
 public:
  explicit MobileController(const MobileConfig& config);
  ~MobileController();  // 调用 stop()
  MobileController(const MobileController&) = delete;
  MobileController& operator=(const MobileController&) = delete;

  // 创建订阅 / 发布通道，等待各已启用状态话题的首帧（最多 state_timeout_ms），
  // 然后启动发布线程。失败返回 false 并已记日志（通道与线程都已清理，可再次调用）。
  // 已在运行时返回 true。
  bool start();

  // 幂等。收尾顺序：
  //   1. 底盘与立柱立即改发零指令，连续发 3 个发布周期后该线程退出；
  //   2. 腰部俯仰（config.waist_pitch 为 true 时）：
  //      return_waist_pitch_on_stop 为 true 则先抬起直到 |q| < 0.05 rad（最多 6 s），
  //      否则只释放方向；随后保持 0.1 s 让线程发出稳定后的指令，再停线程；
  //   3. 关闭全部通道。
  void stop();

  bool running() const;

  // 请求强制收尾：stop() 里腰部俯仰回零的等待立即结束（第二个 Ctrl+C）。
  void requestAbort();

  // 线程安全、立即返回（只是把目标写进原子量）。非有限值按 0 处理。
  // 主循环每个周期都应调用下面三个设置函数：超过 300 ms 没有任何调用时，
  // 底盘与立柱按零指令下发、腰部俯仰停止，避免主循环卡顿后机器人一直按最后的指令运动。
  void setLiftSpeed(double speed);                 // [-1, 1]，超出范围时钳位
  void setChassisVelocity(double vx, double vyaw);  // m/s，rad/s
  void setWaistPitchDirection(double direction);   // > 0.5 俯身，< -0.5 抬起，其余保持

  // 状态快照（线程安全）。尚未收到对应状态时返回 false / 0。
  bool hasLiftState() const;
  double liftHeight() const;    // m
  double liftVelocity() const;  // m/s

  bool hasChassisState() const;
  std::array<double, 2> chassisVelocity() const;  // [x_vel, yaw_vel]

  bool hasWaistPitchState() const;
  double waistPitchQ() const;         // 实测角度（rad）
  double waistPitchCommand() const;   // 最近一次发布的指令角度（rad）

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wbc::mobile
