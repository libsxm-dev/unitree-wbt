#pragma once
// 机器人状态订阅：运控状态、关节位置、里程计、电池电量。

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>

namespace wbc::robot {

// rt/lowstate 的电机数量（hg LowState_ / LowCmd_ 固定 35 个槽位）。
constexpr int kMotorCount = 35;
// 一个 IMU 的 13 维数据，顺序与 hg IMUState_ 一致：
// 四元数 4（0-3）、陀螺仪 3（4-6）、加速度计 3（7-9）、欧拉角 3（10-12）。
constexpr int kImuDims = 13;
using ImuSample = std::array<double, kImuDims>;

// rt/lowstate 的一帧快照。只接受 CRC 校验通过的数据：
// lowcmd 控制建立在这些数值上，损坏的状态帧必须丢弃。
struct LowStateSnapshot {
  int mode_machine = 0;
  std::array<double, kMotorCount> q{};
  std::array<double, kMotorCount> dq{};
  std::array<uint32_t, kMotorCount> motor_state{};
  std::chrono::steady_clock::time_point received_at{};
};

class RobotStateMonitor {
 public:
  RobotStateMonitor();
  ~RobotStateMonitor();
  RobotStateMonitor(const RobotStateMonitor&) = delete;
  RobotStateMonitor& operator=(const RobotStateMonitor&) = delete;

  // 当前运控状态编号（rt/sportmodestate）。尚未收到数据时返回 std::nullopt。
  std::optional<int> fsmId() const;

  // 29 个关节的当前位置（rt/lowstate 的 motor_state[0..28].q）。未收到数据返回 false。
  bool jointPositions(std::array<double, 29>& q) const;

  // 里程计（rt/odommodestate）：位置 3 维 + 姿态四元数 4 维 (w, x, y, z)。
  // 未收到数据返回 false。
  bool odometry(std::array<double, 7>& position_quaternion) const;

  // 电池电量百分比（rt/lf/bmsstate 的 soc，0~100）。尚未收到数据时返回 std::nullopt。
  std::optional<int> batteryLevel() const;

  // 全部 35 个电机的最新状态（CRC 校验通过）。尚未收到有效数据时返回 false。
  bool lowStateSnapshot(LowStateSnapshot& out) const;
  // 骨盆 IMU（rt/lowstate 的 imu_state，只取 CRC 校验通过的帧）。尚未收到有效数据时返回 false。
  bool pelvisImu(ImuSample& out) const;
  // 躯干 IMU（rt/secondary_imu）。尚未收到数据时返回 false。
  bool torsoImu(ImuSample& out) const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wbc::robot
