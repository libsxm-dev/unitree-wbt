#pragma once
// 机器人状态订阅：运控状态、关节位置、里程计、电池电量。

#include <array>
#include <memory>
#include <optional>

namespace wbc::robot {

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

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wbc::robot
