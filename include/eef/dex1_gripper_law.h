#pragma once
// dex1 / dex1_internal 夹爪的控制律，与 reference/xr_teleoperate 的 Dex1_1_Gripper_Controller 和
// G1_29_Arm_Internal_Dex1_Controller 完全一致：
//
//   目标 = interp(夹爪值, [5.0, 7.0], [0.0, 5.40])；该侧数据未就绪时目标 = 当前电机位置；
//   指令 = clip(目标, 实测位置 ± 0.18)；
//   再经加权滑动平均（权重 0.5 / 0.3 / 0.2，窗口 3；与队列里上一条完全相同的样本不重复入队）。
//
// 夹爪值：手柄模式是 triggerValue（10 = 未按，0 = 按到底），手势模式是拇指、食指指尖距离（cm）。
// 电机指令：q = 指令位置，dq = 0，tau = 0，kp = 5.0，kd = 0.05。
//
// 每个控制周期调用一次 step()：参考实现里外走线夹爪是 200 Hz，内走线夹爪随手臂 lowcmd 线程 250 Hz。
// 调用方保证在同一个线程里调用（内部状态不需要加锁）。

#include <algorithm>
#include <cstddef>

namespace wbc::eef {

class Dex1GripperLaw {
 public:
  // 指令最多领先实测位置的角度（rad）。
  static constexpr double kDeltaGripperCmd = 0.18;
  // 夹爪值到电机位置的线性映射区间：夹爪值 [kValueMin, kValueMax] → 电机位置 [kMappedMin, kMappedMax]，
  // 区间外取端点（np.interp 的行为）。
  static constexpr double kValueMin = 5.0;
  static constexpr double kValueMax = 7.0;
  static constexpr double kMappedMin = 0.0;
  static constexpr double kMappedMax = 5.40;
  // 电机增益。
  static constexpr double kKp = 5.0;
  static constexpr double kKd = 0.05;

  // 夹爪值 → 目标电机位置。
  static double interpolate(double value) {
    if (!(value > kValueMin)) {
      return kMappedMin;  // 含 NaN
    }
    if (value >= kValueMax) {
      return kMappedMax;
    }
    return kMappedMin + (value - kValueMin) / (kValueMax - kValueMin) * (kMappedMax - kMappedMin);
  }

  // 一个控制周期：输入左右夹爪值、两侧数据是否就绪、当前电机位置，输出左右指令位置。
  // 某一侧未就绪时，该侧目标 = 当前电机位置（保持不动），不影响另一侧。
  void step(double left_value, double right_value, bool left_ready, bool right_ready,
            double left_state, double right_state, double& left_cmd, double& right_cmd) {
    const double clipped[2] = {left_ready ? limit(interpolate(left_value), left_state) : left_state,
                               right_ready ? limit(interpolate(right_value), right_state) : right_state};
    addData(clipped);
    left_cmd = filtered_[0];
    right_cmd = filtered_[1];
  }

 private:
  static constexpr std::size_t kWindow = 3;
  static constexpr double kWeights[kWindow] = {0.5, 0.3, 0.2};

  static double limit(double target, double state) {
    return std::clamp(target, state - kDeltaGripperCmd, state + kDeltaGripperCmd);
  }

  // 加权滑动平均：队列不满时直接取最新一条；满 3 条后输出 0.5 × 最新 + 0.3 × 前一条 + 0.2 × 再前一条。
  void addData(const double data[2]) {
    if (count_ > 0 && data[0] == queue_[count_ - 1][0] && data[1] == queue_[count_ - 1][1]) {
      return;  // 与上一条完全相同：不入队，滤波结果保持不变
    }
    if (count_ == kWindow) {
      for (std::size_t i = 1; i < kWindow; ++i) {
        queue_[i - 1][0] = queue_[i][0];
        queue_[i - 1][1] = queue_[i][1];
      }
      --count_;
    }
    queue_[count_][0] = data[0];
    queue_[count_][1] = data[1];
    ++count_;
    if (count_ < kWindow) {
      filtered_[0] = data[0];
      filtered_[1] = data[1];
      return;
    }
    for (int side = 0; side < 2; ++side) {
      double sum = 0.0;
      for (std::size_t i = 0; i < kWindow; ++i) {
        sum += kWeights[kWindow - 1 - i] * queue_[i][side];  // 最新的样本权重最大
      }
      filtered_[side] = sum;
    }
  }

  double queue_[kWindow][2] = {};
  std::size_t count_ = 0;
  double filtered_[2] = {0.0, 0.0};
};

}  // namespace wbc::eef
