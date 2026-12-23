#pragma once
// 末端执行器控制。
//
// 每种末端实现统一的接口：
//   - applyTriggers()：手柄 trigger 开合（dex3 / brainco / inspire）；
//   - applyRetargeted()：手势重映射后的关节指令（仅 Dex3 / BrainCo / Inspire 支持）；
//   - applyFsmPreset()：运控切换时的预设姿态；
//   - applyGripperValues()：dex1 / dex1_internal 夹爪的"夹爪值"（手柄 triggerValue 或拇指、食指指尖距离）。
// 指令通过各自的 DDS 话题持续下发（部分末端需要心跳才能保持控制权）。

#include <functional>
#include <memory>
#include <vector>

#include "common/config.h"
#include "hand/hand_retarget.h"
#include "vr/vr_state.h"

namespace wbc::eef {

class HandController {
 public:
  virtual ~HandController() = default;
  // 是否支持手势重映射指令。
  virtual bool supportsRetargeting() const = 0;
  // 手柄 trigger 开合：left / right 取值 [0, 1]。
  virtual void applyTriggers(double left, double right) = 0;
  // 下发手势重映射得到的关节指令。
  virtual void applyRetargeted(hand::HandSide side, const hand::HandCommand& command) = 0;

  // Replay: send recorded end-effector targets (actions.hand_cmd / states.hand_state)
  // directly. Values share the same scale as HandStateMonitor; unsupported effectors ignore.
  virtual void applyReplayTargets(const std::vector<double>& /*targets*/) {}

  // 运控切换时的预设姿态：801 / 802 为行走预设，505 为遥操预设。
  // 具体数值由各末端自己定义（dex3 行走收拢；brainco 行走下发全 0；
  // inspire 行走下发 {900,900,900,900,800,1000}），并不存在"行走一定收拢、遥操一定张开"的统一约定。
  // dex1 / dex1_internal 没有预设：夹爪只按夹爪值控制，XR 数据未就绪时保持当前位置。
  virtual void applyFsmPreset(int fsm_id) = 0;
  // 夹爪值（仅 dex1 / dex1_internal，其余末端为空操作）：left / right 的含义见 GripperValueTracker；
  // left_ready / right_ready 表示该侧数据是否就绪，未就绪时该侧夹爪保持当前位置。
  virtual void applyGripperValues(double left, double right, bool left_ready, bool right_ready) {
    (void)left;
    (void)right;
    (void)left_ready;
    (void)right_ready;
  }
};

// dex1 / dex1_internal 是否按夹爪控制律控制（xr_teleoperate 的 Dex1_1_Gripper_Controller）。
bool isGripperEef(EefType eef);

// 夹爪值的逐侧跟踪（xr_teleoperate 的 left_gripper_value / right_gripper_value）：
//   手柄模式：triggerValue = 10 × (1 − trigger)（10 = 未按，0 = 按到底），手柄在帧里出现才算有效；
//   手势模式：拇指、食指指尖的距离（cm），手部数据出现且追踪质量高（isActive）才算有效。
// 某一侧的输入缺失时沿用该侧最近一次有效的值（与参考实现一致：头显不再上报手柄 / 手部数据时，
// 共享变量保持上一次的值）；从未有过有效输入的一侧视为未就绪，夹爪保持当前位置。
class GripperValueTracker {
 public:
  // 每帧调用一次。streaming 表示 XR 数据是否就绪。
  void update(const vr::VrSnapshot& snapshot, ControlMode mode, bool streaming);
  double left() const { return value_[0]; }
  double right() const { return value_[1]; }
  bool leftReady() const { return ready_[0]; }
  bool rightReady() const { return ready_[1]; }

 private:
  double value_[2] = {0.0, 0.0};
  bool ever_valid_[2] = {false, false};
  bool ready_[2] = {false, false};
};

// 创建末端控制器。eef 为 None 时返回空实现（所有接口均为空操作）。
//   robot：dex1 / dex1_internal 的控制通道——wbc 通过 rt/hand_sdk，g1d / h2d 通过 lowcmd（夹爪电机 31、33）。
//   lowcmd_sink：g1d / h2d 且为夹爪末端时必填，控制器把夹爪值转给它（主循环每周期调用一次，立即返回）。
//     签名与 applyGripperValues 相同。
std::unique_ptr<HandController> createHandController(
    EefType eef, RobotType robot = RobotType::Wbc,
    std::function<void(double, double, bool, bool)> lowcmd_sink = {});

// 末端类型对应的手势重映射类型；不支持手势的末端返回 false。
bool handKindFor(EefType eef, hand::HandKind& kind);

}  // namespace wbc::eef
