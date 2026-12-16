#pragma once
// GMR（General Motion Retargeting）风格的人体 → G1 运动重定向。
//
// 输入：Pico 全身动捕的 24 个关节位姿。
// 输出：
//   - retargetFullBody：36 维机器人状态（根位置、根四元数 wxyz、29 个关节角），
//     对应 505 协议的 _robot 模式；
//   - retargetArms：14 维双臂关节角（左臂 7 + 右臂 7），对应 _arm_loco 模式。
//
// 流程（与 GMR 一致）：
//   1. Pico 坐标（Y-up）变换到机器人坐标（Z-up，x 朝前）；
//   2. 以骨盆为基准按人体身高缩放各关键点；
//   3. 叠加各任务的旋转/位置偏置，并按最低脚底落地；
//   4. 两张任务表依次做逆运动学（先姿态与脚，再位置）。
//
// 配置（缩放表、任务表）取自 GMR 的 ik_configs/xrobot_to_g1.json，见 gmr_config.h。
//
// 冷启动预热：构造或 reset() 之后的第一帧从站立零位求解，与目标差距大，首帧远未收敛，
// 之后几十帧会持续向稳态漂移（实测根偏航约 1 秒漂移 19°）。因此第一帧（全身与手臂各一次）
// 会把常规求解序列重复多轮直到结果不再变化，使首帧即到达稳态。

#include <array>

#include "retarget/g1_model.h"
#include "retarget/ik_solver.h"
#include "vr/vr_state.h"

namespace wbc::retarget {

class GmrRetargeter {
 public:
  // actual_human_height：操作者身高（米），用于修正缩放比例。
  explicit GmrRetargeter(double actual_human_height = 1.75);

  // 丢弃热启动状态，下一帧从站立零位重新求解（下一帧同时启用冷启动预热）。
  void reset();

  // 全身重定向。成功返回 true 并写入 qpos；输入无效或求解失败时返回 false，qpos 保持上一帧。
  bool retargetFullBody(const vr::BodyState& body, std::array<double, G1Model::kQposSize>& qpos);

  // 仅双臂重定向：躯干与下肢固定在站立零位，手臂目标取人体手臂相对骨盆的姿态。
  // 成功返回 true 并写入 arm_joints（左臂 7 + 右臂 7）。
  bool retargetArms(const vr::BodyState& body, std::array<double, 14>& arm_joints);

 private:
  // 人体关键点变换到机器人坐标系后的结果。
  struct HumanKeypoint {
    bool valid = false;
    Vec3 position;
    Quat orientation;
  };
  using HumanTargets = std::array<HumanKeypoint, vr::kBodyJointCount>;

  bool prepareTargets(const vr::BodyState& body, HumanTargets& targets) const;
  bool runTable(const std::vector<IkTask>& tasks, std::array<double, G1Model::kQposSize>& qpos,
                const std::array<bool, G1Model::kDofCount>& active_dofs);

  double scale_ratio_ = 1.0;
  IkSolver solver_;
  std::array<double, G1Model::kQposSize> qpos_{};
  std::array<double, G1Model::kQposSize> arm_qpos_{};
  // 冷启动预热标记：构造或 reset() 后置位，第一帧求解成功后清除。
  // 求解失败（输入无效等）时保持置位，下一帧有效输入仍然预热。
  bool full_body_warmup_pending_ = true;
  bool arms_warmup_pending_ = true;
};

}  // namespace wbc::retarget
