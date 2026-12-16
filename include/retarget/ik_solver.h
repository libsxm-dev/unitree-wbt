#pragma once
// 阻尼最小二乘逆运动学求解器（带关节限位的盒约束）。
//
// 复刻 GMR 所用的求解方式：每一轮以增量 Δq 为变量，最小化
//   ½ Σ‖W_i (J_i Δq + e_i)‖² + ½ (damping + Σ‖W_i e_i‖²)‖Δq‖²
// 其中 e_i 为任务 i 的位姿误差（机体系），W_i 为位置/姿态权重；
// 第二项是随误差自适应增强的正则（误差越大步长越小），可抑制抖动。
// 自由度为 35 维：根 6（线速度 3 + 世界系角速度 3）+ 29 个关节。

#include <array>
#include <vector>

#include "retarget/g1_model.h"

namespace wbc::retarget {

// 一个末端跟踪任务：让某个刚体到达目标位姿。
struct IkTask {
  int body = -1;
  Vec3 target_position;
  Quat target_orientation;
  double position_weight = 0.0;     // 0 表示不跟踪位置
  double orientation_weight = 0.0;  // 0 表示不跟踪姿态
};

struct IkOptions {
  double damping = 0.5;        // 全局正则
  double lm_damping = 1.0;     // 任务误差自适应正则系数
  double limit_gain = 0.95;    // 每轮最多移动到限位距离的该比例
  int max_iterations = 10;     // 每帧最多迭代轮数
  double tolerance = 1e-3;     // 误差下降小于该值时提前结束
};

class IkSolver {
 public:
  explicit IkSolver(const G1Model& model);

  // 在 qpos 的基础上迭代求解（warm start：保留调用方传入的 qpos）。
  // active_dofs 标记参与优化的自由度（35 维）；未标记的自由度保持不变。
  // 返回 true 表示求解正常结束（达到容差或用完迭代次数）。
  bool solve(const std::vector<IkTask>& tasks, std::array<double, G1Model::kQposSize>& qpos,
             const std::array<bool, G1Model::kDofCount>& active_dofs, const IkOptions& options);

  // 最近一次 solve 结束时的未加权误差范数。
  double lastError() const { return last_error_; }

 private:
  const G1Model& model_;
  double last_error_ = 0.0;
};

}  // namespace wbc::retarget
