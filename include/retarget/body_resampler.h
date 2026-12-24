#pragma once
// 全身动捕数据重采样：把头显帧率（通常 72~90 Hz）的数据按固定频率网格插值输出。
// 新版 505 协议要求以 50 Hz 发送，因此主循环每个周期调用一次 update()。

#include "vr/vr_state.h"

namespace wbc::retarget {

class BodyResampler {
 public:
  explicit BodyResampler(int target_fps = 50);

  // 重新开始：丢弃历史，下一帧数据原样输出。
  void reset();

  // 输入当前最新的一帧全身数据。
  // 返回 true 表示 out 中是按频率网格插值得到的新结果；
  // 返回 false 表示本周期没有可输出的新结果，out 中是上一次的结果（保持不变）。
  bool update(const vr::BodyState& latest, vr::BodyState& out);

 private:
  int64_t step_ns_;
  bool has_prev_ = false;
  vr::BodyState prev_{};
  vr::BodyState curr_{};
  vr::BodyState last_output_{};
  int64_t next_target_ns_ = 0;
  int64_t last_new_data_ns_ = 0;  // 最近一次收到新数据时的本机单调时钟
  int64_t last_invalid_warn_ns_ = 0;
  int64_t last_reset_warn_ns_ = 0;
};

}  // namespace wbc::retarget
