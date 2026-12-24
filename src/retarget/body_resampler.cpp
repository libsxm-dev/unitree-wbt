// 全身动捕数据重采样：把头显帧率（72~90 Hz）的数据按 50 Hz 时间网格插值输出。
//
// 主循环每个周期（50 Hz）调用一次 update()，传入当前最新的一帧：
//   - 首帧原样输出；
//   - 有新数据时，在"上一帧与最新帧"之间按网格点线性/nlerp 插值；
//     网格点还没到、且距离上一次收到新数据不足一个步长时，本周期不输出（返回 false）；
//   - 没有新数据时保持上一次结果并返回 false；
//   - 连续 100 ms 没有新数据时直接把最新一帧作为结果输出并返回 true，保证 50 Hz 不中断。
//
// 时间网格以首帧时间戳为起点、步长 1e9 / target_fps 纳秒。长时间无数据后恢复时，
// 跳过错过的网格点（保持相位），避免输出长时间落后于实际数据。
#include "retarget/body_resampler.h"

#include <chrono>
#include <cstddef>

#include "common/logging.h"

namespace wbc::retarget {

namespace {

constexpr const char* kTag = "retarget";
constexpr int64_t kNanosecondsPerSecond = 1000000000LL;
// 连续这么久没有新数据，就直接把最新一帧作为结果输出。
constexpr int64_t kStaleTimeoutNs = 100 * 1000 * 1000LL;

int64_t steadyNowNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

// 校验全身关节位置与四元数均为有限数值。
bool isValidBody(const vr::BodyState& body) {
  if (!body.present) {
    return false;
  }
  for (std::size_t i = 0; i < vr::kBodyJointCount; ++i) {
    if (!isFinite(body.positions[i]) || !isFinite(body.orientations[i])) {
      return false;
    }
  }
  return true;
}

vr::BodyState interpolate(const vr::BodyState& a, const vr::BodyState& b, double alpha) {
  vr::BodyState out;
  out.present = true;
  out.timestamp_ns = b.timestamp_ns;
  for (std::size_t i = 0; i < vr::kBodyJointCount; ++i) {
    out.positions[i] = lerp(a.positions[i], b.positions[i], alpha);
    out.orientations[i] = nlerp(a.orientations[i], b.orientations[i], alpha);
  }
  return out;
}

}  // namespace

BodyResampler::BodyResampler(int target_fps)
    : step_ns_(target_fps > 0 ? kNanosecondsPerSecond / target_fps : kNanosecondsPerSecond / 50) {
  if (target_fps <= 0) {
    WBC_LOG_WARN(kTag, "目标帧率 {} 无效，按 50 Hz 处理", target_fps);
  }
}

void BodyResampler::reset() {
  has_prev_ = false;
  prev_ = {};
  curr_ = {};
  last_output_ = {};
  next_target_ns_ = 0;
  last_new_data_ns_ = 0;
  last_invalid_warn_ns_ = 0;
  last_reset_warn_ns_ = 0;
}

bool BodyResampler::update(const vr::BodyState& latest, vr::BodyState& out) {
  const int64_t now_ns = steadyNowNs();

  if (!latest.present) {
    out = last_output_;
    return false;
  }
  if (!isValidBody(latest)) {
    if (last_invalid_warn_ns_ == 0 || now_ns - last_invalid_warn_ns_ >= kNanosecondsPerSecond) {
      WBC_LOG_WARN(kTag, "全身动捕数据含 NaN/Inf，丢弃本帧避免污染重采样器");
      last_invalid_warn_ns_ = now_ns;
    }
    out = last_output_;
    return false;
  }

  if (!has_prev_) {
    has_prev_ = true;
    prev_ = latest;
    curr_ = latest;
    last_output_ = latest;
    next_target_ns_ = latest.timestamp_ns + step_ns_;
    last_new_data_ns_ = now_ns;
    out = latest;
    return true;
  }

  // VR 时间戳倒退时（如头显重连或时钟重置）重新锚定重采样器。
  if (latest.timestamp_ns < curr_.timestamp_ns) {
    if (last_reset_warn_ns_ == 0 || now_ns - last_reset_warn_ns_ >= kNanosecondsPerSecond) {
      WBC_LOG_WARN(kTag,
                   "全身动捕时间戳倒退（curr={} -> latest={}），重新锚定重采样器",
                   curr_.timestamp_ns, latest.timestamp_ns);
      last_reset_warn_ns_ = now_ns;
    }
    prev_ = latest;
    curr_ = latest;
    last_output_ = latest;
    next_target_ns_ = latest.timestamp_ns + step_ns_;
    last_new_data_ns_ = now_ns;
    out = latest;
    return true;
  }

  // 时间戳没有前进视为没有新数据（例如主循环重复传入同一帧）。
  const bool is_new = latest.timestamp_ns > curr_.timestamp_ns;
  if (!is_new) {
    if (now_ns - last_new_data_ns_ >= kStaleTimeoutNs) {
      last_output_ = curr_;
      out = curr_;
      return true;
    }
    out = last_output_;
    return false;
  }

  const bool step_elapsed = now_ns - last_new_data_ns_ >= step_ns_;
  prev_ = curr_;
  curr_ = latest;
  last_new_data_ns_ = now_ns;

  // 网格点落后超过一个步长：跳过错过的网格点，保持相位。
  const int64_t lag_ns = curr_.timestamp_ns - next_target_ns_;
  if (lag_ns >= step_ns_) {
    next_target_ns_ += (lag_ns / step_ns_) * step_ns_;
  }

  const bool grid_reached = curr_.timestamp_ns >= next_target_ns_;
  if (!grid_reached && !step_elapsed) {
    out = last_output_;
    return false;
  }

  const double span = static_cast<double>(curr_.timestamp_ns - prev_.timestamp_ns);
  double alpha = static_cast<double>(next_target_ns_ - prev_.timestamp_ns) / span;
  alpha = clampValue(alpha, 0.0, 1.0);

  last_output_ = interpolate(prev_, curr_, alpha);
  last_output_.timestamp_ns = next_target_ns_;
  next_target_ns_ += step_ns_;
  out = last_output_;
  return true;
}

}  // namespace wbc::retarget
