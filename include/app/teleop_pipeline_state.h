#pragma once
// Gating state machine and rate-limited diagnostic counters for 505 teleoperation.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <vector>

namespace wbc::app {

// Tracks pose output gating and frame validity across teleoperation transitions.
struct TeleopPipelineState {
  bool pose_output_enabled = true;
  bool frame_valid = false;
  bool compute_once_while_paused = false;

  // Resets state on entering FSM 505. Returns true if pose output was previously paused.
  bool enterTeleop() {
    const bool was_paused = !pose_output_enabled;
    pose_output_enabled = true;
    frame_valid = false;
    compute_once_while_paused = false;
    return was_paused;
  }

  void leaveTeleop() {
    frame_valid = false;
    compute_once_while_paused = false;
  }

  void pausePoseOutput() {
    pose_output_enabled = false;
  }

  void resumePoseOutput() {
    pose_output_enabled = true;
  }

  void onModeSwitch() {
    frame_valid = false;
    if (!pose_output_enabled) {
      compute_once_while_paused = true;
    }
  }

  bool consumeComputeOnceWhilePaused() {
    if (!compute_once_while_paused) {
      return false;
    }
    compute_once_while_paused = false;
    return true;
  }

  void recordFrameComputed(bool ok) {
    if (ok) {
      frame_valid = true;
    }
  }
};

// Accumulates per-window pipeline counters and max joint delta for diagnostics.
struct TeleopDiagWindow {
  using SteadyClock = std::chrono::steady_clock;

  static constexpr double kDuplicateEps = 1e-6;

  int64_t vr_body_new = 0;
  int64_t resampler_out = 0;
  int64_t retarget_ok = 0;
  int64_t retarget_fail = 0;
  int64_t pub_ok = 0;
  int64_t pub_fail = 0;
  int64_t pub_dup = 0;
  double max_joint_delta = 0.0;

  bool has_seen_body_ts = false;
  int64_t last_seen_body_ts = 0;
  SteadyClock::time_point last_body_new_time{};

  std::vector<double> prev_published_frame;

  double last_vx = 0.0;
  double last_vy = 0.0;
  double last_vyaw = 0.0;

  void recordBodySample(bool present, int64_t timestamp_ns, SteadyClock::time_point now) {
    if (!present) {
      return;
    }
    if (!has_seen_body_ts || timestamp_ns != last_seen_body_ts) {
      has_seen_body_ts = true;
      last_seen_body_ts = timestamp_ns;
      last_body_new_time = now;
      ++vr_body_new;
    }
  }

  void recordResamplerOutput() { ++resampler_out; }

  void recordRetarget(bool ok) {
    if (ok) {
      ++retarget_ok;
    } else {
      ++retarget_fail;
    }
  }

  void recordPublish(bool ok, const std::vector<double>& frame) {
    if (!ok) {
      ++pub_fail;
      return;
    }
    ++pub_ok;
    if (prev_published_frame.size() == frame.size() && !frame.empty()) {
      double frame_max_delta = 0.0;
      for (size_t i = 0; i < frame.size(); ++i) {
        frame_max_delta = std::max(frame_max_delta, std::fabs(frame[i] - prev_published_frame[i]));
      }
      max_joint_delta = std::max(max_joint_delta, frame_max_delta);
      if (frame_max_delta < kDuplicateEps) {
        ++pub_dup;
      }
    }
    prev_published_frame = frame;
  }

  void recordVelocity(double vx, double vy, double vyaw) {
    last_vx = vx;
    last_vy = vy;
    last_vyaw = vyaw;
  }

  void resetStreamComparison() { prev_published_frame.clear(); }

  int64_t bodyAgeMs(SteadyClock::time_point now) const {
    if (last_body_new_time == SteadyClock::time_point{}) {
      return -1;
    }
    return std::chrono::duration_cast<std::chrono::milliseconds>(now - last_body_new_time).count();
  }

  void resetCounters() {
    vr_body_new = 0;
    resampler_out = 0;
    retarget_ok = 0;
    retarget_fail = 0;
    pub_ok = 0;
    pub_fail = 0;
    pub_dup = 0;
    max_joint_delta = 0.0;
  }
};

}  // namespace wbc::app
