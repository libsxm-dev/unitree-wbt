#pragma once
// MCAP episode replay and offline validation for whole-body teleoperation (--robot wbc).

#include <atomic>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "common/config.h"
#include "robot/loco_command.h"

namespace wbc::replay {

// Hardware adapter used by the replay engine (live DDS in production, simulated in offline tests).
class ReplayHardware {
 public:
  virtual ~ReplayHardware() = default;
  virtual std::optional<int> readFsmId() const = 0;
  virtual uint64_t requestFsmSwitch(int fsm_id) = 0;
  virtual std::optional<robot::FsmSwitchResult> lastSwitchResult() const = 0;
  virtual void setVelocity(double vx, double vy, double vyaw) = 0;
  virtual void stopVelocity() = 0;
  virtual bool startStream(const std::string& name) = 0;
  virtual void stopStream() = 0;
  virtual bool streamActive() const = 0;
  virtual bool publishPose(const std::vector<double>& frame) = 0;
  virtual void applyFsmPreset(int fsm_id) = 0;
  virtual void applyHandTargets(const std::vector<double>& targets) = 0;
};

// Run --replay or --replay_check and return the process exit code (0 on success, non-zero on error).
// stop_count tracks external SIGINT/SIGTERM notifications from main.cpp (>= 1 requests graceful stop).
int runReplayMode(const AppConfig& config, const std::atomic<int>& stop_count);

// Execute replay against an injected ReplayHardware backend without initializing live DDS.
int runReplayWithHardware(const AppConfig& config, ReplayHardware& hw,
                          const std::atomic<int>& stop_count);

}  // namespace wbc::replay
