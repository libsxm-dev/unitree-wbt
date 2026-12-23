#pragma once
// Episode replay: reads an MCAP episode and publishes recorded body actions/states
// to FSM 505 along with end-effector commands.
//   - Allowed only when current FSM state is 801, 802, or 505.
//   - Switches to 505 for replay and restores 801/802 on exit when applicable.
//   - action mode replays actions.frame (82-dim pico_smpl) and actions.hand_cmd (12-dim).
//   - state mode replays states.robot_q_current (36-dim pico_robot) and states.hand_state (12-dim).

#include <filesystem>
#include <string>

#include "common/config.h"
#include "eef/hand_controller.h"

namespace wbc::replay {

struct ReplayOptions {
  std::filesystem::path episode;
  double hz = 30.0;
  double speed = 1.0;
  bool loop = false;
  std::string mode = "action";  // action | state
};

struct ReplayMeta {
  std::string recorded_eef;  // Effector name parsed from info.robot
  std::string goal;          // text.goal
  size_t frames = 0;         // Number of /whole_body/frame messages
};

// Parses the effector name from info.robot ("<robot_id> <eef>"). Throws on invalid input.
std::string parseRecordedEef(const std::string& robot_info);

// Validates the episode file and reads info/text/frame count without connecting to the robot.
ReplayMeta inspectReplayMeta(const std::filesystem::path& episode);

// Maps recorded effector names (including legacy aliases) to EefType.
bool eefFromRecordedName(const std::string& name, EefType& eef);

class ReplayController {
 public:
  // hand_controller is owned by the caller; DDS must be initialized beforehand.
  ReplayController(eef::HandController& hand_controller, EefType eef);
  ReplayController(const ReplayController&) = delete;
  ReplayController& operator=(const ReplayController&) = delete;

  // Runs replay blocking until completion or signal. Returns process exit code.
  int run(const ReplayOptions& options);

 private:
  eef::HandController& hand_controller_;
  EefType eef_;
};

// Entry point for --replay mode (validation, --eef auto resolution, and execution).
int runReplayMode(const AppConfig& config);

}  // namespace wbc::replay
