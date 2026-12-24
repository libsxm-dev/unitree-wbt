// MCAP episode replay and offline validation for Unitree whole-body teleoperation.
//
// Supports all upstream recorded action modes on FSM 505:
//   - _arm_loco    : 17-dim actions.frame -> 14-dim arm pose via TeleopPublisher + 3-dim (vx, vy, vyaw) via LocoCommandWorker
//   - _robot       : 36-dim actions.frame -> 36-dim full-body pose via TeleopPublisher
//   - _smpl_stable : 72-dim actions.frame -> 72-dim SMPL pose via TeleopPublisher
//   - _smpl_fast   : 72-dim actions.frame -> 72-dim SMPL pose via TeleopPublisher
// as well as --replay_mode state (36-dim states.robot_q_current with quaternion converted from w,x,y,z to x,y,z,w).
//
// Memory optimization: MCAP frames are parsed with a SAX filter callback that discards base64 image/depth
// payloads on the fly, keeping only lightweight numeric action/state vectors in memory and reading each file once.

#include "app/replay.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include <mcap/reader.hpp>
#include <nlohmann/json.hpp>

#include "common/logging.h"
#include "eef/hand_controller.h"
#include "eef/hand_state_monitor.h"
#include "robot/dds.h"
#include "robot/loco_command.h"
#include "robot/robot_state.h"
#include "robot/teleop_publisher.h"

namespace wbc::replay {
namespace {

namespace fs = std::filesystem;
using json = nlohmann::json;
using SteadyClock = std::chrono::steady_clock;

constexpr const char* kLogTag = "replay";
constexpr const char* kMetaTopic = "/episode/meta";
constexpr const char* kFrameTopic = "/whole_body/frame";
constexpr const char* kReplayStreamPrefix = "wbc_replay_";

constexpr size_t kArmLocoPoseSize = 14;
constexpr size_t kArmLocoRecordedSize = 17;  // 14 arm joints + 3 velocities (vx, vy, vyaw)
constexpr size_t kStatePoseSize = 36;

constexpr auto kSportModeStateTimeout = std::chrono::seconds(3);
constexpr auto kEnterFsmTimeout = std::chrono::seconds(3);
constexpr auto kExitFsmTimeout = std::chrono::seconds(3);
constexpr auto kFsmPollInterval = std::chrono::milliseconds(10);
constexpr auto kVelocityStopGrace = std::chrono::milliseconds(100);
constexpr auto kFinalCommandGrace = std::chrono::milliseconds(200);

bool isAllowedPreReplayFsm(int fsm_id) {
  return fsm_id == robot::kFsmWalkRun || fsm_id == robot::kFsmWalkRun1 ||
         fsm_id == robot::kFsmTeleop;
}

bool shouldRestorePreReplayFsm(int fsm_id) {
  return fsm_id == robot::kFsmWalkRun || fsm_id == robot::kFsmWalkRun1;
}

std::string trimCopy(const std::string& input) {
  const auto begin = input.find_first_not_of(" \t\r\n");
  if (begin == std::string::npos) {
    return "";
  }
  const auto end = input.find_last_not_of(" \t\r\n");
  return input.substr(begin, end - begin + 1);
}

// Determine the TeleopMode from a recorded stream name suffix.
bool modeFromStreamName(const std::string& name, TeleopMode& out) {
  constexpr std::array<TeleopMode, 4> kModes = {
      TeleopMode::ArmLoco, TeleopMode::Robot, TeleopMode::SmplStable, TeleopMode::SmplFast};
  for (const TeleopMode candidate : kModes) {
    const std::string_view suffix = modeSuffix(candidate);
    if (name.size() >= suffix.size() &&
        std::string_view(name).substr(name.size() - suffix.size()) == suffix) {
      out = candidate;
      return true;
    }
  }
  return false;
}

// Expected recorded actions.frame length for a given TeleopMode.
size_t expectedRecordedActionSize(TeleopMode mode) {
  if (mode == TeleopMode::ArmLoco) {
    return kArmLocoRecordedSize;
  }
  return static_cast<size_t>(modeFrameSize(mode));
}

// Parse recorded EEF from info.robot ("<robot_id> <eef_name>").
EefType parseRecordedEef(const std::string& robot_info, std::string& raw_name) {
  const auto separator = robot_info.find(' ');
  if (separator == std::string::npos) {
    throw std::runtime_error("invalid info.robot format in episode metadata: " + robot_info);
  }
  raw_name = trimCopy(robot_info.substr(separator + 1));
  EefType eef = EefType::None;
  if (raw_name.empty() || !parseEefType(raw_name, eef)) {
    throw std::runtime_error("unsupported end-effector in episode metadata info.robot: " + raw_name);
  }
  return eef;
}

struct ParsedReplayFrame {
  size_t index = 0;
  // Body pose passed directly to TeleopPublisher::publish() (14, 36, or 72 dims).
  bool has_pose = false;
  TeleopMode stream_mode = TeleopMode::ArmLoco;
  std::vector<double> pose;
  // Base velocity extracted from _arm_loco actions.frame[14..16].
  bool has_velocity = false;
  std::array<double, 3> velocity{0.0, 0.0, 0.0};
  // End-effector targets (actions.hand_cmd or states.hand_state).
  std::vector<double> hand_targets;
};

struct LoadedEpisode {
  fs::path path;
  std::string recorded_eef_name;
  EefType recorded_eef = EefType::None;
  std::string goal;
  size_t total_frames = 0;
  size_t valid_pose_frames = 0;
  std::vector<ParsedReplayFrame> frames;
};

bool extractFiniteVector(const json& arr, std::vector<double>& out) {
  if (!arr.is_array()) {
    return false;
  }
  out.clear();
  out.reserve(arr.size());
  for (const auto& item : arr) {
    if (!item.is_number()) {
      return false;
    }
    const double v = item.get<double>();
    if (!std::isfinite(v)) {
      return false;
    }
    out.push_back(v);
  }
  return true;
}

// Stream-read an MCAP episode in a single pass while discarding colors/depths/imu/tactiles/audios/sim_state
// during JSON parsing so multi-minute recordings with camera streams never buffer image data in RAM.
LoadedEpisode loadEpisode(const fs::path& raw_path, const std::string& replay_mode) {
  const fs::path episode_path = fs::absolute(raw_path);
  if (!fs::exists(episode_path)) {
    throw std::runtime_error("episode file not found: " + episode_path.string());
  }
  if (!fs::is_regular_file(episode_path)) {
    throw std::runtime_error("episode path is not a regular file: " + episode_path.string());
  }

  std::ifstream input(episode_path, std::ios::binary);
  if (!input.is_open()) {
    throw std::runtime_error("failed to open episode file: " + episode_path.string());
  }

  mcap::McapReader reader;
  const mcap::Status open_status = reader.open(input);
  if (!open_status.ok()) {
    throw std::runtime_error("failed to read MCAP header (" + episode_path.string() + "): " +
                             open_status.message);
  }

  const bool action_mode = (replay_mode == "action");
  const json::parser_callback_t frame_filter =
      [action_mode](int depth, json::parse_event_t event, json& parsed) -> bool {
    if (event == json::parse_event_t::key) {
      if (depth == 1) {
        const std::string& k = parsed.get_ref<const std::string&>();
        return action_mode ? (k == "actions" || k == "idx") : (k == "states" || k == "idx");
      }
      if (depth == 2) {
        const std::string& k = parsed.get_ref<const std::string&>();
        if (action_mode) {
          return k == "name" || k == "frame" || k == "hand_cmd";
        }
        return k == "robot_q_current" || k == "hand_state";
      }
    }
    return true;
  };

  LoadedEpisode out;
  out.path = episode_path;
  bool has_meta = false;
  bool parse_failed = false;
  std::string parse_error;

  const auto on_problem = [&](const mcap::Status& status) {
    if (!parse_failed) {
      parse_failed = true;
      parse_error = "corrupted MCAP record: " + status.message;
    }
  };

  for (const mcap::MessageView& view : reader.readMessages(on_problem)) {
    if (parse_failed) {
      break;
    }
    if (view.channel == nullptr) {
      parse_failed = true;
      parse_error = "MCAP message missing channel descriptor";
      break;
    }
    const std::string& topic = view.channel->topic;
    const char* begin = reinterpret_cast<const char*>(view.message.data);
    const char* end = begin + view.message.dataSize;

    if (topic == kMetaTopic) {
      json payload;
      try {
        payload = json::parse(begin, end);
      } catch (const std::exception& e) {
        throw std::runtime_error(std::string("failed to parse /episode/meta JSON: ") + e.what());
      }
      if (!payload.is_object() || !payload.contains("info") || !payload["info"].is_object() ||
          !payload.contains("text") || !payload["text"].is_object()) {
        throw std::runtime_error("/episode/meta missing info or text object");
      }
      const auto& info = payload["info"];
      const auto robot_it = info.find("robot");
      if (robot_it == info.end() || !robot_it->is_string()) {
        throw std::runtime_error("/episode/meta info.robot is missing or not a string");
      }
      const auto goal_it = payload["text"].find("goal");
      if (goal_it == payload["text"].end() || !goal_it->is_string()) {
        throw std::runtime_error("/episode/meta text.goal is missing or not a string");
      }
      out.recorded_eef = parseRecordedEef(robot_it->get<std::string>(), out.recorded_eef_name);
      out.goal = goal_it->get<std::string>();
      has_meta = true;
      continue;
    }

    if (topic != kFrameTopic) {
      continue;
    }

    json payload;
    try {
      payload = json::parse(begin, end, frame_filter);
    } catch (const std::exception& e) {
      throw std::runtime_error(std::string("failed to parse /whole_body/frame JSON: ") + e.what());
    }
    if (!payload.is_object()) {
      throw std::runtime_error("/whole_body/frame payload is not a JSON object");
    }

    ParsedReplayFrame frame;
    frame.index = out.total_frames++;

    if (action_mode) {
      const auto actions_it = payload.find("actions");
      if (actions_it == payload.end() || !actions_it->is_object()) {
        throw std::runtime_error("frame " + std::to_string(frame.index) + " missing actions object");
      }
      const json& actions = *actions_it;
      const auto name_it = actions.find("name");
      const auto frame_it = actions.find("frame");
      if (name_it == actions.end() || !name_it->is_string() || frame_it == actions.end() ||
          !frame_it->is_array()) {
        throw std::runtime_error("frame " + std::to_string(frame.index) +
                                 " missing actions.name or actions.frame");
      }
      const std::string action_name = name_it->get<std::string>();
      TeleopMode mode{};
      if (!modeFromStreamName(action_name, mode)) {
        throw std::runtime_error("frame " + std::to_string(frame.index) +
                                 " has unsupported actions.name \"" + action_name +
                                 "\" (expected _arm_loco, _robot, _smpl_stable, or _smpl_fast)");
      }
      std::vector<double> raw_values;
      if (!extractFiniteVector(*frame_it, raw_values)) {
        throw std::runtime_error("frame " + std::to_string(frame.index) +
                                 " actions.frame contains non-numeric or non-finite values");
      }
      const size_t expected_size = expectedRecordedActionSize(mode);
      if (raw_values.size() != expected_size) {
        throw std::runtime_error("frame " + std::to_string(frame.index) + " actions.frame size " +
                                 std::to_string(raw_values.size()) + " does not match " +
                                 modeSuffix(mode) + " (expected " + std::to_string(expected_size) + ")");
      }
      frame.has_pose = true;
      frame.stream_mode = mode;
      if (mode == TeleopMode::ArmLoco) {
        frame.pose.assign(raw_values.begin(),
                          raw_values.begin() + static_cast<std::ptrdiff_t>(kArmLocoPoseSize));
        frame.has_velocity = true;
        frame.velocity = {raw_values[14], raw_values[15], raw_values[16]};
      } else {
        frame.pose = std::move(raw_values);
      }
      ++out.valid_pose_frames;

      const auto hand_it = actions.find("hand_cmd");
      if (hand_it != actions.end() && hand_it->is_array() && !hand_it->empty()) {
        if (!extractFiniteVector(*hand_it, frame.hand_targets)) {
          throw std::runtime_error("frame " + std::to_string(frame.index) +
                                   " actions.hand_cmd contains non-numeric or non-finite values");
        }
      }
    } else {
      const auto states_it = payload.find("states");
      if (states_it == payload.end() || !states_it->is_object()) {
        throw std::runtime_error("frame " + std::to_string(frame.index) + " missing states object");
      }
      const json& states = *states_it;
      const auto q_it = states.find("robot_q_current");
      if (q_it == states.end() || !q_it->is_array()) {
        throw std::runtime_error("frame " + std::to_string(frame.index) +
                                 " missing states.robot_q_current");
      }
      std::vector<double> raw_q;
      if (!extractFiniteVector(*q_it, raw_q)) {
        throw std::runtime_error("frame " + std::to_string(frame.index) +
                                 " states.robot_q_current contains non-numeric or non-finite values");
      }
      if (raw_q.size() != kStatePoseSize) {
        throw std::runtime_error("frame " + std::to_string(frame.index) + " states.robot_q_current size " +
                                 std::to_string(raw_q.size()) + " (expected " +
                                 std::to_string(kStatePoseSize) + ")");
      }
      // Recorded odometry quaternion is (w, x, y, z); FSM 505 _robot expects (x, y, z, w).
      const double qw = raw_q[3];
      raw_q[3] = raw_q[4];
      raw_q[4] = raw_q[5];
      raw_q[5] = raw_q[6];
      raw_q[6] = qw;
      frame.has_pose = true;
      frame.stream_mode = TeleopMode::Robot;
      frame.pose = std::move(raw_q);
      ++out.valid_pose_frames;

      const auto hand_it = states.find("hand_state");
      if (hand_it != states.end() && hand_it->is_array() && !hand_it->empty()) {
        if (!extractFiniteVector(*hand_it, frame.hand_targets)) {
          throw std::runtime_error("frame " + std::to_string(frame.index) +
                                   " states.hand_state contains non-numeric or non-finite values");
        }
      }
    }

    out.frames.push_back(std::move(frame));
  }

  reader.close();
  if (parse_failed) {
    throw std::runtime_error(parse_error);
  }
  if (!has_meta) {
    throw std::runtime_error("MCAP missing /episode/meta message: " + episode_path.string());
  }
  if (out.frames.empty()) {
    throw std::runtime_error("MCAP contains zero /whole_body/frame messages: " +
                             episode_path.string());
  }
  if (out.valid_pose_frames == 0) {
    throw std::runtime_error("MCAP contains zero valid replayable frames for mode \"" +
                             replay_mode + "\": " + episode_path.string());
  }
  return out;
}

// Resolve the newest recorded MCAP episode under <dataset_dir>/<task_name>/<YYYY_MM_DD>/episode_XXXX.mcap.
fs::path defaultEpisodePath(const AppConfig& config) {
  const fs::path task_dir = fs::path(config.dataset_dir) / config.task_name;
  std::error_code ec;
  fs::path best;
  fs::file_time_type best_time{};
  if (fs::is_directory(task_dir, ec)) {
    for (const auto& entry : fs::directory_iterator(task_dir, ec)) {
      if (!entry.is_directory(ec)) {
        continue;
      }
      for (const auto& file : fs::directory_iterator(entry.path(), ec)) {
        std::error_code file_ec;
        if (!file.is_regular_file(file_ec) || file_ec || file.path().extension() != ".mcap") {
          continue;
        }
        const auto write_time = fs::last_write_time(file.path(), file_ec);
        if (file_ec) {
          continue;
        }
        if (best.empty() || write_time > best_time ||
            (write_time == best_time && file.path().string() > best.string())) {
          best = file.path();
          best_time = write_time;
        }
      }
    }
  }
  if (best.empty()) {
    throw std::runtime_error("no .mcap episode found under task directory: " + task_dir.string());
  }
  return best;
}

class DdsReplayHardware final : public ReplayHardware {
 public:
  explicit DdsReplayHardware(EefType eef)
      : hand_(eef::createHandController(eef, RobotType::Wbc)) {
    if (!loco_.start()) {
      throw std::runtime_error("failed to start LocoCommandWorker for replay");
    }
  }

  ~DdsReplayHardware() override { loco_.stop(); }

  std::optional<int> readFsmId() const override { return robot_state_.fsmId(); }
  uint64_t requestFsmSwitch(int fsm_id) override { return loco_.requestFsmSwitch(fsm_id); }
  std::optional<robot::FsmSwitchResult> lastSwitchResult() const override {
    return loco_.lastSwitchResult();
  }
  void setVelocity(double vx, double vy, double vyaw) override { loco_.setVelocity(vx, vy, vyaw); }
  void stopVelocity() override { loco_.stopVelocity(); }
  bool startStream(const std::string& name) override { return publisher_.startStream(name); }
  void stopStream() override { publisher_.stopStream(); }
  bool streamActive() const override { return publisher_.active(); }
  bool publishPose(const std::vector<double>& frame) override { return publisher_.publish(frame); }
  void applyFsmPreset(int fsm_id) override { hand_->applyFsmPreset(fsm_id); }
  void applyHandTargets(const std::vector<double>& targets) override {
    hand_->applyReplayTargets(targets);
  }

 private:
  robot::RobotStateMonitor robot_state_;
  robot::LocoCommandWorker loco_;
  robot::TeleopPublisher publisher_;
  std::unique_ptr<eef::HandController> hand_;
};

enum class SwitchOutcome { Confirmed, Rejected, TimedOut, Interrupted };

// Wait for both SetFsmId RPC completion AND actual RobotStateMonitor::fsmId() readback confirmation.
// When allow_interrupt is false (used during exit teardown), Ctrl+C will NOT abort the wait early.
SwitchOutcome waitForConfirmedFsmSwitch(ReplayHardware& hw, uint64_t request_id, int target_fsm,
                                        std::chrono::milliseconds timeout, bool allow_interrupt,
                                        const std::atomic<int>& stop_count, int& out_reject_code) {
  out_reject_code = 0;
  const auto deadline = SteadyClock::now() + timeout;
  while (true) {
    if (allow_interrupt && stop_count.load() > 0) {
      return SwitchOutcome::Interrupted;
    }
    const std::optional<robot::FsmSwitchResult> result = hw.lastSwitchResult();
    const bool executed = result.has_value() && result->request_id == request_id;
    if (executed && (!result->called || result->code != 0)) {
      out_reject_code = result->code;
      return SwitchOutcome::Rejected;
    }
    const std::optional<int> current = hw.readFsmId();
    if (executed && current.has_value() && *current == target_fsm) {
      return SwitchOutcome::Confirmed;
    }
    if (SteadyClock::now() >= deadline) {
      return SwitchOutcome::TimedOut;
    }
    std::this_thread::sleep_for(kFsmPollInterval);
  }
}

std::optional<int> waitInitialFsmId(const ReplayHardware& hw, std::chrono::milliseconds timeout,
                                    const std::atomic<int>& stop_count) {
  const auto deadline = SteadyClock::now() + timeout;
  while (stop_count.load() == 0) {
    if (const auto fsm = hw.readFsmId()) {
      return fsm;
    }
    if (SteadyClock::now() >= deadline) {
      break;
    }
    std::this_thread::sleep_for(kFsmPollInterval);
  }
  return hw.readFsmId();
}

int executeReplay(const LoadedEpisode& episode, double hz, const std::string& replay_mode,
                  ReplayHardware& hw, const std::atomic<int>& stop_count) {
  const std::optional<int> pre_fsm = waitInitialFsmId(hw, kSportModeStateTimeout, stop_count);
  if (stop_count.load() > 0) {
    WBC_LOG_INFO(kLogTag, "Replay interrupted while waiting for initial FSM state");
    return 0;
  }
  if (!pre_fsm.has_value()) {
    WBC_LOG_ERROR(kLogTag, "Timed out waiting for rt/sportmodestate before replay");
    return 1;
  }
  if (!isAllowedPreReplayFsm(*pre_fsm)) {
    WBC_LOG_ERROR(kLogTag,
                  "Pre-replay FSM is {} (only 801, 802, or 505 are allowed); replay aborted",
                  *pre_fsm);
    return 1;
  }

  const bool restore_on_exit = shouldRestorePreReplayFsm(*pre_fsm);
  const int restore_fsm = restore_on_exit ? *pre_fsm : robot::kFsmWalkRun;
  WBC_LOG_INFO(kLogTag, "Starting replay: episode={}, frames={}, mode={}, hz={:.1f}, pre_fsm={}",
               episode.path.filename().string(), episode.frames.size(), replay_mode, hz, *pre_fsm);

  bool entered_or_requested_505 = (*pre_fsm == robot::kFsmTeleop);
  bool velocity_active = false;
  bool exit_ok = true;

  // Unconditional teardown guard: stops velocity, stops 505 stream, and restores pre-replay walk FSM
  // with an independent timeout even on Ctrl+C or mid-loop exceptions.
  auto teardown = [&]() noexcept {
    try {
      if (velocity_active) {
        velocity_active = false;
        hw.stopVelocity();
        std::this_thread::sleep_for(kVelocityStopGrace);
      }
      if (hw.streamActive()) {
        hw.stopStream();
      }
      const std::optional<int> current_fsm = hw.readFsmId();
      const bool need_restore =
          restore_on_exit &&
          (entered_or_requested_505 ||
           (current_fsm.has_value() && *current_fsm == robot::kFsmTeleop));
      if (need_restore) {
        WBC_LOG_INFO(kLogTag, "Restoring pre-replay FSM {} ...", restore_fsm);
        const uint64_t req_id = hw.requestFsmSwitch(restore_fsm);
        if (req_id == 0) {
          WBC_LOG_ERROR(kLogTag, "Failed to enqueue FSM restore request to {}", restore_fsm);
          exit_ok = false;
        } else {
          int reject_code = 0;
          const SwitchOutcome outcome = waitForConfirmedFsmSwitch(
              hw, req_id, restore_fsm, kExitFsmTimeout, /*allow_interrupt=*/false, stop_count,
              reject_code);
          if (outcome == SwitchOutcome::Confirmed) {
            WBC_LOG_INFO(kLogTag, "Confirmed FSM restored to {}", restore_fsm);
          } else if (outcome == SwitchOutcome::Rejected) {
            WBC_LOG_ERROR(kLogTag, "Robot rejected FSM restore to {} (code={})", restore_fsm,
                          reject_code);
            exit_ok = false;
          } else {
            const auto observed = hw.readFsmId();
            WBC_LOG_ERROR(kLogTag,
                          "Timed out confirming FSM restore to {} (observed={})", restore_fsm,
                          observed.has_value() ? std::to_string(*observed) : "none");
            exit_ok = false;
          }
        }
        hw.applyFsmPreset(restore_fsm);
        std::this_thread::sleep_for(kFinalCommandGrace);
      }
    } catch (const std::exception& e) {
      WBC_LOG_ERROR(kLogTag, "Exception during replay teardown: {}", e.what());
      exit_ok = false;
    } catch (...) {
      WBC_LOG_ERROR(kLogTag, "Unknown exception during replay teardown");
      exit_ok = false;
    }
  };

  try {
    if (*pre_fsm != robot::kFsmTeleop) {
      const uint64_t enter_id = hw.requestFsmSwitch(robot::kFsmTeleop);
      if (enter_id == 0) {
        WBC_LOG_ERROR(kLogTag, "Failed to enqueue SetFsmId(505)");
        teardown();
        return 1;
      }
      entered_or_requested_505 = true;
      int reject_code = 0;
      const SwitchOutcome outcome = waitForConfirmedFsmSwitch(
          hw, enter_id, robot::kFsmTeleop, kEnterFsmTimeout, /*allow_interrupt=*/true, stop_count,
          reject_code);
      if (outcome == SwitchOutcome::Interrupted) {
        WBC_LOG_INFO(kLogTag, "Replay interrupted while switching to FSM 505");
        teardown();
        return exit_ok ? 0 : 1;
      }
      if (outcome == SwitchOutcome::Rejected) {
        entered_or_requested_505 = false;
        WBC_LOG_ERROR(kLogTag, "SetFsmId(505) rejected by robot (code={})", reject_code);
        teardown();
        return 1;
      }
      if (outcome != SwitchOutcome::Confirmed) {
        WBC_LOG_ERROR(kLogTag, "Timed out waiting for FSM 505 readback confirmation");
        teardown();
        return 1;
      }
    }

    hw.applyFsmPreset(robot::kFsmTeleop);

    const int64_t start_unix = static_cast<int64_t>(std::time(nullptr));
    int64_t stream_seq = 0;
    std::optional<TeleopMode> active_mode;

    const auto period = std::chrono::duration_cast<SteadyClock::duration>(
        std::chrono::duration<double>(1.0 / hz));
    auto next_tick = SteadyClock::now();

    for (size_t i = 0; i < episode.frames.size() && stop_count.load() == 0; ++i) {
      if (i > 0) {
        const auto now = SteadyClock::now();
        if (now < next_tick) {
          std::this_thread::sleep_until(next_tick);
        }
        if (stop_count.load() > 0) {
          break;
        }
      }

      const ParsedReplayFrame& frame = episode.frames[i];
      if (frame.has_pose) {
        // Switch stream name cleanly if the recorded episode changed teleop mode mid-episode.
        if (!active_mode.has_value() || *active_mode != frame.stream_mode || !hw.streamActive()) {
          if (hw.streamActive()) {
            hw.stopStream();
          }
          if (velocity_active && frame.stream_mode != TeleopMode::ArmLoco) {
            velocity_active = false;
            hw.stopVelocity();
          }
          const std::string stream_name = std::string(kReplayStreamPrefix) +
                                          std::to_string(start_unix) + "_" +
                                          std::to_string(++stream_seq) +
                                          modeSuffix(frame.stream_mode);
          if (!hw.startStream(stream_name)) {
            throw std::runtime_error("failed to start teleop stream " + stream_name);
          }
          active_mode = frame.stream_mode;
        }
        if (!hw.publishPose(frame.pose)) {
          throw std::runtime_error("failed to publish replay pose at frame " +
                                   std::to_string(frame.index));
        }

        if (frame.has_velocity) {
          hw.setVelocity(frame.velocity[0], frame.velocity[1], frame.velocity[2]);
          velocity_active = true;
        } else if (velocity_active) {
          velocity_active = false;
          hw.stopVelocity();
        }
      }

      if (!frame.hand_targets.empty()) {
        hw.applyHandTargets(frame.hand_targets);
      }

      const auto after = SteadyClock::now();
      const auto candidate = next_tick + period;
      next_tick = (candidate <= after) ? (after + period) : candidate;
    }

    if (stop_count.load() > 0) {
      WBC_LOG_INFO(kLogTag, "Stop signal received; stopping replay and restoring robot state");
    } else {
      WBC_LOG_INFO(kLogTag, "Replay completed ({} frames)", episode.frames.size());
    }
  } catch (const std::exception& e) {
    WBC_LOG_ERROR(kLogTag, "Replay aborted due to error: {}", e.what());
    exit_ok = false;
  }

  teardown();
  return exit_ok ? 0 : 1;
}

int validateAndLoadForReplay(const AppConfig& config, LoadedEpisode& episode, EefType& effective_eef) {
  if (config.robot != RobotType::Wbc) {
    WBC_LOG_ERROR(kLogTag, "Replay only supports --robot wbc (got {})", toString(config.robot));
    return 2;
  }

  const fs::path episode_path = config.replay_episode.empty()
                                    ? defaultEpisodePath(config)
                                    : fs::path(config.replay_episode);
  episode = loadEpisode(episode_path, config.replay_mode);

  effective_eef = config.eef_auto ? episode.recorded_eef : config.eef;
  if (!config.eef_auto && episode.recorded_eef != config.eef) {
    WBC_LOG_ERROR(
        kLogTag,
        "Recorded EEF \"{}\" does not match --eef \"{}\" (pass --eef {} or --eef auto)",
        episode.recorded_eef_name, toString(config.eef), episode.recorded_eef_name);
    return 2;
  }

  if (eef::isGripperEef(effective_eef)) {
    WBC_LOG_ERROR(kLogTag,
                  "Replay does not support gripper EEF \"{}\" before motion start",
                  toString(effective_eef));
    return 2;
  }

  const int expected_hand_dim = eef::HandStateMonitor::dimension(effective_eef);
  for (const ParsedReplayFrame& frame : episode.frames) {
    if (!frame.hand_targets.empty() &&
        static_cast<int>(frame.hand_targets.size()) != expected_hand_dim) {
      WBC_LOG_ERROR(
          kLogTag,
          "Frame {} hand target dimension {} does not match EEF \"{}\" (expected {})",
          frame.index, frame.hand_targets.size(), toString(effective_eef), expected_hand_dim);
      return 2;
    }
  }
  return 0;
}

}  // namespace

int runReplayWithHardware(const AppConfig& config, ReplayHardware& hw,
                          const std::atomic<int>& stop_count) {
  try {
    LoadedEpisode episode;
    EefType effective_eef = EefType::None;
    if (const int rc = validateAndLoadForReplay(config, episode, effective_eef); rc != 0) {
      return rc;
    }
    if (config.replay_check) {
      std::cout << "episode: " << episode.path.string() << "\n"
                << "frames: " << episode.total_frames << "\n"
                << "valid_frames: " << episode.valid_pose_frames << "\n"
                << "recorded_eef: " << episode.recorded_eef_name << "\n"
                << "goal: " << episode.goal << std::endl;
      return 0;
    }
    return executeReplay(episode, config.replay_hz, config.replay_mode, hw, stop_count);
  } catch (const std::exception& e) {
    WBC_LOG_ERROR(kLogTag, "{}", e.what());
    return 1;
  }
}

int runReplayMode(const AppConfig& config, const std::atomic<int>& stop_count) {
  try {
    LoadedEpisode episode;
    EefType effective_eef = EefType::None;
    if (const int rc = validateAndLoadForReplay(config, episode, effective_eef); rc != 0) {
      return rc;
    }

    // Check mode validates the episode and EEF match offline without initializing DDS or touching hardware.
    if (config.replay_check) {
      std::cout << "episode: " << episode.path.string() << "\n"
                << "frames: " << episode.total_frames << "\n"
                << "valid_frames: " << episode.valid_pose_frames << "\n"
                << "recorded_eef: " << episode.recorded_eef_name << "\n"
                << "goal: " << episode.goal << std::endl;
      return 0;
    }

    robot::initializeDds(config.network_interface);
    DdsReplayHardware hw(effective_eef);
    return executeReplay(episode, config.replay_hz, config.replay_mode, hw, stop_count);
  } catch (const std::exception& e) {
    WBC_LOG_ERROR(kLogTag, "{}", e.what());
    return 1;
  }
}

}  // namespace wbc::replay
