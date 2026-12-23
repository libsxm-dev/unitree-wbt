// Episode replay mode.
//
// Reads an MCAP episode, validates metadata, enters FSM 505, replays recorded commands at
// hz * speed, and restores the pre-replay FSM state on exit.
// HandController::applyReplayTargets()。

#include "app/replay.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

#include <mcap/reader.hpp>

#include "common/logging.h"
#include "eef/hand_state_monitor.h"
#include "robot/dds.h"
#include "robot/loco_command.h"
#include "robot/robot_state.h"
#include "robot/teleop_publisher.h"

namespace wbc::replay {
namespace {

using json = nlohmann::json;
namespace fs = std::filesystem;

constexpr const char* kLogTag = "replay";
constexpr int kFsmTeleop = 505;
constexpr int kFsmWalkRun = 801;
constexpr int kFsmWalkRun1 = 802;
constexpr size_t kActionPoseSize = 82;
constexpr size_t kStatePoseSize = 36;
constexpr auto kSportModeStateTimeout = std::chrono::seconds(2);
constexpr auto kFsmSwitchTimeout = std::chrono::seconds(5);
constexpr const char* kActionStreamName = "pico_smpl";
constexpr const char* kStateStreamName = "pico_robot";

volatile std::sig_atomic_t g_signal = 0;

void signalHandler(int signum) { g_signal = signum; }

bool exitRequested() { return g_signal != 0; }

const char* signalName(int signum) {
  if (signum == SIGINT) return "SIGINT";
  if (signum == SIGTERM) return "SIGTERM";
  return "signal";
}

bool isAllowedPreReplayFsm(int fsm_id) {
  return fsm_id == kFsmWalkRun || fsm_id == kFsmWalkRun1 || fsm_id == kFsmTeleop;
}

bool shouldRestorePreReplayFsm(int fsm_id) {
  return fsm_id == kFsmWalkRun || fsm_id == kFsmWalkRun1;
}

std::string trimCopy(std::string value) {
  const auto begin = std::find_if_not(value.begin(), value.end(),
                                      [](unsigned char ch) { return std::isspace(ch) != 0; });
  const auto end = std::find_if_not(value.rbegin(), value.rend(),
                                    [](unsigned char ch) { return std::isspace(ch) != 0; })
                       .base();
  if (begin >= end) {
    return {};
  }
  return std::string(begin, end);
}

// Accepts both legacy and current effector names from recorded info.robot metadata.
bool parseEefName(const std::string& name, EefType& eef) {
  if (name == "none") {
    eef = EefType::None;
  } else if (name == "brainco") {
    eef = EefType::Brainco;
  } else if (name == "inspire") {
    eef = EefType::InspireFtp;
  } else if (name == "inspire_ftp") {
    eef = EefType::InspireFtp;
  } else if (name == "inspire_dfx") {
    eef = EefType::InspireDfx;
  } else if (name == "inspire_h1") {
    eef = EefType::InspireH1;
  } else if (name == "dex1") {
    eef = EefType::Dex1;
  } else if (name == "dex1_internal") {
    eef = EefType::Dex1Internal;
  } else if (name == "dex3") {
    eef = EefType::Dex3;
  } else {
    return false;
  }
  return true;
}

struct EpisodeMeta {
  json info;
  json text;
  bool has_info = false;
  bool has_text = false;
};

struct EpisodeData {
  EpisodeMeta meta;
  std::vector<json> frames;
};

struct ProblemSink {
  bool reported = false;
  std::string message;
};

class EpisodeReader {
 public:
  explicit EpisodeReader(const fs::path& path) {
    const mcap::Status open_status = reader_.open(path.string());
    if (!open_status.ok()) {
      throw std::runtime_error("failed to open episode " + path.string() + ": " +
                               open_status.message);
    }

    mcap::ReadMessageOptions options;
    options.topicFilter = [](std::string_view topic) {
      return topic == "/episode/meta" || topic == "/whole_body/frame";
    };
    ProblemSink sink;
    auto view = reader_.readMessages(
        [&sink](const mcap::Status& status) {
          if (!sink.reported) {
            sink.reported = true;
            sink.message = status.message;
          }
        },
        options);

    for (const auto& message_view : view) {
      const auto& message = message_view.message;
      if (!message_view.channel) {
        throw std::runtime_error("episode message has no schema: " + path.string());
      }
      const std::string payload(reinterpret_cast<const char*>(message.data),
                                static_cast<size_t>(message.dataSize));
      json decoded;
      try {
        decoded = json::parse(payload);
      } catch (const std::exception& e) {
        throw std::runtime_error(std::string("failed to parse MCAP JSON payload: ") + e.what());
      }
      if (message_view.channel->topic == "/episode/meta") {
        parseMeta(decoded, path);
      } else if (message_view.channel->topic == "/whole_body/frame") {
        parseFrame(decoded, path);
      }
    }
    if (!view.status().ok()) {
      throw std::runtime_error("failed to read episode " + path.string() + ": " +
                               (sink.reported ? sink.message : view.status().message));
    }
    if (!data_.meta.has_info || !data_.meta.has_text) {
      throw std::runtime_error("episode meta missing info/text records: " + path.string());
    }
    if (data_.frames.empty()) {
      throw std::runtime_error("no /whole_body/frame records found in: " + path.string());
    }
  }

  EpisodeData take() && { return std::move(data_); }

 private:
  void parseMeta(const json& message, const fs::path& path) {
    if (!message.is_object()) {
      throw std::runtime_error("/episode/meta payload is not a JSON object: " + path.string());
    }
    const auto info_it = message.find("info");
    if (info_it != message.end()) {
      if (!info_it->is_object()) {
        throw std::runtime_error("/episode/meta info is not an object: " + path.string());
      }
      meta_.info = *info_it;
      meta_.has_info = true;
    }
    const auto text_it = message.find("text");
    if (text_it != message.end()) {
      if (!text_it->is_object()) {
        throw std::runtime_error("/episode/meta text is not an object: " + path.string());
      }
      meta_.text = *text_it;
      meta_.has_text = true;
    }
    if (meta_.has_info && meta_.has_text) {
      data_.meta = meta_;
    }
  }

  void parseFrame(const json& message, const fs::path& path) {
    if (!message.is_object()) {
      throw std::runtime_error("/whole_body/frame payload is not a JSON object: " + path.string());
    }
    for (const char* key : {"idx", "sample_time_ns", "colors", "states", "actions"}) {
      if (!message.contains(key)) {
        throw std::runtime_error(std::string("/whole_body/frame missing required field: ") + key +
                                 ": " + path.string());
      }
    }
    if (!message.at("idx").is_number_integer() || !message.at("sample_time_ns").is_number_integer()) {
      throw std::runtime_error("/whole_body/frame idx or sample_time_ns has invalid type: " +
                               path.string());
    }
    if (!message.at("colors").is_object() || !message.at("states").is_object() ||
        !message.at("actions").is_object()) {
      throw std::runtime_error("/whole_body/frame contains malformed object fields: " +
                               path.string());
    }
    data_.frames.push_back(message);
  }

  mcap::McapReader reader_;
  EpisodeMeta meta_;
  EpisodeData data_;
};

// Reads a JSON array as a fixed-size double vector; returns false on size mismatch.
template <size_t N>
bool readNumericArray(const json& value, std::array<double, N>& out, const char* label,
                      size_t frame_index) {
  if (!value.is_array()) {
    throw std::runtime_error(std::string(label) + " is not an array");
  }
  if (value.size() != N) {
    WBC_LOG_WARN(kLogTag, "第 {} 帧 {} 长度 {}（期望 {}），跳过该字段", frame_index, label,
                 value.size(), N);
    return false;
  }
  for (size_t i = 0; i < N; ++i) {
    if (!value[i].is_number()) {
      throw std::runtime_error(std::string(label) + " contains a non-numeric value");
    }
    out[i] = value[i].get<double>();
  }
  return true;
}

// Publishes a single recorded frame; hand target dimensions vary by end-effector type.
void replayFrame(const json& frame, size_t frame_index, const std::string& mode,
                 robot::TeleopPublisher& publisher, eef::HandController& hand_controller,
                 bool& hand_length_warned) {
  const json& states = frame.at("states");
  const json& actions = frame.at("actions");

  auto applyHands = [&](const json& object, const char* key) {
    const auto it = object.find(key);
    if (it == object.end() || !it->is_array()) {
      return;
    }
    if (it->empty()) {
      return;
    }
    std::vector<double> targets;
    targets.reserve(it->size());
    for (const auto& value : *it) {
      if (!value.is_number()) {
        if (!hand_length_warned) {
          hand_length_warned = true;
          WBC_LOG_WARN(kLogTag, "第 {} 帧 {} 含非数值，跳过该字段", frame_index, key);
        }
        return;
      }
      targets.push_back(value.get<double>());
    }
    hand_controller.applyReplayTargets(targets);
  };

  if (mode == "action") {
    std::array<double, kActionPoseSize> action_frame{};
    if (readNumericArray(actions.at("frame"), action_frame, "actions.frame", frame_index)) {
      publisher.publish(std::vector<double>(action_frame.begin(), action_frame.end()));
    }
    applyHands(actions, "hand_cmd");
    return;
  }

  std::array<double, kStatePoseSize> state_pose{};
  if (readNumericArray(states.at("robot_q_current"), state_pose, "states.robot_q_current",
                       frame_index)) {
    std::vector<double> robot_pose(state_pose.begin(), state_pose.end());
    // Recorded quaternion order is (w, x, y, z); FSM 505 expects (x, y, z, w).
    robot_pose[3] = state_pose[4];
    robot_pose[4] = state_pose[5];
    robot_pose[5] = state_pose[6];
    robot_pose[6] = state_pose[3];
    publisher.publish(robot_pose);
    if (frame_index % 50 == 0) {
      WBC_LOG_INFO(kLogTag, "第 {} 帧: xyz=({:.3f},{:.3f},{:.3f})", frame_index, state_pose[0],
                   state_pose[1], state_pose[2]);
    }
  }
  applyHands(states, "hand_state");
}

// Waits for the FSM switch result; returns false on timeout or signal interruption.
bool waitFsmResult(robot::LocoCommandWorker& loco, uint64_t request_id, bool& rejected,
                   int& reject_code) {
  const auto deadline = std::chrono::steady_clock::now() + kFsmSwitchTimeout;
  while (!exitRequested() && std::chrono::steady_clock::now() < deadline) {
    const auto result = loco.lastSwitchResult();
    if (result.has_value() && result->request_id == request_id) {
      rejected = result->code != 0 || !result->called;
      reject_code = result->code;
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return false;
}

std::optional<int> waitFsmId(const robot::RobotStateMonitor& robot_state,
                             std::chrono::milliseconds timeout) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (!exitRequested()) {
    if (const auto fsm = robot_state.fsmId()) {
      return fsm;
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  return robot_state.fsmId();
}

// Default replay source: latest file in legacy 4-slot layout or newest dated episode directory.
fs::path defaultEpisodePath(const AppConfig& config) {
  const fs::path task_dir = fs::path(config.dataset_dir) / config.task_name;
  std::error_code ec;
  fs::path best;
  fs::file_time_type best_time{};
  auto consider = [&](const fs::path& path) {
    std::error_code call_ec;
    if (!fs::is_regular_file(path, call_ec) || call_ec) {
      return;
    }
    const auto write_time = fs::last_write_time(path, call_ec);
    if (call_ec) {
      return;
    }
    if (best.empty() || write_time > best_time) {
      best = path;
      best_time = write_time;
    }
  };
  for (int id = 0; id < 4; ++id) {
    char name[32];
    std::snprintf(name, sizeof(name), "episode_%04d.mcap", id);
    consider(task_dir / name);
  }
  if (best.empty() && fs::is_directory(task_dir, ec)) {
    for (const auto& entry : fs::directory_iterator(task_dir, ec)) {
      if (!entry.is_directory(ec)) {
        continue;
      }
      for (const auto& file : fs::directory_iterator(entry.path(), ec)) {
        if (file.is_regular_file(ec) && file.path().extension() == ".mcap") {
          consider(file.path());
        }
      }
    }
  }
  return best.empty() ? task_dir / "episode_0000.mcap" : best;
}

}  // namespace

std::string parseRecordedEef(const std::string& robot_info) {
  const auto separator = robot_info.find(' ');
  if (separator == std::string::npos) {
    throw std::runtime_error("failed to parse eef from info.robot: " + robot_info);
  }
  const std::string name = trimCopy(robot_info.substr(separator + 1));
  EefType ignored{};
  if (name.empty() || !parseEefName(name, ignored)) {
    throw std::runtime_error("unsupported eef type in info.robot: " + name);
  }
  return name;
}

bool eefFromRecordedName(const std::string& name, EefType& eef) {
  return parseEefName(name, eef);
}

ReplayMeta inspectReplayMeta(const fs::path& episode) {
  const fs::path episode_path = fs::absolute(episode);
  if (!fs::exists(episode_path)) {
    throw std::runtime_error("episode file not found: " + episode_path.string());
  }
  if (!fs::is_regular_file(episode_path)) {
    throw std::runtime_error("episode path is not a regular file: " + episode_path.string());
  }
  EpisodeReader reader(episode_path);
  EpisodeData data = std::move(reader).take();

  const auto& info = data.meta.info;
  const auto robot_it = info.find("robot");
  if (robot_it == info.end() || !robot_it->is_string()) {
    throw std::runtime_error("episode meta info.robot is missing or not a string");
  }
  const auto goal_it = data.meta.text.find("goal");
  if (goal_it == data.meta.text.end() || !goal_it->is_string()) {
    throw std::runtime_error("episode meta missing text.goal string");
  }
  ReplayMeta meta;
  meta.recorded_eef = parseRecordedEef(robot_it->get<std::string>());
  meta.goal = goal_it->get<std::string>();
  meta.frames = data.frames.size();
  return meta;
}

ReplayController::ReplayController(eef::HandController& hand_controller, EefType eef)
    : hand_controller_(hand_controller), eef_(eef) {}

int ReplayController::run(const ReplayOptions& options) {
  try {
    if (options.mode != "action" && options.mode != "state") {
      throw std::runtime_error("unsupported --replay_mode value: " + options.mode);
    }
    if (options.episode.empty()) {
      throw std::runtime_error("--replay_episode must not be empty");
    }
    if (!(options.hz > 0.0) || !(options.speed > 0.0)) {
      throw std::runtime_error("--replay_hz and --replay_speed must be greater than 0");
    }

    const fs::path episode_path = fs::absolute(options.episode);
    if (!fs::exists(episode_path)) {
      throw std::runtime_error("episode file not found: " + episode_path.string());
    }
    if (!fs::is_regular_file(episode_path)) {
      throw std::runtime_error("episode path is not a regular file: " + episode_path.string());
    }

    EpisodeReader reader(episode_path);
    const EpisodeData episode = std::move(reader).take();
    WBC_LOG_INFO(kLogTag, "Episode {}: {} 帧", episode_path.filename().string(),
                 episode.frames.size());

    robot::RobotStateMonitor robot_state;
    const std::optional<int> pre_replay_fsm = waitFsmId(robot_state, kSportModeStateTimeout);
    if (exitRequested()) {
      throw std::runtime_error("replay interrupted while waiting for rt/sportmodestate");
    }
    if (!pre_replay_fsm) {
      throw std::runtime_error("timeout waiting for rt/sportmodestate fsm_id before replay");
    }
    if (!isAllowedPreReplayFsm(*pre_replay_fsm)) {
      throw std::runtime_error("current real FSM is " + std::to_string(*pre_replay_fsm) +
                               ", only 801/802/505 allowed before replay");
    }
    const bool restore_pre_replay = shouldRestorePreReplayFsm(*pre_replay_fsm);
    WBC_LOG_INFO(kLogTag, "回放前运控状态: {}", *pre_replay_fsm);

    robot::LocoCommandWorker loco;
    if (!loco.start()) {
      throw std::runtime_error("failed to start loco worker for replay");
    }
    struct LocoGuard {
      robot::LocoCommandWorker& worker;
      ~LocoGuard() { worker.stop(); }
    } loco_guard{loco};

    robot::TeleopPublisher publisher;

    // Enter FSM 505.
    WBC_LOG_INFO(kLogTag, "进入 FSM 505（当前 {}）", *pre_replay_fsm);
    bool rejected = false;
    int reject_code = 0;
    const uint64_t enter_id = loco.requestFsmSwitch(kFsmTeleop);
    if (enter_id == 0) {
      throw std::runtime_error("failed to request FSM 505");
    }
    if (!waitFsmResult(loco, enter_id, rejected, reject_code)) {
      throw std::runtime_error(exitRequested() ? "replay interrupted before entering FSM 505"
                                               : "timeout waiting for SetFsmId(505)");
    }
    if (rejected) {
      throw std::runtime_error("SetFsmId(505) failed, ret=" + std::to_string(reject_code));
    }
    hand_controller_.applyFsmPreset(kFsmTeleop);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    const bool action_mode = options.mode == "action";
    const size_t frame_size = action_mode ? kActionPoseSize : kStatePoseSize;
    const std::string stream_name = action_mode ? kActionStreamName : kStateStreamName;
    if (!publisher.startStreamWithSize(stream_name, frame_size)) {
      throw std::runtime_error("failed to start publishing " + stream_name);
    }

    const auto frame_period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(1.0 / (options.hz * options.speed)));
    auto next_deadline = std::chrono::steady_clock::now();
    bool sent_any_frame = false;
    size_t frame_index = 0;
    size_t loop_count = 0;
    bool completed = false;
    bool hand_length_warned = false;

    while (!exitRequested()) {
      if (sent_any_frame) {
        const auto now_before_wait = std::chrono::steady_clock::now();
        if (now_before_wait < next_deadline) {
          std::this_thread::sleep_until(next_deadline);
        }
        if (exitRequested()) {
          break;
        }
      }

      replayFrame(episode.frames.at(frame_index), frame_index, options.mode, publisher,
                  hand_controller_, hand_length_warned);
      sent_any_frame = true;

      ++frame_index;
      if (frame_index >= episode.frames.size()) {
        if (options.loop) {
          frame_index = 0;
          ++loop_count;
          WBC_LOG_INFO(kLogTag, "循环回放（第 {} 轮）", loop_count);
        } else {
          completed = true;
          WBC_LOG_INFO(kLogTag, "回放完成");
          break;
        }
      }

      const auto now_after_frame = std::chrono::steady_clock::now();
      const auto candidate_deadline = next_deadline + frame_period;
      if (candidate_deadline <= now_after_frame) {
        next_deadline = now_after_frame + frame_period;
      } else {
        next_deadline = candidate_deadline;
      }
    }

    // Stop the publish stream before restoring the pre-replay FSM state.
    publisher.stopStream();
    if (restore_pre_replay) {
      const int restore_fsm = *pre_replay_fsm;
      WBC_LOG_INFO(kLogTag, "Restoring pre-replay FSM state {} ...", restore_fsm);
      bool restore_rejected = false;
      int restore_code = 0;
      const uint64_t restore_id = loco.requestFsmSwitch(restore_fsm);
      if (restore_id == 0) {
        WBC_LOG_WARN(kLogTag, "Unable to request FSM restore to {}", restore_fsm);
      } else if (!waitFsmResult(loco, restore_id, restore_rejected, restore_code)) {
        WBC_LOG_WARN(kLogTag, "Timed out restoring FSM state {}", restore_fsm);
      } else if (restore_rejected) {
        WBC_LOG_WARN(kLogTag, "Failed to restore FSM state {}, ret={}", restore_fsm, restore_code);
      } else {
        WBC_LOG_INFO(kLogTag, "FSM state restored to {}", restore_fsm);
      }
      hand_controller_.applyFsmPreset(restore_fsm);
    } else {
      WBC_LOG_INFO(kLogTag, "Keeping pre-replay FSM state {}", *pre_replay_fsm);
    }

    if (completed) {
      return 0;
    }
    WBC_LOG_INFO(kLogTag, "Received {}, replay stopped", signalName(g_signal));
    return 0;
  } catch (const std::exception& e) {
    if (exitRequested()) {
      WBC_LOG_INFO(kLogTag, "Received {}, exiting replay", signalName(g_signal));
      return 0;
    }
    WBC_LOG_ERROR(kLogTag, "{}", e.what());
    return 1;
  }
}

int runReplayMode(const AppConfig& config) {
  std::signal(SIGINT, signalHandler);
  std::signal(SIGTERM, signalHandler);
  std::signal(SIGPIPE, SIG_IGN);

  try {
    const fs::path episode = config.replay_episode.empty()
                                 ? defaultEpisodePath(config)
                                 : fs::path(config.replay_episode);
    const ReplayMeta meta = inspectReplayMeta(episode);
    WBC_LOG_INFO(kLogTag, "Episode {}：{} 帧，录制末端 {}，目标 \"{}\"",
                 fs::absolute(episode).string(), meta.frames, meta.recorded_eef, meta.goal);

    if (config.replay_check) {
      std::cout << "episode: " << fs::absolute(episode).string() << "\n"
                << "frames: " << meta.frames << "\n"
                << "recorded_eef: " << meta.recorded_eef << "\n"
                << "goal: " << meta.goal << "\n";
      std::fflush(nullptr);
      log::flush();
      std::_Exit(0);
    }

    EefType current_eef = config.eef;
    if (config.eef_auto) {
      if (!eefFromRecordedName(meta.recorded_eef, current_eef)) {
        throw std::runtime_error("unsupported recorded eef: " + meta.recorded_eef);
      }
      WBC_LOG_INFO(kLogTag, "--eef auto 解析为 {}", toString(current_eef));
    } else {
      EefType recorded_eef = EefType::None;
      if (!eefFromRecordedName(meta.recorded_eef, recorded_eef) || recorded_eef != current_eef) {
        throw std::runtime_error("recorded EEF " + meta.recorded_eef + " does not match current EEF " +
                                 toString(current_eef) + ", replay aborted.");
      }
    }

    robot::initializeDds(config.network_interface);
    auto hand_controller = eef::createHandController(current_eef);
    ReplayController controller(*hand_controller, current_eef);
    ReplayOptions options;
    options.episode = episode;
    options.hz = config.replay_hz;
    options.speed = config.replay_speed;
    options.mode = config.replay_mode;
    const int code = controller.run(options);
    std::fflush(nullptr);
    log::flush();
    std::_Exit(code);  // Skip DDS destructor teardown to avoid CycloneDDS shutdown races.
  } catch (const std::exception& e) {
    WBC_LOG_ERROR(kLogTag, "{}", e.what());
    std::fflush(nullptr);
    log::flush();
    std::_Exit(1);
  }
}

}  // namespace wbc::replay
