#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <spawn.h>
#include <signal.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <mutex>
#include <queue>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/idl/hg/SportModeState_.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/g1/audio/g1_audio_client.hpp>

#include "gamepad.hpp"

using namespace unitree::robot;
using namespace unitree_hg::msg::dds_;

extern char** environ;

// Install root: prefer the executable's deployment tree (<install>/release/remote),
// falling back to /home/unitree/wbc_install. Override with WBC_INSTALL_DIR or --install_dir.
// Layout:
//   release/wbc_pico_teleop_cpp                Teleop/replay binary (legacy root path also supported)
//   image_server/release/image_server          Image server (cwd image_server/release for sibling libs/)
//   data/<task_name>/episode_0000..0003.mcap   4-slot ring buffer recordings (legacy layout)
static std::filesystem::path g_install_dir;
static std::string g_task_name = "default_task";
static double g_replay_hz = 30.0;
static const char* kDefaultInstallDir = "/home/unitree/wbc_install";

std::filesystem::path resolveInstallDir() {
  if (const char* env = std::getenv("WBC_INSTALL_DIR"); env != nullptr && env[0] != '\0') {
    return std::filesystem::path(env);
  }
  std::error_code ec;
  const std::filesystem::path self = std::filesystem::read_symlink("/proc/self/exe", ec);
  if (!ec && !self.empty()) {
    const std::filesystem::path dir = self.parent_path();
    if (dir.filename() == "release" &&
        std::filesystem::is_regular_file(dir / "wbc_pico_teleop_cpp", ec) && !ec) {
      // WBC-Toolbox layout: <install>/release/remote; install root is parent dir.
      return dir.parent_path();
    }
    if (std::filesystem::is_regular_file(dir / "wbc_pico_teleop_cpp", ec) && !ec) {
      return dir;
    }
  }
  return std::filesystem::path(kDefaultInstallDir);
}

const std::filesystem::path& installDir() { return g_install_dir; }

std::string installPath(const std::string& relative) {
  return (g_install_dir / relative).string();
}

// Legacy 4-slot ring buffer paths: UP/DOWN/LEFT/RIGHT = episode_0000..0003.
std::string replayEpisodePath(int slot) {
  std::ostringstream name;
  name << "episode_" << std::setfill('0') << std::setw(4) << slot << ".mcap";
  return (g_install_dir / "data" / g_task_name / name.str()).string();
}

static constexpr int REPLAY_HZ = 30;
static const std::string REMOTE_BUILD_VERSION = "V1.3-remote-replay-fix";
static constexpr std::chrono::milliseconds KEY_CONFIRM_WINDOW{40};
static constexpr std::chrono::milliseconds REPLAY_RELEASE_STABLE_WINDOW{150};

static const std::string LOWSTATE_TOPIC = "rt/lowstate";

// ============================
// Global state
// ============================
std::atomic_bool g_running{true};

unitree::common::Gamepad g_gamepad;
unitree::common::REMOTE_DATA_RX g_rx;

ChannelSubscriberPtr<LowState_> g_lowstate_sub;
ChannelSubscriberPtr<SportModeState_> g_sport_sub;

// ============================
// FSM state
// ============================
std::atomic<int> g_fsm{0};  // 505 / 801

// ============================
// Key edge tracking
// ============================
enum class PendingKey {
  None,
  Start,
  Select,
  Up,
  Left,
  Down,
  Right,
};

enum class PendingReplayAction {
  None,
  Action1,
  Action2,
  Action3,
  Action4,
};

struct DigitalButtonState {
  bool start = false;
  bool select = false;
  bool dpad_up = false;
  bool dpad_down = false;
  bool dpad_left = false;
  bool dpad_right = false;
  bool button_a = false;
  bool button_b = false;
  bool button_x = false;
  bool button_y = false;
  bool button_r1 = false;
  bool button_l1 = false;
  bool button_r2 = false;
  bool button_l2 = false;
  bool button_f1 = false;
  bool button_f2 = false;
};

struct KeyEvent {
  bool start = false;
  bool select = false;
  bool up = false;
  bool left = false;
  bool down = false;
  bool right = false;
};

std::mutex g_key_mtx;
KeyEvent g_key_event;
DigitalButtonState g_digital_buttons;
PendingKey g_pending_key = PendingKey::None;
std::chrono::steady_clock::time_point g_pending_since;
bool g_chord_logged = false;

struct PendingReplayLaunch {
  PendingReplayAction action = PendingReplayAction::None;
  bool release_seen = false;
  std::chrono::steady_clock::time_point release_since;
};

DigitalButtonState readDigitalButtonState() {
  DigitalButtonState buttons;
  buttons.start = g_gamepad.start.pressed;
  buttons.select = g_gamepad.select.pressed;
  buttons.dpad_up = g_gamepad.up.pressed;
  buttons.dpad_down = g_gamepad.down.pressed;
  buttons.dpad_left = g_gamepad.left.pressed;
  buttons.dpad_right = g_gamepad.right.pressed;
  buttons.button_a = g_gamepad.A.pressed;
  buttons.button_b = g_gamepad.B.pressed;
  buttons.button_x = g_gamepad.X.pressed;
  buttons.button_y = g_gamepad.Y.pressed;
  buttons.button_r1 = g_gamepad.R1.pressed;
  buttons.button_l1 = g_gamepad.L1.pressed;
  buttons.button_r2 = g_gamepad.R2.pressed;
  buttons.button_l2 = g_gamepad.L2.pressed;
  buttons.button_f1 = g_gamepad.F1.pressed;
  buttons.button_f2 = g_gamepad.F2.pressed;
  return buttons;
}

int countPressedDigitalButtons(const DigitalButtonState& buttons) {
  return static_cast<int>(buttons.start) + static_cast<int>(buttons.select) +
         static_cast<int>(buttons.dpad_up) + static_cast<int>(buttons.dpad_down) +
         static_cast<int>(buttons.dpad_left) + static_cast<int>(buttons.dpad_right) +
         static_cast<int>(buttons.button_a) + static_cast<int>(buttons.button_b) +
         static_cast<int>(buttons.button_x) + static_cast<int>(buttons.button_y) +
         static_cast<int>(buttons.button_r1) + static_cast<int>(buttons.button_l1) +
         static_cast<int>(buttons.button_r2) + static_cast<int>(buttons.button_l2) +
         static_cast<int>(buttons.button_f1) + static_cast<int>(buttons.button_f2);
}

bool isPendingKeyPressed(const DigitalButtonState& buttons, PendingKey key) {
  switch (key) {
    case PendingKey::Start:
      return buttons.start;
    case PendingKey::Select:
      return buttons.select;
    case PendingKey::Up:
      return buttons.dpad_up;
    case PendingKey::Left:
      return buttons.dpad_left;
    case PendingKey::Down:
      return buttons.dpad_down;
    case PendingKey::Right:
      return buttons.dpad_right;
    case PendingKey::None:
      return false;
  }
  return false;
}

void setKeyEvent(PendingKey key) {
  switch (key) {
    case PendingKey::Start:
      g_key_event.start = true;
      break;
    case PendingKey::Select:
      g_key_event.select = true;
      break;
    case PendingKey::Up:
      g_key_event.up = true;
      break;
    case PendingKey::Left:
      g_key_event.left = true;
      break;
    case PendingKey::Down:
      g_key_event.down = true;
      break;
    case PendingKey::Right:
      g_key_event.right = true;
      break;
    case PendingKey::None:
      break;
  }
}

const char* keyLogText(PendingKey key) {
  switch (key) {
    case PendingKey::Start:
      return "[Remote] key: START";
    case PendingKey::Select:
      return "[Remote] key: SELECT";
    case PendingKey::Up:
      return "[Remote] key: UP -> action 0";
    case PendingKey::Left:
      return "[Remote] key: LEFT -> action 2";
    case PendingKey::Down:
      return "[Remote] key: DOWN -> action 1";
    case PendingKey::Right:
      return "[Remote] key: RIGHT -> action 3";
    case PendingKey::None:
      return "";
  }
  return "";
}

DigitalButtonState currentDigitalButtonState() {
  std::lock_guard<std::mutex> lk(g_key_mtx);
  return g_digital_buttons;
}

const char* replayActionName(PendingReplayAction action) {
  switch (action) {
    case PendingReplayAction::Action1:
      return "action 1";
    case PendingReplayAction::Action2:
      return "action 2";
    case PendingReplayAction::Action3:
      return "action 3";
    case PendingReplayAction::Action4:
      return "action 4";
    case PendingReplayAction::None:
      return "none";
  }
  return "none";
}

bool pendingReplayButtonPressed(const DigitalButtonState& buttons, PendingReplayAction action) {
  switch (action) {
    case PendingReplayAction::Action1:
      return buttons.dpad_up;
    case PendingReplayAction::Action2:
      return buttons.dpad_down;
    case PendingReplayAction::Action3:
      return buttons.dpad_left;
    case PendingReplayAction::Action4:
      return buttons.dpad_right;
    case PendingReplayAction::None:
      return false;
  }
  return false;
}

void signalHandler(int) {
  g_running.store(false);
}

// ============================
// Non-blocking TTS queue
// ============================
class TTSQueue {
 public:
  void start(unitree::robot::g1::AudioClient* client) {
    audio = client;
    worker = std::thread([this]() { loop(); });
  }

  void push(const std::string& msg) {
    std::lock_guard<std::mutex> lk(mtx);
    q.push(msg);
    cv.notify_one();
  }

  void stop() {
    running = false;
    cv.notify_all();
    if (worker.joinable())
      worker.join();
  }

 private:
  void loop() {
    while (running) {
      std::unique_lock<std::mutex> lk(mtx);
      cv.wait(lk, [&]() { return !q.empty() || !running; });

      if (!running)
        break;

      auto msg = q.front();
      q.pop();
      lk.unlock();

      if (audio) {
        audio->TtsMaker(msg.c_str(), 0);
      }
    }
  }

  std::atomic_bool running{true};
  std::queue<std::string> q;
  std::mutex mtx;
  std::condition_variable cv;
  std::thread worker;
  unitree::robot::g1::AudioClient* audio = nullptr;
};

TTSQueue g_tts;

// ============================
// Process management
// ============================
struct Proc {
  pid_t pid = -1;
  std::string name;
};

Proc teleop{-1, "wbc_pico_teleop_cpp"};
Proc image{-1, "image_server"};
Proc replay{-1, "replay"};

std::string processStatusText(int status) {
  std::ostringstream oss;
  if (WIFEXITED(status)) {
    oss << "exit=" << WEXITSTATUS(status);
  } else if (WIFSIGNALED(status)) {
    oss << "signal=" << WTERMSIG(status);
  } else {
    oss << "status=" << status;
  }
  return oss.str();
}

bool reapProc(Proc& p) {
  if (p.pid <= 0)
    return false;

  int status = 0;
  pid_t result = waitpid(p.pid, &status, WNOHANG);
  if (result == p.pid) {
    std::cout << "[Remote] " << p.name << " exited (" << processStatusText(status) << ")"
              << std::endl;
    p.pid = -1;
    return true;
  }

  if (result < 0) {
    if (errno == EINTR) {
      return false;
    }
    if (errno == ECHILD) {
      p.pid = -1;
      return true;
    }
    std::cerr << "[Remote] waitpid failed for " << p.name << ": " << std::strerror(errno)
              << std::endl;
  }

  return false;
}

bool waitProcExit(Proc& p, std::chrono::milliseconds timeout) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  do {
    if (reapProc(p)) {
      return true;
    }
    if (timeout.count() <= 0) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  } while (std::chrono::steady_clock::now() < deadline);

  return p.pid <= 0;
}

// Kill process group
void killProc(Proc& p) {
  if (p.pid <= 0)
    return;

  const pid_t pid = p.pid;
  std::cout << "[Remote] stopping " << p.name << " pid=" << pid << std::endl;

  if (kill(-pid, SIGTERM) != 0 && errno != ESRCH) {
    std::cerr << "[Remote] SIGTERM failed for " << p.name << ": " << std::strerror(errno)
              << std::endl;
  }

  // 5 s window: image_server restores stock video_hub_pc4 via SDK2 RPC (with retries) on exit;
  // a shorter timeout risks SIGKILL leaving the stock service stopped.
  if (waitProcExit(p, std::chrono::milliseconds(5000))) {
    return;
  }

  if (kill(-pid, SIGKILL) != 0 && errno != ESRCH) {
    std::cerr << "[Remote] SIGKILL failed for " << p.name << ": " << std::strerror(errno)
              << std::endl;
  }

  if (!waitProcExit(p, std::chrono::milliseconds(1000))) {
    std::cerr << "[Remote] failed to reap " << p.name << " pid=" << pid << std::endl;
  }
}

struct ProcessCommand {
  std::string executable;
  std::string working_directory;
  std::vector<std::string> argv;
};

std::string formatArgv(const std::vector<std::string>& argv) {
  std::ostringstream out;
  for (size_t i = 0; i < argv.size(); ++i) {
    if (i > 0) {
      out << ' ';
    }
    out << '"';
    for (char c : argv[i]) {
      if (c == '"' || c == '\\') {
        out << '\\';
      }
      out << c;
    }
    out << '"';
  }
  return out.str();
}

std::string currentWorkingDirectory() {
  try {
    return std::filesystem::current_path().string();
  } catch (const std::exception& e) {
    return std::string("<error: ") + e.what() + ">";
  }
}

void printSpawnDiagnostics(const ProcessCommand& command, const std::string& name) {
  std::cout << "[Remote] spawn method: posix_spawn" << std::endl;
  std::cout << "[Remote] executable=" << command.executable << std::endl;
  std::cout << "[Remote] cwd=" << currentWorkingDirectory() << std::endl;
  if (!command.working_directory.empty()) {
    std::cout << "[Remote] child cwd=" << command.working_directory << std::endl;
  }
  std::cout << "[Remote] uid=" << getuid() << std::endl;
  std::cout << "[Remote] euid=" << geteuid() << std::endl;
  std::cout << "[Remote] pid=" << getpid() << std::endl;
  std::cout << "[Remote] pgid=" << getpgid(0) << std::endl;
  std::cout << "[Remote] launch " << name << " argv: " << formatArgv(command.argv)
            << std::endl;
}

bool addWorkingDirectoryAction(posix_spawn_file_actions_t& file_actions,
                               const ProcessCommand& command, const std::string& name) {
  if (command.working_directory.empty()) {
    return true;
  }

#if defined(__GLIBC__)
  const int rc = posix_spawn_file_actions_addchdir_np(&file_actions,
                                                       command.working_directory.c_str());
  if (rc != 0) {
    std::cerr << "[Remote] posix_spawn addchdir failed for " << name << ": "
              << std::strerror(rc) << std::endl;
    return false;
  }
  return true;
#else
  std::cerr << "[Remote] posix_spawn chdir file action is unavailable for " << name
            << std::endl;
  return false;
#endif
}

// Non-blocking posix_spawn in a new process group; keeps fd >= 3 open.
pid_t launch(const ProcessCommand& command, const std::string& name) {
  if (command.executable.empty() || command.argv.empty()) {
    std::cerr << "[Remote] invalid launch command for " << name << std::endl;
    return -1;
  }

  std::vector<char*> argv;
  argv.reserve(command.argv.size() + 1);
  for (const std::string& arg : command.argv) {
    argv.push_back(const_cast<char*>(arg.c_str()));
  }
  argv.push_back(nullptr);

  printSpawnDiagnostics(command, name);

  posix_spawn_file_actions_t file_actions;
  int rc = posix_spawn_file_actions_init(&file_actions);
  if (rc != 0) {
    std::cerr << "[Remote] posix_spawn file_actions init failed for " << name << ": "
              << std::strerror(rc) << std::endl;
    return -1;
  }

  posix_spawnattr_t attr;
  rc = posix_spawnattr_init(&attr);
  if (rc != 0) {
    std::cerr << "[Remote] posix_spawn attr init failed for " << name << ": "
              << std::strerror(rc) << std::endl;
    posix_spawn_file_actions_destroy(&file_actions);
    return -1;
  }

  short flags = 0;
  flags |= POSIX_SPAWN_SETPGROUP;
  rc = posix_spawnattr_setflags(&attr, flags);
  if (rc != 0) {
    std::cerr << "[Remote] posix_spawn setflags failed for " << name << ": "
              << std::strerror(rc) << std::endl;
    posix_spawnattr_destroy(&attr);
    posix_spawn_file_actions_destroy(&file_actions);
    return -1;
  }

  rc = posix_spawnattr_setpgroup(&attr, 0);
  if (rc != 0) {
    std::cerr << "[Remote] posix_spawn setpgroup failed for " << name << ": "
              << std::strerror(rc) << std::endl;
    posix_spawnattr_destroy(&attr);
    posix_spawn_file_actions_destroy(&file_actions);
    return -1;
  }

  if (!addWorkingDirectoryAction(file_actions, command, name)) {
    posix_spawnattr_destroy(&attr);
    posix_spawn_file_actions_destroy(&file_actions);
    return -1;
  }

  pid_t pid = -1;
  rc = posix_spawn(&pid, command.executable.c_str(), &file_actions, &attr, argv.data(), environ);

  posix_spawnattr_destroy(&attr);
  posix_spawn_file_actions_destroy(&file_actions);

  if (rc != 0) {
    std::cerr << "[Remote] posix_spawn failed for " << name << ": " << std::strerror(rc)
              << std::endl;
    return -1;
  }

  const pid_t pgid = getpgid(pid);
  if (pgid < 0) {
    std::cerr << "[Remote] getpgid failed for spawned " << name << " pid=" << pid << ": "
              << std::strerror(errno) << std::endl;
  } else {
    std::cout << "[Remote] spawned " << name << " pid=" << pid << " pgid=" << pgid
              << std::endl;
    if (pgid != pid) {
      std::cerr << "[Remote] warning: spawned " << name << " pgid " << pgid
                << " != pid " << pid << std::endl;
    }
  }

  return pid;
}

std::string teleopBinaryPath() {
  const std::string legacy = installPath("release/wbc_pico_teleop_cpp");
  std::error_code ec;
  if (std::filesystem::is_regular_file(legacy, ec) && !ec) return legacy;
  return installPath("wbc_pico_teleop_cpp");
}

ProcessCommand buildTeleopCommand(const std::string& eef, const std::string& network_interface) {
  ProcessCommand command;
  command.executable = teleopBinaryPath();
  command.working_directory = installDir().string();
  command.argv = {command.executable, "--eef", eef};
  if (!network_interface.empty()) {
    command.argv.push_back("--network_interface");
    command.argv.push_back(network_interface);
  }
  command.argv.push_back("--record");
  return command;
}

ProcessCommand buildImageServerCommand() {
  ProcessCommand command;
  // Prefer WBC-Toolbox layout (<install>/image_server/release/image_server);
  // fall back to flat layout (<install>/image_server/image_server).
  const std::string legacy_dir = installPath("image_server/release");
  const std::string legacy_bin = legacy_dir + "/image_server";
  std::error_code ec;
  if (std::filesystem::is_regular_file(legacy_bin, ec) && !ec) {
    command.executable = legacy_bin;
    command.working_directory = legacy_dir;
  } else {
    command.executable = installPath("image_server/image_server");
    command.working_directory = installPath("image_server");
  }
  command.argv = {command.executable};
  return command;
}

ProcessCommand buildReplayCommand(const std::string& episode, const std::string& eef,
                                  const std::string& network_interface) {
  ProcessCommand command;
  command.executable = teleopBinaryPath();
  command.working_directory = installDir().string();
  command.argv = {command.executable, "--eef", eef};
  if (!network_interface.empty()) {
    command.argv.push_back("--network_interface");
    command.argv.push_back(network_interface);
  }
  command.argv.push_back("--replay");
  command.argv.push_back("--replay_episode");
  command.argv.push_back(episode);
  command.argv.push_back("--replay_mode");
  command.argv.push_back("action");
  command.argv.push_back("--replay_hz");
  command.argv.push_back(std::to_string(g_replay_hz));
  return command;
}

bool startTeleop(const std::string& eef, const std::string& network_interface) {
  teleop.pid = launch(buildTeleopCommand(eef, network_interface), teleop.name);
  if (teleop.pid <= 0) {
    return false;
  }

  if (!network_interface.empty()) {
    // image_server takes no CLI flags; pass the configured interface via env (e.g., eth10 on G1+).
    setenv("WBC_NETWORK_INTERFACE", network_interface.c_str(), 1);
  }
  image.pid = launch(buildImageServerCommand(), image.name);
  if (image.pid <= 0) {
    killProc(teleop);
    return false;
  }

  return true;
}

void startReplay(const std::string& episode, const std::string& eef,
                 const std::string& network_interface, bool running_teleop) {
  if (running_teleop) {
    std::cout << "[Remote] replay rejected: teleop is running" << std::endl;
    g_tts.push("请先关闭遥操");
    return;
  }

  if (replay.pid > 0) {
    std::cout << "[Remote] replay rejected: another replay is running" << std::endl;
    g_tts.push("动作正在播放");
    return;
  }

  replay.pid = launch(buildReplayCommand(episode, eef, network_interface), replay.name);
  if (replay.pid <= 0) {
    g_tts.push("动作启动失败");
  }
}

void stopReplayGracefully() {
  if (replay.pid <= 0) {
    return;
  }
  std::cout << "[Remote] START pressed while replay is running; stopping replay" << std::endl;
  killProc(replay);
  g_tts.push("动作已停止");
}

std::string replayEpisodeForAction(PendingReplayAction action) {
  int slot = 0;
  switch (action) {
    case PendingReplayAction::Action2:
      slot = 1;
      break;
    case PendingReplayAction::Action3:
      slot = 2;
      break;
    case PendingReplayAction::Action4:
      slot = 3;
      break;
    case PendingReplayAction::Action1:
    case PendingReplayAction::None:
      break;
  }
  return replayEpisodePath(slot);
}

void requestReplayAfterRelease(PendingReplayLaunch& pending, PendingReplayAction action,
                               bool running_teleop) {
  if (running_teleop) {
    std::cout << "[Remote] replay rejected: teleop is running" << std::endl;
    g_tts.push("请先关闭遥操");
    return;
  }
  if (replay.pid > 0) {
    std::cout << "[Remote] replay rejected: another replay is running" << std::endl;
    g_tts.push("动作正在播放");
    return;
  }
  if (pending.action != PendingReplayAction::None) {
    std::cout << "[Remote] replay request ignored: " << replayActionName(pending.action)
              << " is already pending" << std::endl;
    return;
  }

  pending.action = action;
  pending.release_seen = false;
  std::cout << "[Remote] " << replayActionName(action)
            << " pending: waiting for all buttons to release" << std::endl;
}

void cancelPendingReplay(PendingReplayLaunch& pending, const std::string& reason) {
  if (pending.action == PendingReplayAction::None) {
    return;
  }
  std::cout << "[Remote] pending " << replayActionName(pending.action)
            << " canceled: " << reason << std::endl;
  pending = PendingReplayLaunch{};
}

void processPendingReplayLaunch(PendingReplayLaunch& pending, const std::string& eef,
                                const std::string& network_interface, bool running_teleop) {
  if (pending.action == PendingReplayAction::None) {
    return;
  }
  if (running_teleop) {
    cancelPendingReplay(pending, "teleop is running");
    return;
  }
  if (replay.pid > 0) {
    cancelPendingReplay(pending, "replay is already running");
    return;
  }

  const DigitalButtonState buttons = currentDigitalButtonState();
  const int pressed_button_count = countPressedDigitalButtons(buttons);
  const auto now = std::chrono::steady_clock::now();

  if (pressed_button_count == 0) {
    if (!pending.release_seen) {
      pending.release_seen = true;
      pending.release_since = now;
      return;
    }
    if (now - pending.release_since >= REPLAY_RELEASE_STABLE_WINDOW) {
      const PendingReplayAction action = pending.action;
      pending = PendingReplayLaunch{};
      startReplay(replayEpisodeForAction(action), eef, network_interface, running_teleop);
    }
    return;
  }

  if (!pending.release_seen && pressed_button_count == 1 &&
      pendingReplayButtonPressed(buttons, pending.action)) {
    return;
  }

  cancelPendingReplay(pending, "additional button input before stable release");
}

std::filesystem::path checkedDataDir() {
  const std::string data_dir_text = installPath("data");
  if (data_dir_text.empty()) {
    throw std::runtime_error("DATA_DIR is empty");
  }

  const std::filesystem::path data_dir = std::filesystem::path(data_dir_text).lexically_normal();
  if (data_dir.empty()) {
    throw std::runtime_error("DATA_DIR is empty after normalization");
  }
  if (data_dir == std::filesystem::path("/")) {
    throw std::runtime_error("DATA_DIR must not be /");
  }
  if (data_dir == std::filesystem::path(".")) {
    throw std::runtime_error("DATA_DIR must not be .");
  }
  if (!data_dir.is_absolute()) {
    throw std::runtime_error("DATA_DIR must be absolute");
  }
  if (data_dir.filename() != "data") {
    throw std::runtime_error("DATA_DIR leaf directory must be data");
  }
  return data_dir;
}

void clearDataDir() {
  try {
    const std::filesystem::path data_dir = checkedDataDir();
    std::filesystem::remove_all(data_dir);
    std::filesystem::create_directories(data_dir);
    std::cout << "[Remote] DATA CLEARED: " << data_dir.string() << std::endl;
    g_tts.push("数据已全部清空");
  } catch (const std::exception& e) {
    std::cerr << "[Remote] failed to clear data: " << e.what() << std::endl;
    g_tts.push("数据清空失败");
  }
}

// ============================
// FSM constraints
// ============================
bool allowStart() {
  int fsm = g_fsm.load();

  std::cout << "[Remote] current FSM = " << fsm << std::endl;

  return (fsm == 505 || fsm == 801);
}

// ============================
// DDS callbacks
// ============================
void lowStateHandler(const void* msg) {
  const auto& state = *(LowState_*)msg;

  // remote
  std::memcpy(g_rx.buff, &state.wireless_remote()[0], 40);
  g_gamepad.update(g_rx.RF_RX);

  static DigitalButtonState last_buttons;

  const DigitalButtonState buttons = readDigitalButtonState();
  PendingKey edge_key = PendingKey::None;
  int remote_edge_count = 0;
  auto recordRemoteEdge = [&](bool edge, PendingKey key) {
    if (edge) {
      edge_key = key;
      ++remote_edge_count;
    }
  };

  recordRemoteEdge(buttons.start && !last_buttons.start, PendingKey::Start);
  recordRemoteEdge(buttons.select && !last_buttons.select, PendingKey::Select);
  recordRemoteEdge(buttons.dpad_up && !last_buttons.dpad_up, PendingKey::Up);
  recordRemoteEdge(buttons.dpad_left && !last_buttons.dpad_left, PendingKey::Left);
  recordRemoteEdge(buttons.dpad_down && !last_buttons.dpad_down, PendingKey::Down);
  recordRemoteEdge(buttons.dpad_right && !last_buttons.dpad_right, PendingKey::Right);

  const int pressed_button_count = countPressedDigitalButtons(buttons);
  int chord_log_count = 0;

  {
    std::lock_guard<std::mutex> lk(g_key_mtx);
    g_digital_buttons = buttons;

    if (pressed_button_count > 1) {
      g_pending_key = PendingKey::None;
      if (!g_chord_logged) {
        g_chord_logged = true;
        chord_log_count = pressed_button_count;
      }
    } else {
      g_chord_logged = false;
      if (pressed_button_count == 0) {
        g_pending_key = PendingKey::None;
      }
      if (remote_edge_count == 1 && pressed_button_count == 1 && isPendingKeyPressed(buttons, edge_key)) {
        g_pending_key = edge_key;
        g_pending_since = std::chrono::steady_clock::now();
      }
    }
  }

  if (chord_log_count > 1) {
    std::cout << "[Remote] key chord ignored: " << chord_log_count << " digital buttons pressed" << std::endl;
  }

  last_buttons = buttons;
}

// ============================
// Sport FSM DDS callback
// ============================
void sportStateHandler(const void* msg) {
  const auto& state = *(SportModeState_*)msg;

  int fsm = state.fsm_id();

  g_fsm.store(fsm);

  static int last_fsm = -1;

  if (last_fsm != fsm) {
    std::cout << "[Remote] FSM ID = " << fsm << std::endl;

    last_fsm = fsm;
  }
}

// ============================
// key consume
// ============================
void processPendingKeyEvents() {
  PendingKey confirmed_key = PendingKey::None;

  {
    std::lock_guard<std::mutex> lk(g_key_mtx);
    if (g_pending_key == PendingKey::None) {
      return;
    }

    const auto now = std::chrono::steady_clock::now();
    if (now - g_pending_since < KEY_CONFIRM_WINDOW) {
      return;
    }

    const int pressed_button_count = countPressedDigitalButtons(g_digital_buttons);
    if (pressed_button_count == 1 && isPendingKeyPressed(g_digital_buttons, g_pending_key)) {
      confirmed_key = g_pending_key;
      setKeyEvent(confirmed_key);
    }

    g_pending_key = PendingKey::None;
  }

  if (confirmed_key != PendingKey::None) {
    std::cout << keyLogText(confirmed_key) << std::endl;
  }
}

KeyEvent consumeKeys() {
  std::lock_guard<std::mutex> lk(g_key_mtx);
  KeyEvent k = g_key_event;
  g_key_event = KeyEvent{};
  return k;
}

struct RemoteConfig {
  std::string eef = "dex1";
  std::string network_interface = "eth0";
};

void printUsage(const char* argv0) {
  std::cout << "Usage: " << argv0 << " [--net IFACE] [--install_dir DIR] [--task_name NAME]"
            << " [--replay_hz HZ]"
            << " [--eef brainco|inspire|inspire_ftp|inspire_dfx|inspire_h1|dex1|dex1_internal|dex3|none]\n"
            << "Environment: WBC_INSTALL_DIR (default /home/unitree/wbc_install), "
               "WBC_REPLAY_HZ (default 30)\n";
}

bool isValidEef(const std::string& eef) {
  return eef == "brainco" || eef == "inspire" || eef == "inspire_h1" || eef == "inspire_ftp" ||
         eef == "inspire_dfx" || eef == "dex1" || eef == "dex1_internal" || eef == "dex3" ||
         eef == "none";
}

RemoteConfig parseArgs(int argc, char** argv) {
  RemoteConfig config;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto requireValue = [&](const char* name) -> std::string {
      if (i + 1 >= argc) {
        throw std::runtime_error(std::string("missing value for ") + name);
      }
      return argv[++i];
    };

    if (arg == "--install_dir") {
      g_install_dir = requireValue("--install_dir");
    } else if (arg == "--task_name") {
      g_task_name = requireValue("--task_name");
    } else if (arg == "--replay_hz") {
      g_replay_hz = std::stod(requireValue("--replay_hz"));
      if (!(g_replay_hz > 0.0)) {
        throw std::runtime_error("--replay_hz must be greater than 0");
      }
    } else if (arg == "--eef") {
      config.eef = requireValue("--eef");
      if (!isValidEef(config.eef)) {
        throw std::runtime_error("invalid --eef value: " + config.eef);
      }
    } else if (arg == "--net" || arg == "--network_interface") {
      config.network_interface = requireValue(arg.c_str());
    } else if (arg == "--record") {
      std::cout << "[Remote] option " << arg
                << " is ignored; START always launches teleop with --record" << std::endl;
    } else if (arg == "--help" || arg == "-h") {
      printUsage(argv[0]);
      std::exit(0);
    } else {
      throw std::runtime_error("unknown argument: " + arg);
    }
  }

  return config;
}

void updateChildProcessState(bool& running_teleop) {
  if (running_teleop && reapProc(teleop)) {
    killProc(image);
    running_teleop = false;
  }
  reapProc(image);
  reapProc(replay);
}

void rejectClearData(const std::string& reason) {
  std::cout << "[Remote] clear data rejected: " << reason << std::endl;
  g_tts.push("系统运行中，不能清空数据");
}

// ============================
// main
// ============================
int main(int argc, char** argv) {
  std::signal(SIGINT, signalHandler);
  std::signal(SIGTERM, signalHandler);

  RemoteConfig config;
  try {
      config = parseArgs(argc, argv);
  } catch (const std::exception& e) {
    std::cerr << e.what() << std::endl;
    printUsage(argv[0]);
    return 1;
  }

  if (g_install_dir.empty()) {
    g_install_dir = resolveInstallDir();
  }
  if (const char* env_hz = std::getenv("WBC_REPLAY_HZ"); env_hz != nullptr && env_hz[0] != '\0') {
    // Fall back to env var for compatibility with legacy toolbox scripts.
    try {
      const double value = std::stod(env_hz);
      if (value > 0.0) {
        g_replay_hz = value;
      }
    } catch (const std::exception&) {
      std::cerr << "[Remote] ignoring invalid WBC_REPLAY_HZ=" << env_hz << std::endl;
    }
  }

  std::cout << "[Remote] build: " << REMOTE_BUILD_VERSION << std::endl;
  std::cout << "[Remote] EEF: " << config.eef << std::endl;
  std::cout << "[Remote] install_dir: " << g_install_dir.string() << std::endl;
  std::cout << "[Remote] task_name: " << g_task_name << std::endl;
  std::cout << "[Remote] network_interface: " << config.network_interface << std::endl;
  ChannelFactory::Instance()->Init(0, config.network_interface);

  g_lowstate_sub.reset(new ChannelSubscriber<LowState_>(LOWSTATE_TOPIC));
  g_lowstate_sub->InitChannel(lowStateHandler, 1);

  g_sport_sub.reset(new ChannelSubscriber<SportModeState_>("rt/sportmodestate"));
  g_sport_sub->InitChannel(sportStateHandler, 1);

  // audio
  unitree::robot::g1::AudioClient audio;
  audio.Init();
  audio.SetVolume(100);

  g_tts.start(&audio);

  std::cout << "[Remote] stable controller started\n";

  bool running_teleop = false;
  PendingReplayLaunch pending_replay;

  while (g_running.load()) {
    updateChildProcessState(running_teleop);
    processPendingKeyEvents();

    auto k = consumeKeys();

    // ======================
    // START button: toggle teleop
    // ======================
    if (k.start) {
      if (replay.pid > 0) {
        cancelPendingReplay(pending_replay, "START pressed");
        stopReplayGracefully();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        continue;
      }

      cancelPendingReplay(pending_replay, "START pressed");
      if (running_teleop) {
        killProc(teleop);
        killProc(image);

        running_teleop = false;

        g_tts.push("遥操系统已关闭");
      } else {
        if (!allowStart()) {
          g_tts.push("当前不允许启动遥操");
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
          continue;
        }

        if (startTeleop(config.eef, config.network_interface)) {
          running_teleop = true;
          g_tts.push("遥操系统已启动");
        } else {
          running_teleop = false;
          killProc(teleop);
          killProc(image);
          g_tts.push("遥操系统启动失败");
        }
      }
    }

    if (k.select) {
      cancelPendingReplay(pending_replay, "SELECT pressed");
      if (running_teleop) {
        rejectClearData("teleop is running");
      } else if (replay.pid > 0) {
        rejectClearData("replay is running");
      } else {
        clearDataDir();
      }
    }

    // Legacy mapping: UP=episode_0000, DOWN=0001, LEFT=0002, RIGHT=0003.
    if (k.up) {
      requestReplayAfterRelease(pending_replay, PendingReplayAction::Action1, running_teleop);
    }
    if (k.down) {
      requestReplayAfterRelease(pending_replay, PendingReplayAction::Action2, running_teleop);
    }
    if (k.left) {
      requestReplayAfterRelease(pending_replay, PendingReplayAction::Action3, running_teleop);
    }
    if (k.right) {
      requestReplayAfterRelease(pending_replay, PendingReplayAction::Action4, running_teleop);
    }

    processPendingReplayLaunch(pending_replay, config.eef, config.network_interface, running_teleop);

    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  killProc(teleop);
  killProc(image);
  killProc(replay);
  g_tts.stop();

  return 0;
}
