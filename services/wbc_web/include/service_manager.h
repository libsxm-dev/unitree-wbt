#pragma once
// Subprocess management, CLI argument construction, and launch diagnostics for wbc_web.

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <signal.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <fstream>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace wbc::web {

inline std::string formatCommand(const std::string& path,
                                 const std::vector<std::string>& args) {
  std::ostringstream oss;
  oss << path;
  for (const auto& arg : args) {
    oss << ' ';
    if (arg.find_first_of(" \t\n\"'") != std::string::npos) {
      oss << '"' << arg << '"';
    } else {
      oss << arg;
    }
  }
  return oss.str();
}

inline std::string sanitizeSingleLine(std::string text, size_t max_len = 400) {
  for (char& c : text) {
    if (c == '\r' || c == '\n' || c == '\t') {
      c = ' ';
    }
  }
  std::string out;
  out.reserve(text.size());
  bool prev_space = false;
  for (char c : text) {
    const bool is_space = (c == ' ');
    if (is_space && prev_space) continue;
    out.push_back(c);
    prev_space = is_space;
  }
  while (!out.empty() && out.front() == ' ') out.erase(out.begin());
  while (!out.empty() && out.back() == ' ') out.pop_back();
  if (out.size() > max_len) {
    out = out.substr(out.size() - max_len);
  }
  return out;
}

inline std::string readFileTail(const std::string& path, size_t max_bytes = 2048) {
  if (path.empty()) return {};
  std::ifstream in(path, std::ios::binary);
  if (!in.is_open()) return {};
  in.seekg(0, std::ios::end);
  const std::streamoff size = in.tellg();
  if (size <= 0) return {};
  const std::streamoff start =
      size > static_cast<std::streamoff>(max_bytes)
          ? size - static_cast<std::streamoff>(max_bytes)
          : 0;
  in.seekg(start, std::ios::beg);
  std::string data;
  data.resize(static_cast<size_t>(size - start));
  in.read(data.data(), static_cast<std::streamsize>(data.size()));
  data.resize(static_cast<size_t>(in.gcount()));
  return sanitizeSingleLine(std::move(data), 400);
}

inline bool isValidTeleopName(const std::string& name) {
  return name.empty() || name == "_arm_loco" || name == "_robot" ||
         name == "_smpl_stable" || name == "_smpl_fast";
}

// Build wbc_pico_teleop_cpp args without legacy --api (avoids forcing the old data/ layout).
inline std::vector<std::string> buildPicoArgs(const std::string& eef,
                                              const std::string& network_interface,
                                              const std::string& teleop_name = {}) {
  std::vector<std::string> args{"--eef", eef};
  if (!network_interface.empty()) {
    args.push_back("--network_interface");
    args.push_back(network_interface);
  }
  if (!teleop_name.empty()) {
    args.push_back("--name");
    args.push_back(teleop_name);
  }
  return args;
}

// Non-blocking check for whether a local TCP port is listening (e.g., 8085).
inline bool isLocalPortListening(int port, int timeout_ms = 100) {
  if (port <= 0 || port > 65535) return false;
  const int fd = socket(AF_INET, SOCK_STREAM, 0);
  if (fd < 0) return false;

  const int flags = fcntl(fd, F_GETFL, 0);
  if (flags >= 0) {
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);
  }

  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(static_cast<uint16_t>(port));
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);

  const int rc = connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
  bool listening = false;
  if (rc == 0) {
    listening = true;
  } else if (errno == EINPROGRESS) {
    fd_set wfds;
    FD_ZERO(&wfds);
    FD_SET(fd, &wfds);
    timeval tv{};
    tv.tv_sec = timeout_ms / 1000;
    tv.tv_usec = (timeout_ms % 1000) * 1000;
    if (select(fd + 1, nullptr, &wfds, nullptr, &tv) > 0) {
      int so_error = 0;
      socklen_t len = sizeof(so_error);
      if (getsockopt(fd, SOL_SOCKET, SO_ERROR, &so_error, &len) == 0 && so_error == 0) {
        listening = true;
      }
    }
  }
  close(fd);
  return listening;
}

inline int openWritableLogFile(const std::string& preferred_path,
                               const std::string& fallback_name,
                               std::string& actual_path) {
  actual_path = preferred_path;
  int fd = open(preferred_path.c_str(), O_WRONLY | O_CREAT | O_APPEND, 0644);
  if (fd >= 0) {
    return fd;
  }
  // Fall back to a per-UID log file if the preferred path is unwritable (e.g., owned by root).
  const std::string fallback =
      "/tmp/wbc_web_" + fallback_name + "_" + std::to_string(geteuid()) + ".log";
  fd = open(fallback.c_str(), O_WRONLY | O_CREAT | O_APPEND, 0644);
  if (fd >= 0) {
    actual_path = fallback;
    return fd;
  }
  actual_path = preferred_path;
  return -1;
}

struct ManagedProcessConfig {
  std::string path;
  std::string working_dir;
  std::string log_path;
  std::vector<std::string> args;
  int nice_adjustment = 0;
  std::vector<std::pair<std::string, std::string>> env;
  int stability_wait_ms = 250;
};

struct ManagedProcessState {
  bool running = false;
  pid_t pid = -1;
  int last_exit_code = -1;
  int last_term_signal = 0;
  std::string last_command;
  std::string last_log_path;
};

class ManagedProcess {
 public:
  explicit ManagedProcess(std::string name) : name_(std::move(name)) {}

  ~ManagedProcess() { stop(); }

  ManagedProcess(const ManagedProcess&) = delete;
  ManagedProcess& operator=(const ManagedProcess&) = delete;

  bool start(ManagedProcessConfig config, std::string& error) {
    stop();

    const std::string cmd = formatCommand(config.path, config.args);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      starting_ = true;
      launch_done_ = false;
      launch_ok_ = false;
      pid_ = -1;
      last_exit_code_ = -1;
      last_term_signal_ = 0;
      last_command_ = cmd;
      last_log_path_ = config.log_path;
      error_.clear();
    }

    const int wait_ms = std::max(0, config.stability_wait_ms);
    const std::string log_path = config.log_path;

    std::cerr << "[wbc_web] launching " << name_ << ": cwd=" << config.working_dir
              << " cmd=" << cmd << " log=" << log_path << std::endl;

    thread_ = std::thread(&ManagedProcess::run, this, std::move(config));

    {
      std::unique_lock<std::mutex> lock(mutex_);
      if (!cv_.wait_for(lock, std::chrono::seconds(2), [&] { return launch_done_; })) {
        lock.unlock();
        stop();
        error = name_ + " launch timed out (cmd: " + cmd + ")";
        std::cerr << "[wbc_web] " << error << std::endl;
        return false;
      }
      if (!launch_ok_) {
        error = error_.empty() ? (name_ + " launch failed (cmd: " + cmd + ")") : error_;
        lock.unlock();
        stop();
        std::cerr << "[wbc_web] " << error << std::endl;
        return false;
      }
    }

    if (wait_ms > 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(wait_ms));
    }

    const auto current = state();
    if (!current.running) {
      std::ostringstream oss;
      oss << name_ << " exited immediately";
      if (current.last_term_signal > 0) {
        oss << " (signal=" << current.last_term_signal << ")";
      } else if (current.last_exit_code >= 0) {
        oss << " (exit_code=" << current.last_exit_code << ")";
      }
      const std::string tail = readFileTail(current.last_log_path);
      if (!tail.empty()) {
        oss << " | log: " << tail;
      }
      oss << " | cmd: " << cmd;
      error = oss.str();
      std::cerr << "[wbc_web] " << error << std::endl;
      return false;
    }

    std::cerr << "[wbc_web] started " << name_ << " pid=" << current.pid
              << " log=" << current.last_log_path << std::endl;
    return true;
  }

  void stop() {
    pid_t pid_to_kill = -1;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      pid_to_kill = pid_;
    }

    if (pid_to_kill > 0) {
      kill(pid_to_kill, SIGTERM);
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
      for (;;) {
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (!running_ || pid_ != pid_to_kill) break;
        }
        if (std::chrono::steady_clock::now() >= deadline) {
          kill(pid_to_kill, SIGKILL);
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
    }

    if (thread_.joinable()) {
      thread_.join();
    }

    {
      std::lock_guard<std::mutex> lock(mutex_);
      pid_ = -1;
      running_ = false;
      starting_ = false;
      launch_done_ = false;
      launch_ok_ = false;
    }
  }

  ManagedProcessState state() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return {running_, pid_, last_exit_code_, last_term_signal_, last_command_, last_log_path_};
  }

 private:
  static void writeLogHeader(int fd, const ManagedProcessConfig& config,
                             const std::string& cmd) {
    if (fd < 0) return;
    std::ostringstream oss;
    oss << "\n--- [wbc_web] launch cwd=" << config.working_dir
        << " uid=" << geteuid() << " cmd=" << cmd << " ---\n";
    const std::string text = oss.str();
    const ssize_t ignored = write(fd, text.data(), text.size());
    (void)ignored;
  }

  static void execChild(const ManagedProcessConfig& config, std::vector<char*>& argv,
                        const std::string& cmd, int log_fd) {
    if (log_fd >= 0) {
      dup2(log_fd, STDOUT_FILENO);
      dup2(log_fd, STDERR_FILENO);
      close(log_fd);
    }

    if (chdir(config.working_dir.c_str()) != 0) {
      const std::string msg =
          "[wbc_web child] chdir(" + config.working_dir + ") failed: " + std::strerror(errno) + "\n";
      const ssize_t ignored = write(STDERR_FILENO, msg.data(), msg.size());
      (void)ignored;
      _exit(126);
    }
    setenv("PWD", config.working_dir.c_str(), 1);
    for (const auto& [name, value] : config.env) {
      setenv(name.c_str(), value.c_str(), 1);
    }
    if (config.nice_adjustment > 0) {
      setpriority(PRIO_PROCESS, 0, config.nice_adjustment);
    }

    const int stdin_fd = open("/dev/null", O_RDONLY);
    if (stdin_fd >= 0) {
      dup2(stdin_fd, STDIN_FILENO);
      close(stdin_fd);
    }

    const long max_fd = std::max<long>(sysconf(_SC_OPEN_MAX), 1024);
    for (int fd = 3; fd < max_fd; ++fd) {
      close(fd);
    }

    execv(config.path.c_str(), argv.data());
    const std::string msg =
        "[wbc_web child] execv(" + cmd + ") failed: " + std::strerror(errno) + "\n";
    const ssize_t ignored = write(STDERR_FILENO, msg.data(), msg.size());
    (void)ignored;
    _exit(127);
  }

  void finishLaunch(bool ok, std::string error, pid_t pid) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      pid_ = pid;
      running_ = ok && pid > 0;
      starting_ = false;
      launch_done_ = true;
      launch_ok_ = ok;
      error_ = std::move(error);
    }
    cv_.notify_all();
  }

  void run(ManagedProcessConfig config) {
    struct stat st {};
    if (stat(config.path.c_str(), &st) != 0) {
      finishLaunch(false,
                   config.path + " does not exist (" + std::strerror(errno) + ")", -1);
      return;
    }
    if (!S_ISREG(st.st_mode)) {
      finishLaunch(false, config.path + " is not a regular file", -1);
      return;
    }
    if (access(config.path.c_str(), X_OK) != 0) {
      finishLaunch(false,
                   config.path + " is not executable (" + std::strerror(errno) + ")", -1);
      return;
    }

    std::string actual_log_path;
    const int log_fd = openWritableLogFile(config.log_path, name_, actual_log_path);
    if (log_fd < 0) {
      std::cerr << "[wbc_web] warning: cannot open log file " << config.log_path
                << " (" << std::strerror(errno) << ")" << std::endl;
    } else if (actual_log_path != config.log_path) {
      std::cerr << "[wbc_web] warning: log file " << config.log_path
                << " not writable, falling back to " << actual_log_path << std::endl;
    }

    const std::string cmd = formatCommand(config.path, config.args);
    writeLogHeader(log_fd, config, cmd);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      last_log_path_ = actual_log_path;
    }

    std::vector<std::string> argv_storage;
    argv_storage.reserve(config.args.size() + 1);
    argv_storage.push_back(config.path);
    argv_storage.insert(argv_storage.end(), config.args.begin(), config.args.end());

    std::vector<char*> argv;
    argv.reserve(argv_storage.size() + 1);
    for (auto& arg : argv_storage) {
      argv.push_back(arg.data());
    }
    argv.push_back(nullptr);

    const pid_t child_pid = fork();
    if (child_pid < 0) {
      if (log_fd >= 0) close(log_fd);
      finishLaunch(false,
                   "fork failed for " + name_ + ": " + std::strerror(errno), -1);
      return;
    }

    if (child_pid == 0) {
      execChild(config, argv, cmd, log_fd);
    }

    if (log_fd >= 0) close(log_fd);
    finishLaunch(true, {}, child_pid);

    int status = 0;
    while (waitpid(child_pid, &status, 0) < 0) {
      if (errno != EINTR) {
        break;
      }
    }

    int exit_code = -1;
    int term_signal = 0;
    if (WIFEXITED(status)) {
      exit_code = WEXITSTATUS(status);
    } else if (WIFSIGNALED(status)) {
      term_signal = WTERMSIG(status);
    }

    std::cerr << "[wbc_web] process exited: " << name_ << " pid=" << child_pid
              << " exit_code=" << exit_code << " signal=" << term_signal << std::endl;

    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (pid_ == child_pid) {
        pid_ = -1;
        running_ = false;
        last_exit_code_ = exit_code;
        last_term_signal_ = term_signal;
      }
    }
    cv_.notify_all();
  }

  std::string name_;
  mutable std::mutex mutex_;
  std::condition_variable cv_;
  std::thread thread_;
  pid_t pid_ = -1;
  bool running_ = false;
  bool starting_ = false;
  bool launch_done_ = false;
  bool launch_ok_ = false;
  int last_exit_code_ = -1;
  int last_term_signal_ = 0;
  std::string last_command_;
  std::string last_log_path_;
  std::string error_;
};

}  // namespace wbc::web
