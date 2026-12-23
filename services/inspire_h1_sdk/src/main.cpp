#include <fcntl.h>
#include <spdlog/spdlog.h>
#include <sys/select.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unitree/idl/go2/MotorCmds_.hpp>
#include <unitree/idl/go2/MotorStates_.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <vector>

#include "dds/Subscription.h"
#include "param.h"

namespace {

using MotorCmds = unitree_go::msg::dds_::MotorCmds_;
using MotorStates = unitree_go::msg::dds_::MotorStates_;

constexpr std::size_t kDof = 6;
constexpr uint8_t kLeftId = 1;
constexpr uint8_t kRightId = 2;
constexpr uint32_t kBaudrate = 115200;
constexpr uint16_t kAngleSetRegister = 1040;
constexpr uint16_t kForceSetRegister = 1046;
constexpr uint16_t kSpeedSetRegister = 1052;
constexpr uint16_t kAngleActRegister = 1064;
constexpr uint16_t kModeRegister = 1100;
constexpr int16_t kDefaultForce = 6000;
constexpr uint8_t kReadRegisterCmd = 0x11;
constexpr uint8_t kWriteRegisterCmd = 0x12;
constexpr uint8_t kAngleRegisterBytes = 12;
constexpr uint8_t kSpeedRegisterBytes = 12;
constexpr auto kScanInterval = std::chrono::seconds(2);
constexpr auto kFrameTimeout = std::chrono::milliseconds(150);
constexpr auto kLoopPeriod = std::chrono::milliseconds(500);

const std::array<int16_t, kDof> kAngleMin{850, 850, 850, 850, 950, 670};
const std::array<int16_t, kDof> kAngleMax{1600, 1600, 1600, 1600, 1350, 1700};
constexpr int16_t kSpeedMin = 0;
constexpr int16_t kSpeedMax = 4000;

std::atomic_bool running{true};

void signalHandler(int) {
  running = false;
}

std::string joinPorts(const std::vector<std::string>& ports) {
  std::ostringstream oss;
  for (std::size_t i = 0; i < ports.size(); ++i) {
    if (i != 0) {
      oss << ", ";
    }
    oss << ports[i];
  }
  return oss.str();
}

std::vector<std::string> getAvailableSerialPorts() {
  std::vector<std::string> ports;
  std::error_code ec;
  for (const auto& entry : std::filesystem::directory_iterator("/dev", ec)) {
    if (ec) {
      spdlog::warn("Failed to scan /dev: {}", ec.message());
      break;
    }

    const auto path = entry.path().string();
    const auto filename = entry.path().filename().string();
    if (filename.rfind("ttyUSB", 0) == 0 || filename.rfind("ttyACM", 0) == 0) {
      ports.push_back(path);
    }
  }

  std::sort(ports.begin(), ports.end());
  spdlog::info("Available serial ports: {}", ports.empty() ? "(none)" : joinPorts(ports));
  return ports;
}

uint8_t checksum(const std::vector<uint8_t>& frame, std::size_t begin, std::size_t end) {
  uint32_t sum = 0;
  for (std::size_t i = begin; i < end; ++i) {
    sum += frame[i];
  }
  return static_cast<uint8_t>(sum & 0xff);
}

void appendChecksum(std::vector<uint8_t>& frame) {
  frame.push_back(checksum(frame, 2, frame.size()));
}

uint8_t lowByte(uint16_t value) {
  return static_cast<uint8_t>(value & 0xff);
}

uint8_t highByte(uint16_t value) {
  return static_cast<uint8_t>((value >> 8) & 0xff);
}

float normalizeAngle(int16_t angle, std::size_t index) {
  const auto min = static_cast<float>(kAngleMin[index]);
  const auto max = static_cast<float>(kAngleMax[index]);
  return std::clamp((static_cast<float>(angle) - min) / (max - min), 0.0f, 1.0f);
}

int16_t commandAngle(float q, std::size_t index) {
  if (!std::isfinite(q)) {
    return kAngleMin[index];
  }

  const auto ratio = std::clamp(q, 0.0f, 1.0f);
  const auto raw = static_cast<float>(kAngleMin[index]) +
                   ratio * static_cast<float>(kAngleMax[index] - kAngleMin[index]);

  const auto rounded = static_cast<int>(std::lround(raw));
  const auto clamped =
      std::clamp(rounded, static_cast<int>(kAngleMin[index]), static_cast<int>(kAngleMax[index]));
  return static_cast<int16_t>(clamped);
}

int16_t commandSpeed(float dq) {
  if (!std::isfinite(dq) || dq <= 0.0f) {
    return kSpeedMax;
  }

  const auto raw = std::clamp(dq, 0.0f, 1.0f) * static_cast<float>(kSpeedMax);
  const auto rounded = static_cast<int>(std::lround(raw));
  const auto clamped =
      std::clamp(rounded, static_cast<int>(kSpeedMin), static_cast<int>(kSpeedMax));
  return static_cast<int16_t>(clamped);
}

std::vector<uint8_t> makeReadRegisterFrame(uint8_t id, uint16_t address, uint8_t bytes) {
  std::vector<uint8_t> frame{
      0xeb, 0x90, id, 0x04, kReadRegisterCmd, lowByte(address), highByte(address), bytes,
  };
  appendChecksum(frame);
  return frame;
}

std::vector<uint8_t> makeWriteSixInt16Frame(uint8_t id, uint16_t address, uint8_t bytes,
                                            const std::array<int16_t, kDof>& values) {
  std::vector<uint8_t> frame{
      0xeb,
      0x90,
      id,
      static_cast<uint8_t>(bytes + 3),
      kWriteRegisterCmd,
      lowByte(address),
      highByte(address),
  };

  for (const auto value : values) {
    const auto raw = static_cast<uint16_t>(value);
    frame.push_back(lowByte(raw));
    frame.push_back(highByte(raw));
  }

  appendChecksum(frame);
  return frame;
}

std::runtime_error systemError(const std::string& action, const std::string& port) {
  return std::runtime_error(action + " " + port + " failed: " + std::strerror(errno));
}

speed_t baudToTermios(uint32_t baudrate) {
  switch (baudrate) {
    case 9600:
      return B9600;
    case 19200:
      return B19200;
    case 38400:
      return B38400;
    case 57600:
      return B57600;
    case 115200:
      return B115200;
#ifdef B230400
    case 230400:
      return B230400;
#endif
#ifdef B460800
    case 460800:
      return B460800;
#endif
#ifdef B921600
    case 921600:
      return B921600;
#endif
    default:
      throw std::invalid_argument("unsupported serial baudrate: " + std::to_string(baudrate));
  }
}

class SerialPort {
 public:
  SerialPort(std::string port, uint32_t baudrate, std::chrono::milliseconds read_timeout)
      : port_(std::move(port)), read_timeout_(read_timeout) {
    fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      throw systemError("open", port_);
    }

    try {
      configure(baudrate);
    } catch (...) {
      ::close(fd_);
      fd_ = -1;
      throw;
    }
  }

  ~SerialPort() {
    if (fd_ >= 0) {
      ::close(fd_);
    }
  }

  SerialPort(const SerialPort&) = delete;
  SerialPort& operator=(const SerialPort&) = delete;

  void flushInput() {
    if (::tcflush(fd_, TCIFLUSH) != 0) {
      throw systemError("flush input", port_);
    }
  }

  void flushOutput() {
    if (::tcflush(fd_, TCOFLUSH) != 0) {
      throw systemError("flush output", port_);
    }
  }

  void flush() {
    if (::tcdrain(fd_) != 0) {
      throw systemError("drain", port_);
    }
  }

  std::size_t write(const std::vector<uint8_t>& data) {
    std::size_t total = 0;
    while (total < data.size()) {
      if (!waitForFd(false, std::chrono::milliseconds(100))) {
        continue;
      }

      const auto written = ::write(fd_, data.data() + total, data.size() - total);
      if (written > 0) {
        total += static_cast<std::size_t>(written);
        continue;
      }

      if (written < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) {
        continue;
      }

      throw systemError("write", port_);
    }

    return total;
  }

  std::size_t read(uint8_t* data, std::size_t size) {
    if (size == 0 || !waitForFd(true, read_timeout_)) {
      return 0;
    }

    const auto bytes = ::read(fd_, data, size);
    if (bytes > 0) {
      return static_cast<std::size_t>(bytes);
    }

    if (bytes == 0 || errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
      return 0;
    }

    throw systemError("read", port_);
  }

 private:
  void configure(uint32_t baudrate) {
    termios options{};
    if (::tcgetattr(fd_, &options) != 0) {
      throw systemError("get attributes", port_);
    }

    options.c_iflag = 0;
    options.c_oflag = 0;
    options.c_lflag = 0;
    options.c_cflag = CS8 | CLOCAL | CREAD;
    options.c_cc[VMIN] = 0;
    options.c_cc[VTIME] = 1;

    const auto speed = baudToTermios(baudrate);
    if (::cfsetispeed(&options, speed) != 0 || ::cfsetospeed(&options, speed) != 0) {
      throw systemError("set baudrate", port_);
    }

    if (::tcsetattr(fd_, TCSANOW, &options) != 0) {
      throw systemError("set attributes", port_);
    }

    flushInput();
    flushOutput();
  }

  bool waitForFd(bool readable, std::chrono::milliseconds timeout) {
    fd_set set;
    FD_ZERO(&set);
    FD_SET(fd_, &set);

    timeval tv{};
    tv.tv_sec = static_cast<long>(timeout.count() / 1000);
    tv.tv_usec = static_cast<long>((timeout.count() % 1000) * 1000);

    const int ret = readable ? ::select(fd_ + 1, &set, nullptr, nullptr, &tv)
                             : ::select(fd_ + 1, nullptr, &set, nullptr, &tv);

    if (ret > 0) {
      return true;
    }
    if (ret == 0 || errno == EINTR) {
      return false;
    }
    throw systemError(readable ? "wait read" : "wait write", port_);
  }

  std::string port_;
  std::chrono::milliseconds read_timeout_;
  int fd_{-1};
};

class H1Bus {
 public:
  explicit H1Bus(std::string port)
      : port_(std::move(port)), serial_(port_, kBaudrate, std::chrono::milliseconds(30)) {
    serial_.flushInput();
    serial_.flushOutput();
  }

  const std::string& port() const {
    return port_;
  }

  bool ping(uint8_t id) {
    std::array<int16_t, kDof> angles{};
    return readAngles(id, angles, false);
  }

  bool writeAngles(uint8_t id, const std::array<int16_t, kDof>& angles) {
    return writeSixInt16(id, kAngleSetRegister, kAngleRegisterBytes, angles, "angles");
  }

  bool writeSpeeds(uint8_t id, const std::array<int16_t, kDof>& speeds) {
    return writeSixInt16(id, kSpeedSetRegister, kSpeedRegisterBytes, speeds, "speeds");
  }

  bool initialize(uint8_t id) {
    const std::array<int16_t, kDof> mode{};
    std::array<int16_t, kDof> speeds{};
    std::array<int16_t, kDof> forces{};
    speeds.fill(kSpeedMax);
    forces.fill(kDefaultForce);

    bool ok = true;
    if (!writeSixInt16(id, kModeRegister, kAngleRegisterBytes, mode, "mode")) {
      spdlog::warn("{} mode init ID {} did not receive an ACK", port_, static_cast<int>(id));
      ok = false;
    }
    if (!writeSixInt16(id, kSpeedSetRegister, kSpeedRegisterBytes, speeds, "speeds")) {
      spdlog::warn("{} speed init ID {} did not receive an ACK", port_, static_cast<int>(id));
      ok = false;
    }
    if (!writeSixInt16(id, kForceSetRegister, kAngleRegisterBytes, forces, "force")) {
      spdlog::warn("{} force init ID {} did not receive an ACK", port_, static_cast<int>(id));
      ok = false;
    }
    return ok;
  }

  bool writeSixInt16(uint8_t id, uint16_t address, uint8_t bytes,
                     const std::array<int16_t, kDof>& values, const char* name) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto frame = makeWriteSixInt16Frame(id, address, bytes, values);
    try {
      serial_.flushInput();
      serial_.write(frame);
      serial_.flush();

      std::vector<uint8_t> response;
      return readExpectedFrame(id, kWriteRegisterCmd, response, kFrameTimeout);
    } catch (const std::exception& e) {
      spdlog::warn("{} write {} ID {} failed: {}", port_, name, static_cast<int>(id), e.what());
      return false;
    }
  }

  bool readAngles(uint8_t id, std::array<int16_t, kDof>& angles, bool log_error = true) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto frame = makeReadRegisterFrame(id, kAngleActRegister, kAngleRegisterBytes);
    try {
      serial_.flushInput();
      serial_.write(frame);
      serial_.flush();

      const auto deadline = std::chrono::steady_clock::now() + kFrameTimeout;
      while (std::chrono::steady_clock::now() < deadline) {
        std::vector<uint8_t> response;
        if (!readExpectedFrame(id, kReadRegisterCmd, response, timeLeft(deadline))) {
          return false;
        }

        if (response.size() != 20 || response[3] != kAngleRegisterBytes + 3 ||
            response[5] != lowByte(kAngleActRegister) ||
            response[6] != highByte(kAngleActRegister)) {
          continue;
        }

        for (std::size_t i = 0; i < kDof; ++i) {
          const auto lo = static_cast<uint16_t>(response[7 + 2 * i]);
          const auto hi = static_cast<uint16_t>(response[8 + 2 * i]) << 8;
          angles[i] = static_cast<int16_t>(lo | hi);
        }
        return true;
      }
    } catch (const std::exception& e) {
      if (log_error) {
        spdlog::warn("{} read ID {} failed: {}", port_, static_cast<int>(id), e.what());
      }
    }
    return false;
  }

 private:
  static std::chrono::milliseconds timeLeft(const std::chrono::steady_clock::time_point& deadline) {
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      return std::chrono::milliseconds(0);
    }
    return std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now);
  }

  bool readExact(uint8_t* data, std::size_t size,
                 const std::chrono::steady_clock::time_point& deadline) {
    std::size_t total = 0;
    while (total < size && std::chrono::steady_clock::now() < deadline) {
      const auto bytes = serial_.read(data + total, size - total);
      total += bytes;
    }
    return total == size;
  }

  bool readFrame(std::vector<uint8_t>& frame, std::chrono::milliseconds timeout) {
    if (timeout.count() <= 0) {
      return false;
    }

    const auto deadline = std::chrono::steady_clock::now() + timeout;
    std::optional<uint8_t> previous;
    while (std::chrono::steady_clock::now() < deadline) {
      uint8_t byte = 0;
      if (!readExact(&byte, 1, deadline)) {
        return false;
      }

      if (previous &&
          ((*previous == 0xeb && byte == 0x90) || (*previous == 0x90 && byte == 0xeb))) {
        frame = {*previous, byte};
        break;
      }

      previous = byte;
    }

    if (frame.size() != 2) {
      return false;
    }

    uint8_t id_and_len[2] = {};
    if (!readExact(id_and_len, sizeof(id_and_len), deadline)) {
      return false;
    }
    frame.push_back(id_and_len[0]);
    frame.push_back(id_and_len[1]);

    const auto payload_len = static_cast<std::size_t>(id_and_len[1]);
    if (payload_len == 0 || payload_len > 64) {
      return false;
    }

    uint8_t cmd = 0;
    if (!readExact(&cmd, 1, deadline)) {
      return false;
    }
    frame.push_back(cmd);

    // Write ACK is always 9 bytes; read ACK is 8 + Register_Length bytes.
    const std::size_t trailing = (cmd == kWriteRegisterCmd) ? 4u : payload_len;
    if (cmd != kWriteRegisterCmd && cmd != kReadRegisterCmd) {
      return false;
    }

    frame.resize(5 + trailing);
    if (!readExact(frame.data() + 5, trailing, deadline)) {
      return false;
    }

    return checksum(frame, 2, frame.size() - 1) == frame.back();
  }

  bool readExpectedFrame(uint8_t id, uint8_t cmd, std::vector<uint8_t>& frame,
                         std::chrono::milliseconds timeout) {
    if (timeout.count() <= 0) {
      return false;
    }

    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      std::vector<uint8_t> candidate;
      if (!readFrame(candidate, timeLeft(deadline))) {
        return false;
      }

      if (candidate.size() >= 5 && candidate[2] == id && candidate[4] == cmd) {
        frame = std::move(candidate);
        return true;
      }
    }

    return false;
  }

  std::string port_;
  SerialPort serial_;
  std::mutex mutex_;
};

class CommandSubscription : public unitree::robot::SubscriptionBase<MotorCmds> {
 public:
  explicit CommandSubscription(const std::string& topic)
      : unitree::robot::SubscriptionBase<MotorCmds>(topic) {
    msg_.cmds().resize(kDof);
  }

  uint64_t updates() const {
    return updates_.load(std::memory_order_relaxed);
  }

  MotorCmds copyMessage() {
    std::lock_guard<std::mutex> lock(mutex_);
    return msg_;
  }

 protected:
  void post_communication() override {
    updates_.fetch_add(1, std::memory_order_relaxed);
  }

 private:
  std::atomic_uint64_t updates_{0};
};

struct HandConnection {
  std::shared_ptr<H1Bus> bus;
  std::string port;
};

struct DiscoveredHands {
  HandConnection left;
  HandConnection right;
};

std::optional<DiscoveredHands> scanOnce(bool allow_partial) {
  const auto ports = getAvailableSerialPorts();
  if (ports.empty()) {
    return std::nullopt;
  }

  DiscoveredHands hands;

  for (const auto& port : ports) {
    std::shared_ptr<H1Bus> bus;
    try {
      bus = std::make_shared<H1Bus>(port);
    } catch (const std::exception& e) {
      spdlog::warn("Failed to open {}: {}", port, e.what());
      continue;
    }

    bool keep_bus = false;
    if (!hands.left.bus && bus->ping(kLeftId)) {
      hands.left = {bus, port};
      keep_bus = true;
      spdlog::info("Found left H1 hand: ID {} on {}", static_cast<int>(kLeftId), port);
    }

    if (!hands.right.bus && bus->ping(kRightId)) {
      hands.right = {bus, port};
      keep_bus = true;
      spdlog::info("Found right H1 hand: ID {} on {}", static_cast<int>(kRightId), port);
    }

    if (!keep_bus) {
      spdlog::debug("No H1 hand found on {}", port);
    }
  }

  if (hands.left.bus && hands.right.bus) {
    return hands;
  }

  if (allow_partial && (hands.left.bus || hands.right.bus)) {
    return hands;
  }

  spdlog::warn("Waiting for both H1 hands. left={}, right={}",
               hands.left.bus ? hands.left.port : "missing",
               hands.right.bus ? hands.right.port : "missing");
  return std::nullopt;
}

DiscoveredHands waitForHands(bool allow_partial) {
  while (running) {
    if (auto hands = scanOnce(allow_partial)) {
      return *hands;
    }

    const auto wake_time = std::chrono::steady_clock::now() + kScanInterval;
    while (running && std::chrono::steady_clock::now() < wake_time) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }

  return {};
}

struct HandEndpoint {
  std::string name;
  uint8_t id{};
  std::shared_ptr<H1Bus> bus;
  std::shared_ptr<CommandSubscription> cmd_sub;
  std::unique_ptr<unitree::robot::ChannelPublisher<MotorStates>> state_pub;
  MotorStates state_msg_;
  uint64_t last_cmd_update{0};
  std::array<int16_t, kDof> command{};
  std::array<int16_t, kDof> speeds{};
  std::array<int16_t, kDof> last_state{};
  bool has_command{false};
};

void initializeStateMessage(MotorStates& msg) {
  msg.states().resize(kDof);
  for (auto& state : msg.states()) {
    state.mode() = 0;
    state.q() = 0.0f;
    state.dq() = 0.0f;
    state.ddq() = 0.0f;
    state.tau_est() = 0.0f;
    state.q_raw() = 0.0f;
    state.dq_raw() = 0.0f;
    state.ddq_raw() = 0.0f;
    state.temperature() = 0;
    state.lost() = 1;
  }
}

HandEndpoint makeEndpoint(const std::string& name, uint8_t id, std::shared_ptr<H1Bus> bus,
                          const std::string& cmd_topic, const std::string& state_topic) {
  HandEndpoint endpoint;
  endpoint.name = name;
  endpoint.id = id;
  endpoint.bus = std::move(bus);
  endpoint.cmd_sub = std::make_shared<CommandSubscription>(cmd_topic);
  endpoint.state_pub = std::make_unique<unitree::robot::ChannelPublisher<MotorStates>>(state_topic);
  endpoint.state_pub->InitChannel();
  initializeStateMessage(endpoint.state_msg_);
  if (endpoint.bus->initialize(id)) {
    spdlog::info("{} hand initialized (mode=0, speed={}, force={})", name, kSpeedMax,
                 kDefaultForce);
  }
  return endpoint;
}

bool updateCommand(HandEndpoint& hand) {
  const auto updates = hand.cmd_sub->updates();
  if (updates == hand.last_cmd_update) {
    return false;
  }

  const auto msg = hand.cmd_sub->copyMessage();
  hand.last_cmd_update = updates;

  if (msg.cmds().size() < kDof) {
    spdlog::warn("{} command ignored: expected {} joints, got {}", hand.name, kDof,
                 msg.cmds().size());
    return false;
  }

  for (std::size_t i = 0; i < kDof; ++i) {
    hand.command[i] = commandAngle(msg.cmds()[i].q(), i);
    hand.speeds[i] = commandSpeed(msg.cmds()[i].dq());
  }
  hand.has_command = true;
  return true;
}

void publishState(HandEndpoint& hand, const std::array<int16_t, kDof>& angles, bool ok) {
  for (std::size_t i = 0; i < kDof; ++i) {
    auto& state = hand.state_msg_.states()[i];
    const auto q_raw = static_cast<float>(angles[i]);
    const auto q = normalizeAngle(angles[i], i);
    state.mode() = 0;
    state.q() = q;
    state.dq() = 0.0f;
    state.ddq() = 0.0f;
    state.tau_est() = 0.0f;
    state.q_raw() = q_raw;
    state.dq_raw() = 0.0f;
    state.ddq_raw() = 0.0f;
    state.lost() = ok ? 0 : 1;
  }

  hand.state_pub->Write(hand.state_msg_);
}

void updateHand(HandEndpoint& hand) {
  if (updateCommand(hand)) {
    if (!hand.bus->writeSpeeds(hand.id, hand.speeds)) {
      spdlog::warn("{} speed write did not receive an ACK", hand.name);
    }
    if (!hand.bus->writeAngles(hand.id, hand.command)) {
      spdlog::warn("{} angle write did not receive an ACK", hand.name);
    }
  }

  std::array<int16_t, kDof> angles = hand.last_state;
  const bool ok = hand.bus->readAngles(hand.id, angles);
  if (ok) {
    hand.last_state = angles;
  }
  publishState(hand, angles, ok);
}

}  // namespace

int main(int argc, char** argv) {
  std::signal(SIGINT, signalHandler);
  std::signal(SIGTERM, signalHandler);

  const auto vm = param::helper(argc, argv);
  const bool allow_partial = vm["allow-partial"].as<bool>();
  unitree::robot::ChannelFactory::Instance()->Init(0, vm["network_interface"].as<std::string>());

  if (allow_partial) {
    spdlog::info(
        "Scanning serial ports every 2 seconds until at least one H1 "
        "hand is connected");
  } else {
    spdlog::info(
        "Scanning serial ports every 2 seconds until both H1 hands "
        "are connected");
  }

  auto hands = waitForHands(allow_partial);
  if (!running || (!hands.left.bus && !hands.right.bus)) {
    spdlog::info("Interrupted before any hand was connected");
    return 0;
  }

  if (!allow_partial && (!hands.left.bus || !hands.right.bus)) {
    spdlog::info("Interrupted before both hands were connected");
    return 0;
  }

  std::optional<HandEndpoint> left;
  std::optional<HandEndpoint> right;

  if (hands.left.bus) {
    spdlog::info("Left H1 hand connected. ID {} on {}", static_cast<int>(kLeftId), hands.left.port);
    left = makeEndpoint("left", kLeftId, hands.left.bus, "rt/inspire_h1/left/cmd",
                        "rt/inspire_h1/left/state");
  }

  if (hands.right.bus) {
    spdlog::info("Right H1 hand connected. ID {} on {}", static_cast<int>(kRightId),
                 hands.right.port);
    right = makeEndpoint("right", kRightId, hands.right.bus, "rt/inspire_h1/right/cmd",
                         "rt/inspire_h1/right/state");
  }

  while (running) {
    const auto start = std::chrono::steady_clock::now();
    if (left) {
      updateHand(*left);
    }
    if (right) {
      updateHand(*right);
    }

    const auto elapsed = std::chrono::steady_clock::now() - start;
    if (elapsed < kLoopPeriod) {
      std::this_thread::sleep_for(kLoopPeriod - elapsed);
    }
  }

  spdlog::info("exit.");
  return 0;
}
