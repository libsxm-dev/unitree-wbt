#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <utility>
#include <vector>

#include "inspire_hand_ctrl.hpp"
#include "inspire_hand_state.hpp"
#include "inspire_hand_touch.hpp"

namespace {

std::atomic_bool g_running{true};
volatile std::sig_atomic_t g_stop_signal = 0;
std::mutex g_print_mutex;

void SignalHandler(int) {
  g_stop_signal = 1;
}

bool ShouldRun() {
  return g_running && g_stop_signal == 0;
}

void PrintLine(const std::string& line) {
  std::lock_guard<std::mutex> lock(g_print_mutex);
  std::cout << line << std::endl;
}

void PrintError(const std::string& line) {
  std::lock_guard<std::mutex> lock(g_print_mutex);
  std::cerr << line << std::endl;
}

uint16_t ReadBe16(const uint8_t* data) {
  return static_cast<uint16_t>((static_cast<uint16_t>(data[0]) << 8) | data[1]);
}

void AppendBe16(std::vector<uint8_t>& data, uint16_t value) {
  data.push_back(static_cast<uint8_t>((value >> 8) & 0xff));
  data.push_back(static_cast<uint8_t>(value & 0xff));
}

bool SendAll(int fd, const uint8_t* data, size_t size) {
  size_t sent = 0;
  while (sent < size) {
    const ssize_t rc = ::send(fd, data + sent, size - sent, 0);
    if (rc <= 0) {
      return false;
    }
    sent += static_cast<size_t>(rc);
  }
  return true;
}

bool RecvAll(int fd, uint8_t* data, size_t size) {
  size_t received = 0;
  while (received < size) {
    const ssize_t rc = ::recv(fd, data + received, size - received, 0);
    if (rc <= 0) {
      return false;
    }
    received += static_cast<size_t>(rc);
  }
  return true;
}

class ModbusTcpClient {
 public:
  ModbusTcpClient(std::string ip, uint16_t port, uint8_t unit_id)
      : ip_(std::move(ip)), port_(port), unit_id_(unit_id) {}

  ~ModbusTcpClient() {
    Close();
  }

  ModbusTcpClient(const ModbusTcpClient&) = delete;
  ModbusTcpClient& operator=(const ModbusTcpClient&) = delete;

  void ConnectWithRetries(int max_retries, std::chrono::seconds retry_delay) {
    int retries = 0;
    while (retries < max_retries && ShouldRun()) {
      try {
        ConnectOnce();
        PrintLine("Modbus client connected successfully.");
        return;
      } catch (const std::exception& e) {
        ++retries;
        PrintError("Connection attempt " + std::to_string(retries) + " failed: " + e.what());

        if (retries >= max_retries) {
          break;
        }

        PrintLine("Retrying in " + std::to_string(retry_delay.count()) + " seconds...");
        std::this_thread::sleep_for(retry_delay);
      }
    }

    throw std::runtime_error("Max retries reached. Could not connect.");
  }

  std::vector<uint16_t> ReadHoldingRegisters(uint16_t start_address, uint16_t count) {
    if (count == 0 || count > 125) {
      throw std::runtime_error("invalid Modbus read register count");
    }

    std::vector<uint8_t> request;
    request.push_back(0x03);
    AppendBe16(request, start_address);
    AppendBe16(request, count);

    const std::vector<uint8_t> response = Transact(request);
    if (response.size() < 2 || response[0] != 0x03) {
      throw std::runtime_error("unexpected Modbus read response");
    }

    const uint8_t byte_count = response[1];
    if (byte_count != count * 2 || response.size() != static_cast<size_t>(2 + byte_count)) {
      throw std::runtime_error("invalid Modbus read response length");
    }

    std::vector<uint16_t> registers;
    registers.reserve(count);
    for (uint16_t i = 0; i < count; ++i) {
      registers.push_back(ReadBe16(&response[2 + i * 2]));
    }

    return registers;
  }

  void WriteSingleRegister(uint16_t address, uint16_t value) {
    std::vector<uint8_t> request;
    request.push_back(0x06);
    AppendBe16(request, address);
    AppendBe16(request, value);

    const std::vector<uint8_t> response = Transact(request);
    if (response.size() != request.size() || response[0] != 0x06 ||
        ReadBe16(&response[1]) != address || ReadBe16(&response[3]) != value) {
      throw std::runtime_error("unexpected Modbus write-single response");
    }
  }

  void WriteMultipleRegisters(uint16_t start_address, const std::vector<int16_t>& values) {
    if (values.empty() || values.size() > 123) {
      throw std::runtime_error("invalid Modbus write register count");
    }

    std::vector<uint8_t> request;
    request.push_back(0x10);
    AppendBe16(request, start_address);
    AppendBe16(request, static_cast<uint16_t>(values.size()));
    request.push_back(static_cast<uint8_t>(values.size() * 2));
    for (int16_t value : values) {
      AppendBe16(request, static_cast<uint16_t>(value));
    }

    const std::vector<uint8_t> response = Transact(request);
    if (response.size() != 5 || response[0] != 0x10 || ReadBe16(&response[1]) != start_address ||
        ReadBe16(&response[3]) != static_cast<uint16_t>(values.size())) {
      throw std::runtime_error("unexpected Modbus write-multiple response");
    }
  }

 private:
  void ConnectOnce() {
    Close();

    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
      throw std::runtime_error(std::string("socket failed: ") + std::strerror(errno));
    }

    timeval timeout{};
    timeout.tv_sec = 1;
    timeout.tv_usec = 0;
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    ::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port_);
    if (::inet_pton(AF_INET, ip_.c_str(), &addr.sin_addr) != 1) {
      ::close(fd);
      throw std::runtime_error("invalid IPv4 address: " + ip_);
    }

    if (::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
      const std::string reason = std::strerror(errno);
      ::close(fd);
      throw std::runtime_error("connect " + ip_ + ":" + std::to_string(port_) +
                               " failed: " + reason);
    }

    fd_ = fd;
  }

  void Close() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

  std::vector<uint8_t> Transact(const std::vector<uint8_t>& pdu) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (fd_ < 0) {
      throw std::runtime_error("Modbus socket is not connected");
    }

    const uint16_t transaction_id = ++transaction_id_;

    std::vector<uint8_t> request;
    request.reserve(7 + pdu.size());
    AppendBe16(request, transaction_id);
    AppendBe16(request, 0);
    AppendBe16(request, static_cast<uint16_t>(pdu.size() + 1));
    request.push_back(unit_id_);
    request.insert(request.end(), pdu.begin(), pdu.end());

    if (!SendAll(fd_, request.data(), request.size())) {
      throw std::runtime_error(std::string("send failed: ") + std::strerror(errno));
    }

    uint8_t header[7]{};
    if (!RecvAll(fd_, header, sizeof(header))) {
      throw std::runtime_error(std::string("recv header failed: ") + std::strerror(errno));
    }

    if (ReadBe16(&header[0]) != transaction_id || ReadBe16(&header[2]) != 0 ||
        header[6] != unit_id_) {
      throw std::runtime_error("invalid Modbus MBAP header");
    }

    const uint16_t length = ReadBe16(&header[4]);
    if (length < 2) {
      throw std::runtime_error("invalid Modbus MBAP length");
    }

    std::vector<uint8_t> response_pdu(length - 1);
    if (!RecvAll(fd_, response_pdu.data(), response_pdu.size())) {
      throw std::runtime_error(std::string("recv body failed: ") + std::strerror(errno));
    }

    if (!response_pdu.empty() && (response_pdu[0] & 0x80) != 0) {
      const int exception_code = response_pdu.size() > 1 ? response_pdu[1] : -1;
      throw std::runtime_error("Modbus exception response: " + std::to_string(exception_code));
    }

    return response_pdu;
  }

  std::string ip_;
  uint16_t port_{6000};
  uint8_t unit_id_{1};
  int fd_{-1};
  uint16_t transaction_id_{0};
  std::mutex mutex_;
};

std::vector<int16_t> RegistersToInt16(const std::vector<uint16_t>& registers) {
  std::vector<int16_t> values;
  values.reserve(registers.size());
  for (uint16_t reg : registers) {
    values.push_back(static_cast<int16_t>(reg));
  }
  return values;
}

std::vector<uint8_t> RegistersToBytes(const std::vector<uint16_t>& registers) {
  std::vector<uint8_t> values;
  values.reserve(registers.size() * 2);
  for (uint16_t reg : registers) {
    values.push_back(static_cast<uint8_t>((reg >> 8) & 0xff));
    values.push_back(static_cast<uint8_t>(reg & 0xff));
  }
  return values;
}

inspire::inspire_hand_touch MakeTouchMessage() {
  return inspire::inspire_hand_touch(
      std::vector<int16_t>(9, 0), std::vector<int16_t>(96, 0), std::vector<int16_t>(80, 0),
      std::vector<int16_t>(9, 0), std::vector<int16_t>(96, 0), std::vector<int16_t>(80, 0),
      std::vector<int16_t>(9, 0), std::vector<int16_t>(96, 0), std::vector<int16_t>(80, 0),
      std::vector<int16_t>(9, 0), std::vector<int16_t>(96, 0), std::vector<int16_t>(80, 0),
      std::vector<int16_t>(9, 0), std::vector<int16_t>(96, 0), std::vector<int16_t>(9, 0),
      std::vector<int16_t>(96, 0), std::vector<int16_t>(112, 0));
}

inspire::inspire_hand_state MakeStateMessage() {
  return inspire::inspire_hand_state(std::vector<int16_t>(6, 0), std::vector<int16_t>(6, 0),
                                     std::vector<int16_t>(6, 0), std::vector<int16_t>(6, 0),
                                     std::vector<uint8_t>(6, 0), std::vector<uint8_t>(6, 0),
                                     std::vector<uint8_t>(6, 0));
}

enum class TouchField {
  FingerOneTip,
  FingerOneTop,
  FingerOnePalm,
  FingerTwoTip,
  FingerTwoTop,
  FingerTwoPalm,
  FingerThreeTip,
  FingerThreeTop,
  FingerThreePalm,
  FingerFourTip,
  FingerFourTop,
  FingerFourPalm,
  FingerFiveTip,
  FingerFiveTop,
  FingerFiveMiddle,
  FingerFivePalm,
  Palm
};

struct TouchRegister {
  uint16_t address;
  uint16_t registers;
  TouchField field;
};

const std::vector<TouchRegister>& TouchRegisters() {
  static const std::vector<TouchRegister> registers = {
      {3000, 9, TouchField::FingerOneTip},     {3018, 96, TouchField::FingerOneTop},
      {3210, 80, TouchField::FingerOnePalm},   {3370, 9, TouchField::FingerTwoTip},
      {3388, 96, TouchField::FingerTwoTop},    {3580, 80, TouchField::FingerTwoPalm},
      {3740, 9, TouchField::FingerThreeTip},   {3758, 96, TouchField::FingerThreeTop},
      {3950, 80, TouchField::FingerThreePalm}, {4110, 9, TouchField::FingerFourTip},
      {4128, 96, TouchField::FingerFourTop},   {4320, 80, TouchField::FingerFourPalm},
      {4480, 9, TouchField::FingerFiveTip},    {4498, 96, TouchField::FingerFiveTop},
      {4690, 9, TouchField::FingerFiveMiddle}, {4708, 96, TouchField::FingerFivePalm},
      {4900, 112, TouchField::Palm},
  };
  return registers;
}

void SetTouchField(inspire::inspire_hand_touch& msg, TouchField field,
                   std::vector<int16_t>&& values) {
  switch (field) {
    case TouchField::FingerOneTip:
      msg.fingerone_tip_touch(std::move(values));
      break;
    case TouchField::FingerOneTop:
      msg.fingerone_top_touch(std::move(values));
      break;
    case TouchField::FingerOnePalm:
      msg.fingerone_palm_touch(std::move(values));
      break;
    case TouchField::FingerTwoTip:
      msg.fingertwo_tip_touch(std::move(values));
      break;
    case TouchField::FingerTwoTop:
      msg.fingertwo_top_touch(std::move(values));
      break;
    case TouchField::FingerTwoPalm:
      msg.fingertwo_palm_touch(std::move(values));
      break;
    case TouchField::FingerThreeTip:
      msg.fingerthree_tip_touch(std::move(values));
      break;
    case TouchField::FingerThreeTop:
      msg.fingerthree_top_touch(std::move(values));
      break;
    case TouchField::FingerThreePalm:
      msg.fingerthree_palm_touch(std::move(values));
      break;
    case TouchField::FingerFourTip:
      msg.fingerfour_tip_touch(std::move(values));
      break;
    case TouchField::FingerFourTop:
      msg.fingerfour_top_touch(std::move(values));
      break;
    case TouchField::FingerFourPalm:
      msg.fingerfour_palm_touch(std::move(values));
      break;
    case TouchField::FingerFiveTip:
      msg.fingerfive_tip_touch(std::move(values));
      break;
    case TouchField::FingerFiveTop:
      msg.fingerfive_top_touch(std::move(values));
      break;
    case TouchField::FingerFiveMiddle:
      msg.fingerfive_middle_touch(std::move(values));
      break;
    case TouchField::FingerFivePalm:
      msg.fingerfive_palm_touch(std::move(values));
      break;
    case TouchField::Palm:
      msg.palm_touch(std::move(values));
      break;
  }
}

class HandDriver {
 public:
  HandDriver(std::string ip, char lr, std::string name, uint16_t port, uint8_t device_id)
      : client_(std::move(ip), port, device_id), lr_(lr), name_(std::move(name)) {}

  void Run() {
    try {
      Initialize();

      uint64_t call_count = 0;
      const auto start_time = std::chrono::steady_clock::now();
      std::this_thread::sleep_for(std::chrono::milliseconds(500));

      while (ShouldRun()) {
        ReadAndPublish();
        ++call_count;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));

        if (call_count % 10 == 0) {
          const double elapsed = ElapsedSeconds(start_time);
          const double frequency = elapsed > 0.0 ? static_cast<double>(call_count) / elapsed : 0.0;
          PrintLine(FormatProgress(name_, frequency, call_count, elapsed));
        }
      }

      const double elapsed = ElapsedSeconds(start_time);
      const double frequency = elapsed > 0.0 ? static_cast<double>(call_count) / elapsed : 0.0;
      PrintLine(FormatSummary(name_, call_count, elapsed, frequency));
    } catch (const std::exception& e) {
      PrintError(name_ + " error: " + e.what());
      g_running = false;
    }
  }

 private:
  void Initialize() {
    client_.ConnectWithRetries(5, std::chrono::seconds(2));
    client_.WriteSingleRegister(1004, 1);

    const std::string suffix(1, lr_);
    touch_pub_ = std::make_shared<unitree::robot::ChannelPublisher<inspire::inspire_hand_touch>>(
        "rt/inspire_hand/touch/" + suffix);
    state_pub_ = std::make_shared<unitree::robot::ChannelPublisher<inspire::inspire_hand_state>>(
        "rt/inspire_hand/state/" + suffix);
    ctrl_sub_ = std::make_shared<unitree::robot::ChannelSubscriber<inspire::inspire_hand_ctrl>>(
        "rt/inspire_hand/ctrl/" + suffix);

    touch_pub_->InitChannel();
    state_pub_->InitChannel();
    ctrl_sub_->InitChannel(
        [this](const void* message) {
          const auto& msg = *static_cast<const inspire::inspire_hand_ctrl*>(message);
          WriteRegistersCallback(msg);
        },
        10);
  }

  std::optional<std::vector<int16_t>> TryReadShorts(uint16_t address, uint16_t count) {
    try {
      return RegistersToInt16(client_.ReadHoldingRegisters(address, count));
    } catch (const std::exception& e) {
      PrintError(name_ + " Error reading registers: " + e.what());
      return std::nullopt;
    }
  }

  std::optional<std::vector<uint8_t>> TryReadBytes(uint16_t address, uint16_t count) {
    try {
      return RegistersToBytes(client_.ReadHoldingRegisters(address, count));
    } catch (const std::exception& e) {
      PrintError(name_ + " Error reading registers: " + e.what());
      return std::nullopt;
    }
  }

  void ReadAndPublish() {
    inspire::inspire_hand_touch touch_msg = MakeTouchMessage();
    for (const TouchRegister& reg : TouchRegisters()) {
      std::optional<std::vector<int16_t>> values = TryReadShorts(reg.address, reg.registers);
      if (values) {
        SetTouchField(touch_msg, reg.field, std::move(*values));
      }
    }
    touch_pub_->Write(touch_msg);

    inspire::inspire_hand_state state_msg = MakeStateMessage();
    if (auto values = TryReadShorts(1534, 6)) {
      state_msg.pos_act(std::move(*values));
    }
    if (auto values = TryReadShorts(1546, 6)) {
      state_msg.angle_act(std::move(*values));
    }
    if (auto values = TryReadShorts(1582, 6)) {
      state_msg.force_act(std::move(*values));
    }
    if (auto values = TryReadShorts(1594, 6)) {
      state_msg.current(std::move(*values));
    }
    if (auto values = TryReadBytes(1606, 3)) {
      state_msg.err(std::move(*values));
    }
    if (auto values = TryReadBytes(1612, 3)) {
      state_msg.status(std::move(*values));
    }
    if (auto values = TryReadBytes(1618, 3)) {
      state_msg.temperature(std::move(*values));
    }
    state_pub_->Write(state_msg);
  }

  void WriteRegistersCallback(const inspire::inspire_hand_ctrl& msg) {
    try {
      const uint8_t mode = static_cast<uint8_t>(msg.mode());
      if ((mode & 0b0001) != 0 && !msg.angle_set().empty()) {
        client_.WriteMultipleRegisters(1486, msg.angle_set());
      }
      if ((mode & 0b0010) != 0 && !msg.pos_set().empty()) {
        client_.WriteMultipleRegisters(1474, msg.pos_set());
      }
      if ((mode & 0b0100) != 0 && !msg.force_set().empty()) {
        client_.WriteMultipleRegisters(1498, msg.force_set());
      }
      if ((mode & 0b1000) != 0 && !msg.speed_set().empty()) {
        client_.WriteMultipleRegisters(1522, msg.speed_set());
      }
    } catch (const std::exception& e) {
      PrintError(name_ + " Error writing registers: " + e.what());
    }
  }

  static double ElapsedSeconds(const std::chrono::steady_clock::time_point& start) {
    const auto now = std::chrono::steady_clock::now();
    return std::chrono::duration<double>(now - start).count();
  }

  static std::string FormatProgress(const std::string& name, double frequency, uint64_t count,
                                    double elapsed) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2) << name << " 当前频率: " << frequency
        << " Hz, 调用次数: " << count << ", 耗时: " << std::setprecision(6) << elapsed << " 秒";
    return oss.str();
  }

  static std::string FormatSummary(const std::string& name, uint64_t count, double elapsed,
                                   double frequency) {
    std::ostringstream oss;
    oss << std::fixed << name << " 程序结束. 总调用次数: " << count
        << ", 总耗时: " << std::setprecision(6) << elapsed
        << " 秒, 最终频率: " << std::setprecision(2) << frequency << " Hz";
    return oss.str();
  }

  ModbusTcpClient client_;
  char lr_;
  std::string name_;
  std::shared_ptr<unitree::robot::ChannelPublisher<inspire::inspire_hand_touch>> touch_pub_;
  std::shared_ptr<unitree::robot::ChannelPublisher<inspire::inspire_hand_state>> state_pub_;
  std::shared_ptr<unitree::robot::ChannelSubscriber<inspire::inspire_hand_ctrl>> ctrl_sub_;
};

struct Options {
  std::string network_interface;
  std::string right_ip = "192.168.123.211";
  std::string left_ip = "192.168.123.210";
  uint16_t port = 6000;
  uint8_t device_id = 1;
};

void PrintUsage(const char* program) {
  std::cout << "Usage: " << program << " [network_interface]\n"
            << "       " << program << " [--network IFACE] [--right-ip IP] [--left-ip IP]\n"
            << "                    [--port PORT] [--device-id ID]\n";
}

Options ParseOptions(int argc, char** argv) {
  Options options;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto require_value = [&](const std::string& name) -> std::string {
      if (i + 1 >= argc) {
        throw std::runtime_error(name + " requires a value");
      }
      return argv[++i];
    };

    if (arg == "--help" || arg == "-h") {
      PrintUsage(argv[0]);
      std::exit(0);
    }
    if (arg == "--network") {
      options.network_interface = require_value(arg);
    } else if (arg == "--right-ip") {
      options.right_ip = require_value(arg);
    } else if (arg == "--left-ip") {
      options.left_ip = require_value(arg);
    } else if (arg == "--port") {
      const int port = std::stoi(require_value(arg));
      if (port <= 0 || port > 65535) {
        throw std::runtime_error("invalid port");
      }
      options.port = static_cast<uint16_t>(port);
    } else if (arg == "--device-id") {
      const int device_id = std::stoi(require_value(arg));
      if (device_id <= 0 || device_id > 255) {
        throw std::runtime_error("invalid device id");
      }
      options.device_id = static_cast<uint8_t>(device_id);
    } else if (arg.rfind("-", 0) == 0) {
      throw std::runtime_error("unknown option: " + arg);
    } else if (options.network_interface.empty()) {
      options.network_interface = arg;
    } else {
      throw std::runtime_error("unexpected argument: " + arg);
    }
  }

  return options;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const Options options = ParseOptions(argc, argv);

    std::signal(SIGINT, SignalHandler);
    std::signal(SIGTERM, SignalHandler);

    unitree::robot::ChannelFactory::Instance()->Init(0, options.network_interface);

    HandDriver right(options.right_ip, 'r', "右手进程", options.port, options.device_id);
    HandDriver left(options.left_ip, 'l', "左手进程", options.port, options.device_id);

    std::thread right_thread([&right]() { right.Run(); });
    for (int i = 0; i < 6 && ShouldRun(); ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    std::thread left_thread;
    if (ShouldRun()) {
      left_thread = std::thread([&left]() { left.Run(); });
    }

    while (ShouldRun()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    g_running = false;

    if (right_thread.joinable()) {
      right_thread.join();
    }
    if (left_thread.joinable()) {
      left_thread.join();
    }

    unitree::robot::ChannelFactory::Instance()->Release();
    return 0;
  } catch (const std::exception& e) {
    PrintError(std::string("fatal error: ") + e.what());
    return 1;
  }
}
