// 职责：运行配置与命令行解析的实现（参数白名单、缺值与重复校验、默认值与枚举/协议字符串转换）。

#include "common/config.h"

#include <array>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <stdexcept>
#include <string>

namespace wbc {
namespace {

constexpr std::array<const char*, 19> kAllowedArgs = {
    "--eef", "--control_mode", "--name", "--dataset_dir",
    "--task_name", "--task_goal", "--log_dir", "--log_level", "--total",
    "--robot", "--use_waist", "--use-head", "--vr_net", "--stream_vr",
    "--replay", "--replay_check", "--replay_episode", "--replay_mode", "--replay_hz"};

// 解析非负整数：只接受纯数字（允许前导零），取值不能超过 int 的最大值。
bool parseNonNegativeInt(const std::string& text, int& out) {
  if (text.empty() || text.find_first_not_of("0123456789") != std::string::npos) {
    return false;
  }
  long long value = 0;
  for (const char digit : text) {
    value = value * 10 + (digit - '0');
    if (value > std::numeric_limits<int>::max()) {
      return false;  // 提前退出：value 不会溢出
    }
  }
  out = static_cast<int>(value);
  return true;
}

// 解析正浮点数：不允许尾随字符、NaN 或 Inf。
bool parsePositiveDouble(const std::string& text, double& out) {
  if (text.empty()) {
    return false;
  }
  char* end = nullptr;
  const double value = std::strtod(text.c_str(), &end);
  if (end == text.c_str() || *end != '\0' || !std::isfinite(value) || value <= 0.0) {
    return false;
  }
  out = value;
  return true;
}

bool isAllowedArg(const std::string& arg) {
  for (const char* allowed : kAllowedArgs) {
    if (arg == allowed) {
      return true;
    }
  }
  return false;
}

// 可执行文件所在目录（解析 /proc/self/exe）。
std::string executableDir() {
  std::error_code error;
  const std::filesystem::path exe = std::filesystem::read_symlink("/proc/self/exe", error);
  if (error) {
    return std::filesystem::current_path().string();
  }
  return exe.parent_path().string();
}

}  // namespace

const char* toString(EefType eef) {
  switch (eef) {
    case EefType::None: return "none";
    case EefType::Dex1: return "dex1";
    case EefType::Dex1Internal: return "dex1_internal";
    case EefType::Dex3: return "dex3";
    case EefType::Brainco: return "brainco";
    case EefType::InspireFtp: return "inspire_ftp";
    case EefType::InspireDfx: return "inspire_dfx";
    case EefType::InspireH1: return "inspire_h1";
  }
  return "unknown";
}

const char* toString(ControlMode mode) {
  return mode == ControlMode::Hand ? "hand" : "controller";
}

const char* toString(TeleopMode mode) { return modeSuffix(mode); }

const char* toString(RobotType robot) {
  switch (robot) {
    case RobotType::Wbc: return "wbc";
    case RobotType::G1D: return "g1d";
    case RobotType::H2D: return "h2d";
  }
  return "unknown";
}

const char* modeSuffix(TeleopMode mode) {
  switch (mode) {
    case TeleopMode::ArmLoco: return "_arm_loco";
    case TeleopMode::Robot: return "_robot";
    case TeleopMode::SmplStable: return "_smpl_stable";
    case TeleopMode::SmplFast: return "_smpl_fast";
  }
  return "_arm_loco";
}

bool parseModeSuffix(const std::string& text, TeleopMode& mode) {
  const std::string key = (!text.empty() && text[0] == '_') ? text : "_" + text;
  if (key == "_arm_loco") {
    mode = TeleopMode::ArmLoco;
  } else if (key == "_robot") {
    mode = TeleopMode::Robot;
  } else if (key == "_smpl_stable") {
    mode = TeleopMode::SmplStable;
  } else if (key == "_smpl_fast") {
    mode = TeleopMode::SmplFast;
  } else {
    return false;
  }
  return true;
}

bool parseEefType(const std::string& text, EefType& eef) {
  if (text == "none") {
    eef = EefType::None;
  } else if (text == "dex1") {
    eef = EefType::Dex1;
  } else if (text == "dex1_internal") {
    eef = EefType::Dex1Internal;
  } else if (text == "dex3") {
    eef = EefType::Dex3;
  } else if (text == "brainco") {
    eef = EefType::Brainco;
  } else if (text == "inspire_ftp") {
    eef = EefType::InspireFtp;
  } else if (text == "inspire_dfx") {
    eef = EefType::InspireDfx;
  } else if (text == "inspire_h1") {
    eef = EefType::InspireH1;
  } else {
    return false;
  }
  return true;
}

bool supportsHandControl(EefType eef) {
  switch (eef) {
    case EefType::Dex1:
    case EefType::Dex1Internal:
    case EefType::Dex3:
    case EefType::Brainco:
    case EefType::InspireFtp:
    case EefType::InspireDfx:
    case EefType::None:
      return true;
    default:
      return false;
  }
}

int modeFrameSize(TeleopMode mode) {
  switch (mode) {
    case TeleopMode::ArmLoco: return 14;
    case TeleopMode::Robot: return 36;
    case TeleopMode::SmplStable:
    case TeleopMode::SmplFast: return 72;
  }
  return 14;
}

std::string projectRootDir() {
  namespace fs = std::filesystem;
#ifdef WBC_PROJECT_ROOT
  // 构建时注入的工程根目录：默认数据集 / 日志目录与构建目录的名字无关
  // （构建目录可以叫 build、out 或任意名字）。目录不存在时退回按可执行文件位置推断。
  const fs::path injected(WBC_PROJECT_ROOT);
  std::error_code error;
  if (fs::is_directory(injected, error)) {
    return injected.string();
  }
#endif
  fs::path dir = executableDir();
  // 兼容旧布局：可执行文件位于 <构建目录>/src/app 时，先退到构建目录。
  if (dir.filename() == "app" && dir.parent_path().filename() == "src") {
    dir = dir.parent_path().parent_path();
  }
  if (dir.filename() == "build") {
    return dir.parent_path().string();
  }
  return dir.string();
}

AppConfig parseArgs(int argc, char** argv) {
  AppConfig config;
  config.dataset_dir = (std::filesystem::path(projectRootDir()) / "datasets").string();
  config.log_dir = (std::filesystem::path(projectRootDir()) / "logs").string();

  if (const char* iface = std::getenv("WBC_NET_INTERFACE"); iface != nullptr && iface[0] != '\0') {
    config.network_interface = iface;
  }

  std::array<bool, kAllowedArgs.size()> seen{};  // 记录每个参数是否已经出现过，用于拒绝重复参数
  bool replay_suboption_seen = false;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    int arg_index = -1;
    for (size_t k = 0; k < kAllowedArgs.size(); ++k) {
      if (arg == kAllowedArgs[k]) {
        arg_index = static_cast<int>(k);
        break;
      }
    }
    if (arg_index < 0) {
      throw std::invalid_argument("不支持的参数: " + arg +
                                  "（仅支持 --eef --control_mode --name --dataset_dir "
                                  "--task_name --task_goal --log_dir --log_level --total "
                                  "--robot --use_waist --use-head --vr_net --stream_vr "
                                  "--replay --replay_check --replay_episode --replay_mode "
                                  "--replay_hz）");
    }
    if (seen[static_cast<size_t>(arg_index)]) {
      throw std::invalid_argument("参数重复: " + arg);
    }
    seen[static_cast<size_t>(arg_index)] = true;
    if (arg == "--use_waist") {
      config.use_waist = true;  // 不带取值的开关
      continue;
    }
    if (arg == "--use-head") {
      config.use_head = true;  // 不带取值的开关
      continue;
    }
    if (arg == "--stream_vr") {
      config.stream_vr = true;  // 不带取值的开关
      continue;
    }
    if (arg == "--replay") {
      config.replay = true;
      continue;
    }
    if (arg == "--replay_check") {
      config.replay_check = true;
      continue;
    }
    if (i + 1 >= argc) {
      throw std::invalid_argument("参数缺少取值: " + arg);
    }
    const std::string value = argv[++i];
    // 漏写取值时下一个 argv 是另一个选项名：必须报错，而不是把它当成取值
    // （否则 --task_name --eef 会把 task_name 静默设成 "--eef"）。
    if (isAllowedArg(value) || value.rfind("--", 0) == 0) {
      throw std::invalid_argument("参数缺少取值: " + arg + "（下一个参数 " + value + " 是选项名）");
    }

    if (arg == "--eef") {
      if (value == "auto") {
        config.eef_auto = true;
      } else if (!parseEefType(value, config.eef)) {
        throw std::invalid_argument("--eef 取值非法: " + value +
                                    "（可选 dex1 | dex1_internal | dex3 | brainco | "
                                    "inspire_ftp | inspire_dfx | inspire_h1 | none，回放另可选 auto）");
      }
    } else if (arg == "--control_mode") {
      if (value == "controller") {
        config.control_mode = ControlMode::Controller;
      } else if (value == "hand") {
        config.control_mode = ControlMode::Hand;
      } else {
        throw std::invalid_argument("--control_mode 取值非法: " + value +
                                    "（可选 controller | hand）");
      }
    } else if (arg == "--name") {
      if (!parseModeSuffix(value, config.teleop_mode)) {
        throw std::invalid_argument("--name 取值非法: " + value +
                                    "（可选 _robot | _smpl_stable | _smpl_fast | _arm_loco）");
      }
    } else if (arg == "--dataset_dir") {
      if (value.empty()) {
        throw std::invalid_argument("--dataset_dir 不能为空");
      }
      config.dataset_dir = value;
    } else if (arg == "--task_name") {
      if (value.empty()) {
        throw std::invalid_argument("--task_name 不能为空");
      }
      config.task_name = value;
    } else if (arg == "--task_goal") {
      if (value.empty()) {
        throw std::invalid_argument("--task_goal 不能为空");
      }
      config.task_goal = value;
    } else if (arg == "--log_dir") {
      if (value.empty()) {
        throw std::invalid_argument("--log_dir 不能为空");
      }
      config.log_dir = value;
    } else if (arg == "--log_level") {
      if (value != "info" && value != "debug") {
        throw std::invalid_argument("--log_level 取值非法: " + value + "（可选 info | debug）");
      }
      config.log_level = value;
    } else if (arg == "--total") {
      if (!parseNonNegativeInt(value, config.total_episodes)) {
        throw std::invalid_argument("--total 取值非法: " + value +
                                    "（须为 0 到 2147483647 之间的整数）");
      }
    } else if (arg == "--robot") {
      if (value == "wbc") {
        config.robot = RobotType::Wbc;
      } else if (value == "g1d") {
        config.robot = RobotType::G1D;
      } else if (value == "h2d") {
        config.robot = RobotType::H2D;
      } else {
        throw std::invalid_argument("--robot 取值非法: " + value + "（可选 wbc | g1d | h2d）");
      }
    } else if (arg == "--vr_net") {
      // 网卡名：只允许字母、数字、点、连字符和下划线（避免把 shell 特殊字符带进日志）。
      const bool valid =
          !value.empty() && value.size() <= 64 &&
          value.find_first_not_of("abcdefghijklmnopqrstuvwxyz"
                                  "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789._-") == std::string::npos;
      if (!valid) {
        throw std::invalid_argument("--vr_net 取值非法: " + value + "（须为网卡名，例如 eth0、wlan0）");
      }
      config.vr_net = value;
    } else if (arg == "--replay_episode") {
      if (value.empty()) {
        throw std::invalid_argument("--replay_episode 不能为空");
      }
      config.replay_episode = value;
      replay_suboption_seen = true;
    } else if (arg == "--replay_mode") {
      if (value != "action" && value != "state") {
        throw std::invalid_argument("--replay_mode 取值非法: " + value + "（可选 action | state）");
      }
      config.replay_mode = value;
      replay_suboption_seen = true;
    } else if (arg == "--replay_hz") {
      if (!parsePositiveDouble(value, config.replay_hz) || config.replay_hz > 200.0) {
        throw std::invalid_argument("--replay_hz 取值非法: " + value + "（须为 (0, 200] 范围内的数值）");
      }
      replay_suboption_seen = true;
    }
  }

  const bool in_replay = config.replay || config.replay_check;
  if (replay_suboption_seen && !in_replay) {
    throw std::invalid_argument("--replay_episode / --replay_mode / --replay_hz 只能与 --replay 或 --replay_check 搭配使用");
  }
  if (config.eef_auto && !in_replay) {
    throw std::invalid_argument("--eef auto 只能与 --replay 或 --replay_check 搭配使用");
  }
  if (in_replay && config.robot != RobotType::Wbc) {
    throw std::invalid_argument(std::string("回放模式仅支持 --robot wbc（不支持 ") +
                                toString(config.robot) + "）");
  }
  if (in_replay && !config.eef_auto &&
      (config.eef == EefType::Dex1 || config.eef == EefType::Dex1Internal)) {
    throw std::invalid_argument(std::string("回放模式暂不支持夹爪末端 --eef ") +
                                toString(config.eef));
  }

  // 手势控制只对带手指的末端有效；没有末端时两种方式都可以启动。
  if (!in_replay && config.control_mode == ControlMode::Hand && !supportsHandControl(config.eef)) {
    throw std::invalid_argument(std::string("末端 ") + toString(config.eef) +
                                " 不支持手势控制（--control_mode hand 仅支持 dex1 | dex1_internal | "
                                "dex3 | brainco | inspire_ftp | inspire_dfx | none）");
  }
  return config;
}

}  // namespace wbc
