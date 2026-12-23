// 职责：运行配置与命令行解析的实现（参数白名单、缺值与重复校验、默认值与枚举/协议字符串转换）。

#include "common/config.h"

#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <stdexcept>
#include <string>
#include <unistd.h>

namespace wbc {
namespace {

constexpr std::array<const char*, 14> kAllowedArgs = {
    "--eef", "--control_mode", "--name", "--dataset_dir",
    "--task_name", "--task_goal", "--log_dir", "--log_level", "--total",
    "--robot", "--use_waist", "--use-head", "--vr_net", "--stream_vr"};

// 解析非负整数：只接受纯数字（允许前导零），取值不能超过 int 的最大值。
// 解析正浮点数（回放频率与速度）。
double parsePositiveDouble(const std::string& text, const char* name) {
  try {
    size_t consumed = 0;
    const double value = std::stod(text, &consumed);
    if (consumed != text.size() || !std::isfinite(value) || value <= 0.0) {
      throw std::runtime_error("invalid");
    }
    return value;
  } catch (const std::exception&) {
    throw std::invalid_argument(std::string(name) + " 必须为大于 0 的数: " + text);
  }
}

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
  } else if (text == "inspire_ftp" || text == "inspire") {
    // 旧版命令名 "inspire" 对应新版的 inspire_ftp（rt/inspire_hand 双话题协议）。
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
  fs::path dir = executableDir();
  // 兼容旧布局：可执行文件位于 <构建目录>/src/app 时，先退到构建目录。
  if (dir.filename() == "app" && dir.parent_path().filename() == "src") {
    dir = dir.parent_path().parent_path();
  }
  // WBC-Toolbox 部署布局：wbc_nx/release/wbc_pico_teleop_cpp，安装根目录是 release 的上一级。
  // 运行时可修改配置、日志和数据集都放在安装根目录，升级/回滚时才不会被程序目录替换。
  // 这个判断必须先于 WBC_PROJECT_ROOT：在构建机上运行部署目录时，源码路径可能仍然存在，
  // 但部署实例必须使用自己的安装根目录，否则 configs/ 会落到源码目录。
  if (dir.filename() == "release") {
    return dir.parent_path().string();
  }
  // 开发构建目录（build、build_release 等）同样退到工程根目录。
  if (dir.filename().string().rfind("build", 0) == 0) {
    return dir.parent_path().string();
  }
#ifdef WBC_PROJECT_ROOT
  // 非标准目录名构建时的兜底：构建时注入的工程根目录仍然有效就使用它。
  const fs::path injected(WBC_PROJECT_ROOT);
  std::error_code error;
  if (fs::is_directory(injected, error)) {
    return injected.string();
  }
#endif
  return dir.string();
}

AppConfig parseArgs(int argc, char** argv) {
  AppConfig config;
  config.dataset_dir = (std::filesystem::path(projectRootDir()) / "datasets").string();
  config.log_dir = (std::filesystem::path(projectRootDir()) / "logs").string();

  if (const char* iface = std::getenv("WBC_NET_INTERFACE"); iface != nullptr && iface[0] != '\0') {
    config.network_interface = iface;
  }

  std::array<bool, 14> seen{};  // 新版参数是否已经出现过，用于拒绝重复参数
  bool legacy_layout_requested = false;  // 旧 --record / --api / --output_dir
  bool dataset_dir_given = false;        // 显式用新版 --dataset_dir 指定
  bool output_dir_given = false;

  auto requireValue = [&](int& i) -> std::string {
    if (i + 1 >= argc) {
      throw std::invalid_argument("参数缺少取值: " + std::string(argv[i]));
    }
    const std::string value = argv[i + 1];
    // 漏写取值时下一个 argv 是另一个选项名：必须报错，而不是把它当成取值。
    if (isAllowedArg(value) || value.rfind("--", 0) == 0) {
      throw std::invalid_argument("参数缺少取值: " + std::string(argv[i]) +
                                  "（下一个参数 " + value + " 是选项名）");
    }
    ++i;
    return value;
  };

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];

    // ---- 旧版兼容参数 ----
    if (arg == "--target_fps") {
      // 新版主循环固定 50 Hz，接受旧参数但不改变节拍。
      const std::string value = requireValue(i);
      int ignored = 0;
      if (!parseNonNegativeInt(value, ignored) || ignored <= 0) {
        throw std::invalid_argument("--target_fps 取值非法: " + value + "（须为正整数）");
      }
      continue;
    }
    if (arg == "--network_interface" || arg == "--net") {
      const std::string value = requireValue(i);
      if (value.empty()) {
        throw std::invalid_argument(arg + " 不能为空");
      }
      config.network_interface = value;
      continue;
    }
    if (arg == "--record") {
      config.legacy_record = true;
      legacy_layout_requested = true;
      continue;
    }
    if (arg == "--api") {
      // 旧版 --api 隐含 --record（HTTP 接口由 wbc_web 使用）；新版两者总是可用。
      config.legacy_api = true;
      config.legacy_record = true;
      legacy_layout_requested = true;
      continue;
    }
    if (arg == "--output_dir") {
      const std::string value = requireValue(i);
      if (value.empty()) {
        throw std::invalid_argument("--output_dir 不能为空");
      }
      config.dataset_dir = value;
      output_dir_given = true;
      legacy_layout_requested = true;
      continue;
    }
    if (arg == "--image_server") {
      const std::string value = requireValue(i);
      if (value.empty()) {
        throw std::invalid_argument("--image_server 不能为空");
      }
      config.image_server_host = value;
      continue;
    }
    if (arg == "--no_images") {
      config.record_images = false;
      continue;
    }
    if (arg == "--replay") {
      config.replay = true;
      continue;
    }
    if (arg == "--replay_check") {
      config.replay = true;
      config.replay_check = true;
      continue;
    }
    if (arg == "--replay_episode") {
      config.replay_episode = requireValue(i);
      if (config.replay_episode.empty()) {
        throw std::invalid_argument("--replay_episode 不能为空");
      }
      continue;
    }
    if (arg == "--replay_mode") {
      config.replay_mode = requireValue(i);
      if (config.replay_mode != "action" && config.replay_mode != "state") {
        throw std::invalid_argument("--replay_mode 取值非法: " + config.replay_mode +
                                    "（可选 action | state）");
      }
      continue;
    }
    if (arg == "--replay_hz") {
      const std::string value = requireValue(i);
      config.replay_hz = parsePositiveDouble(value, "--replay_hz");
      continue;
    }
    if (arg == "--replay_speed") {
      const std::string value = requireValue(i);
      config.replay_speed = parsePositiveDouble(value, "--replay_speed");
      continue;
    }
    if (arg == "--broadcast_addr" || arg == "--broadcast_port") {
      (void)requireValue(i);  // 旧 UDP 桥参数，接受并忽略
      continue;
    }
    if (arg == "--cuda" || arg == "--vis_vr3pt" || arg == "--no_g1" ||
        arg == "--waist_tracking" || arg == "--vis_smpl") {
      continue;  // 旧 Python CLI 参数，C++ 版无需
    }
    if (arg == "--help" || arg == "-h") {
      printUsage(argv[0]);
      std::exit(0);
    }

    // ---- 新版参数 ----
    int arg_index = -1;
    for (size_t k = 0; k < kAllowedArgs.size(); ++k) {
      if (arg == kAllowedArgs[k]) {
        arg_index = static_cast<int>(k);
        break;
      }
    }
    if (arg_index < 0) {
      throw std::invalid_argument("不支持的参数: " + arg +
                                  "（新版 --eef --control_mode --name --dataset_dir "
                                  "--task_name --task_goal --log_dir --log_level --total "
                                  "--robot --use_waist --use-head --vr_net --stream_vr；"
                                  "旧版 --record --api --output_dir --network_interface "
                                  "--replay* 等也已兼容）");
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
    const std::string value = requireValue(i);

    if (arg == "--eef") {
      if (value == "auto") {
        // 仅回放时合法：由 episode 的 info.robot 决定，见 main 的回放分支。
        config.eef_auto = true;
        config.eef = EefType::None;
      } else if (!parseEefType(value, config.eef)) {
        throw std::invalid_argument("--eef 取值非法: " + value +
                                    "（可选 dex1 | dex1_internal | dex3 | brainco | "
                                    "inspire_ftp | inspire_dfx | inspire_h1 | none）");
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
      dataset_dir_given = true;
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
    }
  }

  // 旧数据集布局：旧 remote / wbc_web / 旧脚本的启动方式。显式 --dataset_dir 时按新版走。
  config.legacy_ring = legacy_layout_requested && !dataset_dir_given;
  if (config.legacy_ring && !dataset_dir_given && !output_dir_given) {
    // 旧版默认数据集目录相对安装根目录；不能依赖进程 cwd，否则 wbc_web 从
    // release/ 启动时会把数据写进程序目录，升级/回滚后被覆盖。
    config.dataset_dir = (std::filesystem::path(projectRootDir()) / "data").string();
  }

  if (config.eef_auto && !config.replay) {
    throw std::invalid_argument("--eef auto 只能与 --replay 一起使用");
  }

  // 手势控制只对带手指的末端有效；没有末端时两种方式都可以启动。
  if (config.control_mode == ControlMode::Hand && !supportsHandControl(config.eef)) {
    throw std::invalid_argument(std::string("末端 ") + toString(config.eef) +
                                " 不支持手势控制（--control_mode hand 仅支持 dex1 | dex1_internal | "
                                "dex3 | brainco | inspire_ftp | inspire_dfx | none）");
  }
  return config;
}

void printUsage(const char* argv0) {
  std::printf(
      "用法: %s [新版参数] [旧版兼容参数]\n"
      "  新版：--eef dex1|dex1_internal|dex3|brainco|inspire_ftp|inspire_dfx|inspire_h1|none\n"
      "        --control_mode controller|hand  --name _robot|_smpl_stable|_smpl_fast|_arm_loco\n"
      "        --dataset_dir DIR  --task_name NAME  --task_goal TEXT  --log_dir DIR\n"
      "        --log_level info|debug  --total N\n"
      "  旧版：--record  --api  --output_dir DIR  --network_interface|--net IFACE\n"
      "        --target_fps N  --image_server HOST  --no_images\n"
      "        --replay [--replay_episode FILE] [--replay_mode action|state]\n"
      "        [--replay_hz 30] [--replay_speed 1.0] [--replay_check]\n"
      "        （旧 --eef 名 inspire / inspire_h1 仍然可用；--eef auto 仅用于回放）\n",
      argv0);
}

}  // namespace wbc
