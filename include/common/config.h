#pragma once
// 运行配置与命令行解析。
//
// 命令行只允许以下 9 个参数（其它任何参数都会报错退出）：
//   --eef           末端类型：dex1 | dex1_internal | dex3 | brainco | inspire_ftp | inspire_dfx | none
//   --control_mode  末端控制方式：controller（手柄 trigger）| hand（手势），默认 controller
//   --name          505 运控控制模式：_robot | _smpl_stable | _smpl_fast | _arm_loco，默认 _arm_loco
//   --dataset_dir   数据集根目录，默认 <工程目录>/datasets
//   --task_name     任务名称
//   --task_goal     任务目标
//   --log_dir       日志目录，默认 <工程目录>/logs
//   --log_level     日志级别：info | debug，默认 info
//   --total         该任务的目标 episode 数量（非负整数，默认 0）。只用于 HTTP 接口
//                   get_task 的返回值，不参与任何控制或录制逻辑。

#include <string>

namespace wbc {

// 末端执行器类型。
enum class EefType { None, Dex1, Dex1Internal, Dex3, Brainco, InspireFtp, InspireDfx };

// 末端控制方式。
enum class ControlMode { Controller, Hand };

// 505 全身遥操作运控的四种控制模式（与 DDS 指令 name 的后缀一一对应）。
enum class TeleopMode { ArmLoco, Robot, SmplStable, SmplFast };

struct AppConfig {
  EefType eef = EefType::None;
  ControlMode control_mode = ControlMode::Controller;
  TeleopMode teleop_mode = TeleopMode::ArmLoco;
  std::string dataset_dir;  // 数据集根目录
  std::string task_name = "default_task";
  std::string task_goal = "default_goal";
  std::string log_dir;      // 日志目录
  std::string log_level = "info";
  int total_episodes = 0;  // --total：任务目标 episode 数量（仅用于 HTTP 接口 get_task）

  // DDS 使用的网卡名，不属于命令行参数：默认 eth0，可用环境变量 WBC_NET_INTERFACE 覆盖。
  std::string network_interface = "eth0";
};

// 解析命令行。参数非法时抛出 std::invalid_argument（消息可直接展示给用户）。
AppConfig parseArgs(int argc, char** argv);

// 以下为枚举与协议字符串之间的转换。
const char* toString(EefType eef);
const char* toString(ControlMode mode);
const char* toString(TeleopMode mode);

// TeleopMode 对应的协议后缀，例如 "_arm_loco"。
const char* modeSuffix(TeleopMode mode);

// 解析协议后缀（可省略开头的下划线），失败返回 false。
bool parseModeSuffix(const std::string& text, TeleopMode& mode);

// 解析末端类型，失败返回 false。
bool parseEefType(const std::string& text, EefType& eef);

// 该末端是否支持手势控制。
bool supportsHandControl(EefType eef);

// 协议后缀对应的 frame 维度（不含数据集附加的速度维度）。
int modeFrameSize(TeleopMode mode);

// 工程根目录：可执行文件位于 build/ 时取其上一级，否则取可执行文件所在目录。
std::string projectRootDir();

}  // namespace wbc
