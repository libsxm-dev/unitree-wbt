#pragma once
// 运行配置与命令行解析。
//
// 命令行只允许以下参数（其它任何参数都会报错退出）：
//   --eef             末端类型：dex1 | dex1_internal | dex3 | brainco | inspire_ftp | inspire_dfx | inspire_h1 | none
//                     （回放模式下另可选 auto，按数据集记录的末端类型自动匹配）
//   --control_mode    末端控制方式：controller（手柄 trigger）| hand（手势），默认 controller
//   --name            505 运控控制模式：_robot | _smpl_stable | _smpl_fast | _arm_loco，默认 _arm_loco
//   --dataset_dir     数据集根目录，默认 <工程目录>/datasets
//   --task_name       任务名称
//   --task_goal       任务目标
//   --log_dir         日志目录，默认 <工程目录>/logs
//   --log_level       日志级别：info | debug，默认 info
//   --total           该任务的目标 episode 数量（非负整数，默认 0）。只用于 HTTP 接口
//                     get_task 的返回值，不参与任何控制或录制逻辑。
//   --robot           遥操模式：wbc（全身遥操作，默认）| g1d | h2d
//   --use_waist       启用腰部俯仰电机（仅 g1d / h2d 有效）。不带取值的开关。
//   --use-head        头部电机跟随人的头部运动（仅 h2d 有效）。不带取值的开关；不加时头部电机保持在 0 位。
//   --vr_net          XRoboToolkit 设备发现使用的网卡名；不加时使用 DDS 的网卡。
//   --stream_vr       与 XRoboToolkit 连接后，把头部双目视频流推给 VR。不带取值的开关。
//   --replay          回放一条已录制的 MCAP episode（仅支持 --robot wbc）。不带取值的开关。
//   --replay_check    离线校验 MCAP episode 元数据与帧结构后直接退出，不连接机器人。不带取值的开关。
//   --replay_episode  指定要回放或校验的 MCAP 文件路径；不指定时取当前任务目录下最新的 .mcap 文件。
//   --replay_mode     回放数据源：action（默认，回放 actions）| state（回放 states.robot_q_current）。
//   --replay_hz       回放发布频率（(0, 200] 浮点数，默认 30.0 Hz）。

#include <string>

namespace wbc {

// 末端执行器类型。
enum class EefType { None, Dex1, Dex1Internal, Dex3, Brainco, InspireFtp, InspireDfx, InspireH1 };

// 末端控制方式。
enum class ControlMode { Controller, Hand };

// 505 全身遥操作运控的四种控制模式（与 DDS 指令 name 的后缀一一对应）。
enum class TeleopMode { ArmLoco, Robot, SmplStable, SmplFast };

// 遥操模式（--robot）。
enum class RobotType {
  Wbc,  // 全身遥操作（505 / 801 运控）
  G1D,  // G1D：手臂关节由全身动捕经 GMR 解算后以 lowcmd 下发 + 底盘 / 升降立柱 / 腰部俯仰
  H2D,  // H2D：G1D 的功能 + 头部关节 + 头部双目视频流
};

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
  RobotType robot = RobotType::Wbc;  // --robot
  bool use_waist = false;            // --use_waist：启用腰部俯仰电机
  bool use_head = false;             // --use-head：头部电机跟随人的头部运动（仅 h2d）
  bool stream_vr = false;            // --stream_vr：把头部双目视频流推给 VR
  // --vr_net：设备发现使用的网卡名；为空时使用 DDS 的网卡（network_interface）。
  std::string vr_net;

  // DDS 使用的网卡名，不属于命令行参数：默认 eth0，可用环境变量 WBC_NET_INTERFACE 覆盖。
  std::string network_interface = "eth0";

  // 回放参数（仅在 replay 或 replay_check 为 true 时生效）。
  bool replay = false;
  bool replay_check = false;
  bool eef_auto = false;
  std::string replay_episode;
  std::string replay_mode = "action";
  double replay_hz = 30.0;
};

// 解析命令行。参数非法时抛出 std::invalid_argument（消息可直接展示给用户）。
AppConfig parseArgs(int argc, char** argv);

// 以下为枚举与协议字符串之间的转换。
const char* toString(EefType eef);
const char* toString(ControlMode mode);
const char* toString(TeleopMode mode);
const char* toString(RobotType robot);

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
