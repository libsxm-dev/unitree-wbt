#pragma once
// 运行配置与命令行解析。
//
// 命令行允许的参数（新版 14 个，兼容下方旧版参数）：
//   --eef           末端类型：dex1 | dex1_internal | dex3 | brainco | inspire_ftp | inspire_dfx |
//                   inspire_h1 | none；兼容旧名 inspire（= inspire_ftp）与 inspire_h1
//   --control_mode  末端控制方式：controller（手柄 trigger）| hand（手势），默认 controller
//   --name          505 运控控制模式：_robot | _smpl_stable | _smpl_fast | _arm_loco，默认 _arm_loco
//   --dataset_dir   数据集根目录，默认 <工程目录>/datasets
//   --task_name     任务名称
//   --task_goal     任务目标
//   --log_dir       日志目录，默认 <工程目录>/logs
//   --log_level     日志级别：info | debug，默认 info
//   --total         该任务的目标 episode 数量（非负整数，默认 0）。只用于 HTTP 接口
//                   get_task 的返回值，不参与任何控制或录制逻辑。
//   --robot         遥操模式：wbc（全身遥操作，默认）| g1d | h2d
//   --use_waist     启用腰部俯仰电机（仅 g1d / h2d 有效）。不带取值的开关。
//   --use-head      头部电机跟随人的头部运动（仅 h2d 有效）。不带取值的开关；不加时头部电机保持在 0 位。
//   --vr_net        XRoboToolkit 设备发现使用的网卡名；不加时使用 DDS 的网卡。
//   --stream_vr     与 XRoboToolkit 连接后，把头部双目视频流推给 VR。不带取值的开关。
//
// 旧版兼容参数（remote_start / wbc_web / 旧脚本的启动命令）：
//   --target_fps N                    忽略（新版主循环固定 50 Hz），仅接受
//   --network_interface IFACE / --net IFACE   同 WBC_NET_INTERFACE
//   --record                          旧采集开关（新版采集器总是存在，Y 键切换）
//   --api                             旧 HTTP 开关（新版总是启动 8085 接口）
//   --output_dir DIR                  旧数据集根目录，固定 4 槽环形布局
//   --image_server HOST               旧图像服务地址（新版用作相机管理接口地址）
//   --no_images                       不接收图像，录制全黑占位
//   --replay，--replay_episode PATH，--replay_mode action|state，
//   --replay_hz HZ，--replay_speed SPEED   回放模式
//   --replay_check                    只校验 episode 并打印摘要，不接触机器人
//   --broadcast_addr/--broadcast_port、--cuda/--vis_vr3pt/--no_g1/--waist_tracking/--vis_smpl
//                                     旧参数，接受并忽略
//   --help / -h                       打印用法并退出
// 旧的 --record / --api / --output_dir 表示旧数据集布局：<output_dir>/<task_name>/episode_0000..0003.mcap。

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

  // DDS 使用的网卡名：默认 eth0，可用 --network_interface / --net 或
  // 环境变量 WBC_NET_INTERFACE 覆盖。
  std::string network_interface = "eth0";

  // ---- 旧版兼容 ----
  // 旧数据集布局（固定 4 槽、目录不含日期）。由旧 --record / --api / --output_dir 启用；
  // 显式给出 --dataset_dir 时按新版布局。
  bool legacy_ring = false;
  bool legacy_record = false;  // 旧 --record（记录器在新版总是存在）
  bool legacy_api = false;     // 旧 --api（新版 HTTP 接口总是启动）
  bool record_images = true;   // 旧 --no_images
  std::string image_server_host = "127.0.0.1";  // 旧 --image_server，也用于相机管理接口

  // ---- 回放 ----
  bool replay = false;
  bool replay_check = false;   // 只读取并校验 episode，不下发指令
  bool eef_auto = false;       // --eef auto（仅回放）
  std::string replay_episode;  // 为空时取任务目录里最新的 episode
  std::string replay_mode = "action";  // action | state
  double replay_hz = 30.0;
  double replay_speed = 1.0;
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

// 打印命令行用法（含新版与旧版兼容参数）。
void printUsage(const char* argv0);

}  // namespace wbc
