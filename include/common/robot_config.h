#pragma once
// 机器人型号配置：configs/robot.config。
//
// wbc 模式（--robot wbc）每次启动时从 <工程根目录>/configs/robot.config 读取这个文件，
// 按里面填写的 [型号] 段落决定：
//   - "走跑运控 / 全身遥操作"各是哪个运控编号（fsm_id）；
//   - 头部双目相机从哪里取：usb = image_server 推流，internal = H2D 的方法
//     （机器人上的 stereo_patch_pc1 以 RTP/H.264 推到本机）。
// g1d / h2d 模式不读这个文件，直接使用 RobotConfig 的默认取值。
//
// 配置文件格式（详见 configs/robot.config 里的注释）：
//   robot_model = unitree_g1      # 可选：文件里有多个 [型号] 段落时指定当前机器人（写了就必须写在所有段落之前）
//   [unitree_g1]
//   walk_run_fsm_id = 801
//   teleop_fsm_id = 505
//   head_cam_source = usb         # 可选：usb（默认）| internal
//   teleop_version = new          # 可选：new（默认）| old
// 文件缺失、格式错误、编号缺失或互相重复时 loadRobotConfig() 抛出 std::runtime_error，
// 由调用方（main）记日志并拒绝启动——绝不带着不确定的运控编号去切换机器人的运控状态。

#include <string>

namespace wbc {

// 全身遥操作指令协议的版本。
enum class TeleopVersion {
  New,  // 本工程原有的协议：name 带模式后缀（_arm_loco / _robot / _smpl_stable / _smpl_fast），frame 14 / 36 / 72 维
  Old,  // 旧版 Pose82D 协议（reference/82d.md）：name 固定 pico_smpl，frame 82 维
};

// 头部双目相机的来源。
enum class HeadCamSource {
  Usb,       // image_server 通过 USB 相机推流（UDP 8823）
  Internal,  // 机器人内部双目：H2D 的方法（RTP/H.264，端口 5004 / 5006）
};

// 走跑运控的备用编号：G1 的编号体系里 802 与 801 同为走跑运控（离开遥操进入 802 时
// 末端按走跑运控预设处理）。它不在配置文件里；配置的三个编号中有人用了 802 时，
// 以配置为准，802 不再被当作备用走跑编号。
constexpr int kFsmWalkRunAlt = 802;

// 蹲起切换的编号：每次请求都会切换一次（蹲下 / 站起），不是一种稳定的运控状态。
// 它不在配置文件里，也不能用作 walk_run / teleop 的编号（loadRobotConfig 会拒绝）。
constexpr int kFsmSquatToggle = 706;

struct RobotConfig {
  std::string model = "unitree_g1";  // 机器人型号（配置文件里的段落名）
  int walk_run = 801;                // 走跑运控
  int teleop = 505;                  // 全身遥操作
  HeadCamSource head_cam_source = HeadCamSource::Usb;
  TeleopVersion teleop_version = TeleopVersion::New;

  bool isWalkRun(int fsm_id) const { return fsm_id == walk_run; }
  bool isTeleop(int fsm_id) const { return fsm_id == teleop; }
  // 是否为备用走跑编号（802），且配置的两个编号都没有占用它。
  bool isWalkRunAlt(int fsm_id) const {
    return fsm_id == kFsmWalkRunAlt && fsm_id != walk_run && fsm_id != teleop;
  }
};

// 配置文件的路径：<工程根目录>/configs/robot.config。
std::string robotConfigPath();

// 读取并校验配置文件。失败时抛出 std::runtime_error（消息含文件路径，能定位到具体行时含行号，
// 可直接展示）。
RobotConfig loadRobotConfig(const std::string& path);

// HeadCamSource 与配置 / 日志里的字符串之间的转换（"usb" / "internal"）。
const char* toString(HeadCamSource source);
bool parseHeadCamSource(const std::string& text, HeadCamSource& source);

// TeleopVersion 与配置 / 日志里的字符串之间的转换（"new" / "old"）。
const char* toString(TeleopVersion version);
bool parseTeleopVersion(const std::string& text, TeleopVersion& version);

}  // namespace wbc
