#pragma once
// DDS 初始化与协议常量。
//
// 所有 DDS 的订阅与发布都通过 Unitree SDK2 的 ChannelFactory 完成。

#include <string>

namespace wbc::robot {

// 运控状态编号。
constexpr int kFsmTeleop = 505;    // 全身遥操作
constexpr int kFsmWalkRun = 801;   // 走跑运控
constexpr int kFsmWalkRun1 = 802;  // 走跑运控（备用编号）

// DDS 域号（与机器人一致）。
constexpr int kDdsDomain = 0;

// 话题名。
constexpr const char* kTopicTeleopCmd = "rt/fsm/teleop/cmd";      // 505 遥操作指令（std_msgs String_）
constexpr const char* kTopicSportModeState = "rt/sportmodestate"; // 当前运控状态（hg SportModeState_）
constexpr const char* kTopicLowState = "rt/lowstate";             // 关节状态（hg LowState_）
constexpr const char* kTopicOdomModeState = "rt/odommodestate";   // 里程计（go2 SportModeState_）
constexpr const char* kTopicBmsState = "rt/lf/bmsstate";          // 电池状态（hg BmsState_）
constexpr const char* kTopicSecondaryImu = "rt/secondary_imu";   // 躯干 IMU（hg IMUState_）

// 初始化 DDS。必须在创建任何发布者、订阅者或客户端之前调用一次。
// 失败时抛出 std::runtime_error。
void initializeDds(const std::string& network_interface);

// initializeDds() 已成功返回后为 true。
// SDK 在 ChannelFactory 初始化之前创建任何通道或客户端都会直接段错误，
// 因此各对象在构造时先用它自检，把"调用顺序错误"变成一条错误日志。
bool isDdsInitialized();

}  // namespace wbc::robot
