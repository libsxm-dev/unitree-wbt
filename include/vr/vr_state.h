#pragma once
// VR 侧数据结构：XRoboToolkit 设备状态 JSON 中与遥操作相关的部分。
//
// 坐标系约定（来自 XRoboToolkit 客户端源码）：
//   - Head / Controller / Hand / Body：PICO 原生右手系，X 右、Y 上、-Z 前。
//     Body 在 SDK 插件层（原生右手系 → Unity 左手系）和客户端（TrackingData.cs）里各把 Z
//     取反了一次，两次抵消，所以线上数据仍是原生右手系。

#include <array>
#include <cstdint>

#include "common/math.h"

namespace wbc::vr {

using wbc::Quat;
using wbc::Vec3;

// 全身动捕关节数量，顺序与 SMPL 前 24 个关节一致。
constexpr int kBodyJointCount = 24;

// PICO 手部关节数量。
constexpr int kHandJointCount = 26;

// 全身关节索引。
enum BodyJoint : int {
  kPelvis = 0,
  kLeftHip,
  kRightHip,
  kSpine1,
  kLeftKnee,
  kRightKnee,
  kSpine2,
  kLeftAnkle,
  kRightAnkle,
  kSpine3,
  kLeftFoot,
  kRightFoot,
  kNeck,
  kLeftCollar,
  kRightCollar,
  kHead,
  kLeftShoulder,
  kRightShoulder,
  kLeftElbow,
  kRightElbow,
  kLeftWrist,
  kRightWrist,
  kLeftHand,
  kRightHand,
};

// PICO 手部关节索引（0 号 Palm 是 PICO 独有的额外关节点）。
enum HandJoint : int {
  kPalm = 0,
  kWrist,
  kThumbMetacarpal,
  kThumbProximal,
  kThumbDistal,
  kThumbTip,
  kIndexMetacarpal,
  kIndexProximal,
  kIndexIntermediate,
  kIndexDistal,
  kIndexTip,
  kMiddleMetacarpal,
  kMiddleProximal,
  kMiddleIntermediate,
  kMiddleDistal,
  kMiddleTip,
  kRingMetacarpal,
  kRingProximal,
  kRingIntermediate,
  kRingDistal,
  kRingTip,
  kLittleMetacarpal,
  kLittleProximal,
  kLittleIntermediate,
  kLittleDistal,
  kLittleTip,
};

// 手柄状态。
struct ControllerState {
  bool present = false;  // 本帧 JSON 中是否包含该手柄
  double axis_x = 0.0;   // 摇杆横向 [-1, 1]
  double axis_y = 0.0;   // 摇杆纵向 [-1, 1]
  double trigger = 0.0;  // 扳机 [0, 1]
  double grip = 0.0;     // 握键 [0, 1]
  // 按键：左手 primaryButton = X、secondaryButton = Y；右手 primaryButton = A、secondaryButton = B。
  bool primary_button = false;
  bool secondary_button = false;
  bool menu_button = false;
  bool axis_click = false;
  Vec3 position;
  Quat orientation;
};

// 头显位姿。
struct HeadState {
  bool present = false;  // 本帧 JSON 中是否包含有效的头显位姿
  Vec3 position;
  Quat orientation;
};

// 单手五指动捕状态。
struct HandState {
  bool present = false;  // 本帧 JSON 中是否包含该手
  bool active = false;   // isActive == 1（追踪质量高）
  double scale = 1.0;    // handScale
  std::array<Vec3, kHandJointCount> positions{};
  std::array<Quat, kHandJointCount> orientations{};
};

// 全身动捕状态。
struct BodyState {
  bool present = false;  // 本帧 JSON 中是否包含完整的 24 个关节
  int64_t timestamp_ns = 0;
  std::array<Vec3, kBodyJointCount> positions{};
  std::array<Quat, kBodyJointCount> orientations{};
};

// 一帧设备状态的完整快照。
struct VrSnapshot {
  int64_t timestamp_ns = 0;  // XRoboToolkit 顶层 timeStampNs
  int input_device = 0;      // Input 字段：0 = 头显，1 = 手柄，2 = 手势
  HeadState head;
  ControllerState left;
  ControllerState right;
  HandState left_hand;
  HandState right_hand;
  BodyState body;
};

// 当前输入设备是否为手势。
inline bool isHandInput(const VrSnapshot& snapshot) { return snapshot.input_device == 2; }

}  // namespace wbc::vr
