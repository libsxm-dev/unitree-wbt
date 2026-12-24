#pragma once
// 505 运控遥操作指令发布器。
//
// 向 rt/fsm/teleop/cmd（std_msgs::msg::dds_::String_）发送 JSON：
//   {"name": "<前缀><模式后缀>", "frame_id": <从 0 递增>, "frame": [一维数组]}
// 发送频率由调用方保证为 50 Hz；静止时也应持续发送并递增帧号。
//
// 协议要求"切换动作前停止旧发送端"，因此每次 startStream() 都会使用新的 name
// 并把 frame_id 归零；stopStream() 之后运控会恢复默认动作。

#include <memory>
#include <string>
#include <vector>

namespace wbc::robot {

class TeleopPublisher {
 public:
  TeleopPublisher();
  ~TeleopPublisher();
  TeleopPublisher(const TeleopPublisher&) = delete;
  TeleopPublisher& operator=(const TeleopPublisher&) = delete;

  // 开始一次新的发送。name 必须以 _robot / _smpl_stable / _smpl_fast / _arm_loco 结尾，
  // 否则返回 false。
  bool startStream(const std::string& name);

  // 开始一次新的发送，frame 长度显式指定、不检查 name 后缀（name 为空或 frame_size 为 0 时返回 false）。
  // 用于 name 与 frame 长度都不遵循模式后缀的协议，例如旧版 Pose82D（pico_smpl / 82 维）。
  bool startStream(const std::string& name, size_t frame_size);

  // 停止发送。
  void stopStream();

  bool active() const;
  std::string name() const;

  // 下一帧将使用的帧号。
  int64_t frameId() const;

  // 发送一帧。frame 的长度必须与 name 后缀规定的一致，且全部为有限数值；
  // 不满足时返回 false 并在 debug 级别记录原因，不会发送。
  bool publish(const std::vector<double>& frame);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wbc::robot
