#pragma once
// 运控客户端（LocoClient）的异步封装。
//
// LocoClient 的调用是同步阻塞的（无机器人时最长约 1 秒），不能放在 50 Hz 主循环里，
// 因此由本类在独立线程中执行：
//   - requestFsmSwitch()：异步切换运控状态（505 / 801）；
//   - setVelocity()：主循环每个周期调用，工作线程以 50 Hz 调用 Move() 下发速度。

#include <cstdint>
#include <memory>
#include <optional>

namespace wbc::robot {

// 最近一次已执行的 SetFsmId 的结果。
struct FsmSwitchResult {
  uint64_t request_id = 0;  // 对应 requestFsmSwitch() 的返回值
  int fsm_id = 0;           // 请求切换到的运控编号
  int code = 0;             // SetFsmId 返回码（0 表示成功）
  bool called = false;      // false 表示客户端调用本身抛了异常，没有拿到返回码
};

class LocoCommandWorker {
 public:
  LocoCommandWorker();
  ~LocoCommandWorker();
  LocoCommandWorker(const LocoCommandWorker&) = delete;
  LocoCommandWorker& operator=(const LocoCommandWorker&) = delete;

  bool start();
  void stop();

  // 请求切换运控状态（最新的一次请求生效）。立即返回。
  // 返回本次请求的序号（每次调用递增，从 1 开始），用于和 lastSwitchResult() 对应；
  // 运控线程未运行、请求被忽略时返回 0（此时永远不会出现对应的结果）。
  uint64_t requestFsmSwitch(int fsm_id);

  // 最近一次已执行的 SetFsmId 的结果；还没有执行过任何切换时返回空。
  // 调用方可用 request_id 判断这个结果是否属于自己的那次请求。
  std::optional<FsmSwitchResult> lastSwitchResult() const;

  // 设置速度指令（m/s、m/s、rad/s），工作线程以 50 Hz 持续下发。
  void setVelocity(double vx, double vy, double vyaw);

  // 停止周期下发，并发送一次零速度。
  void stopVelocity();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wbc::robot
