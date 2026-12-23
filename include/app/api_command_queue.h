#pragma once
// HTTP 命令队列：HTTP 线程入队并等待结果，主循环每周期执行一条。
//
// 协议与 src/app/teleop_app.cpp 里 TeleopApp 内部使用的实现相同，这里抽成公共类，
// 供 G1D / H2D 遥操作复用：
//   - HTTP 线程只做入队和等待，不触碰主循环的任何状态；
//   - 主循环每周期最多取一条命令执行，执行期间持有该命令自己的锁，
//     所以 HTTP 线程要么先放弃（命令不执行），要么等执行完成拿到结果；
//   - 队列锁只在入队 / 出队时短暂持有，主循环不会因为 HTTP 请求而等待。

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

namespace wbc::app {

// 一条命令。kind / arg 的含义由应用自己定义。
struct ApiCommand {
  int kind = 0;
  int arg = 0;

  // 以下字段由主循环在执行后填写，HTTP 线程在 run() 返回 true 后读取。
  bool ok = false;
  bool state = false;       // 操作后的状态（是否录制中 / 姿态输出是否开启）
  int request_id = 0;
  std::string error;        // ok 为 false 时给调用方的原因
};

class ApiCommandQueue {
 public:
  using Execute = std::function<void(ApiCommand&)>;

  explicit ApiCommandQueue(size_t capacity = 32,
                           std::chrono::milliseconds timeout = std::chrono::seconds(2));

  // 是否接受新请求。退出时置 false：等待中的请求立即放弃。
  void setAccepting(bool accepting) { accepting_.store(accepting); }
  bool accepting() const { return accepting_.load(); }

  // HTTP 线程：入队并等待主循环执行。
  // 返回 true 表示命令已执行，结果在 command 里；返回 false 表示命令没有被执行
  // （正在退出、队列已满或主循环超时未处理），此时 error 已填好原因。
  bool run(int kind, int arg, ApiCommand& command, std::string& error);

  // 主循环：按入队顺序执行一条命令；队列为空时返回 false。
  bool processOne(const Execute& execute);

 private:
  struct Slot;

  const size_t capacity_;
  const std::chrono::milliseconds timeout_;
  std::atomic<bool> accepting_{false};
  std::mutex queue_mutex_;  // 只保护队列，临界区是一次指针拷贝
  std::deque<std::shared_ptr<Slot>> queue_;
};

}  // namespace wbc::app
