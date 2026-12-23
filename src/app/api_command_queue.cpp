// 职责：HTTP 命令队列（见 include/app/api_command_queue.h）。

#include "app/api_command_queue.h"

#include <utility>

namespace wbc::app {
namespace {

using SteadyClock = std::chrono::steady_clock;

// 等待时分片睡眠：即使错过主循环的 notify，也能及时看到放弃条件。
constexpr auto kPollInterval = std::chrono::milliseconds(10);

}  // namespace

// 一条命令及其同步状态。done / abandoned 的读写都在 done_mutex 下进行。
struct ApiCommandQueue::Slot {
  ApiCommand command;
  std::mutex done_mutex;
  std::condition_variable done_cv;
  bool done = false;
  bool abandoned = false;
};

ApiCommandQueue::ApiCommandQueue(size_t capacity, std::chrono::milliseconds timeout)
    : capacity_(capacity), timeout_(timeout) {}

bool ApiCommandQueue::run(int kind, int arg, ApiCommand& command, std::string& error) {
  auto slot = std::make_shared<Slot>();
  slot->command.kind = kind;
  slot->command.arg = arg;
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    if (!accepting_.load()) {
      error = "程序正在退出，HTTP 接口不再接受请求";
      return false;
    }
    if (queue_.size() >= capacity_) {
      error = "HTTP 请求过多，请稍后重试";
      return false;
    }
    queue_.push_back(slot);
  }

  std::unique_lock<std::mutex> lock(slot->done_mutex);
  const auto deadline = SteadyClock::now() + timeout_;
  while (!slot->done) {
    if (!accepting_.load() || SteadyClock::now() >= deadline) {
      slot->abandoned = true;  // 主循环不会再执行这条命令
      error = accepting_.load() ? "主循环未在 2 秒内处理请求"
                                : "程序正在退出，HTTP 接口不再接受请求";
      return false;
    }
    slot->done_cv.wait_for(lock, kPollInterval);
  }
  command = slot->command;
  return true;
}

bool ApiCommandQueue::processOne(const Execute& execute) {
  std::shared_ptr<Slot> slot;
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    if (queue_.empty()) {
      return false;
    }
    slot = queue_.front();
    queue_.pop_front();
  }
  // 执行期间持有这条命令自己的锁：HTTP 线程等待时并不持有它，
  // 也不会妨碍其它请求或其它命令。
  std::unique_lock<std::mutex> lock(slot->done_mutex);
  if (slot->abandoned) {
    slot->done = true;  // 调用方已放弃：不执行
    return true;
  }
  execute(slot->command);
  slot->done = true;
  lock.unlock();
  slot->done_cv.notify_all();
  return true;
}

}  // namespace wbc::app
