#pragma once
// HTTP 接口服务：把 API.md 定义的 8 个接口暴露在独立的 HTTP 线程上。
//
// 线程结构：
//   - 监听线程（本类内部）：执行 httplib 的 accept 循环，只负责接受连接；
//   - 请求线程（httplib 自带的线程池）：连接由线程池中的线程处理（线程数有上限），
//     执行各接口的处理函数。
// 调用方（50 Hz 主循环所在的线程）只在 start() / stop() 里与本类交互：
// start() 只绑定端口并启动线程，stop() 关闭监听并等待在途请求结束。
//
// 本类只负责 HTTP 协议层：解析请求、校验参数、调用处理函数、编码响应。
// 处理函数由调用方提供，它们在请求线程上执行，可以等待结果，
// 但绝不能阻塞或放慢调用方的主循环（实现见 src/app/teleop_app.cpp）。
//
// 约定：成功返回 200 与 JSON 结果，失败返回 555 与 {"ok": false, "error": "..."}。

#include <functional>
#include <memory>
#include <string>

namespace wbc::api {

struct FsmResult {
  bool ok = false;
  int fsm = 0;
  std::string error;
};

struct StateResult {
  bool ok = false;
  bool state = false;
  std::string error;
};

struct SimpleResult {
  bool ok = false;
  std::string error;
};

struct VoltageResult {
  bool ok = false;
  int voltage = 0;  // 电量百分比（0~100）
  std::string error;
};

struct TaskResult {
  bool ok = false;
  std::string task_name;
  std::string current;  // 已采集的 episode 数量
  std::string total;    // 目标 episode 数量
  std::string error;
};

// 各接口的处理函数。std::function 为空表示对应接口不可用（返回 555）。
struct ApiHandlers {
  std::function<FsmResult(int)> switch_fsm;       // POST /api/wbc/switch_fsm
  std::function<FsmResult()> get_fsm;             // GET  /api/wbc/get_fsm
  std::function<StateResult()> toggle_record;     // POST /api/wbc/record
  std::function<StateResult()> get_record_state;  // GET  /api/wbc/get_record_state
  std::function<SimpleResult()> delete_last;      // POST /api/wbc/delete_last
  std::function<StateResult()> toggle_pause;      // POST /api/wbc/pause
  std::function<VoltageResult()> get_voltage;     // GET  /api/wbc/get_voltage
  std::function<TaskResult()> get_task;           // GET  /api/wbc/get_task
};

struct ServerConfig {
  std::string host = "0.0.0.0";
  int port = 8085;
};

class ApiServer {
 public:
  explicit ApiServer(ApiHandlers handlers, ServerConfig config = {});
  ~ApiServer();

  ApiServer(const ApiServer&) = delete;
  ApiServer& operator=(const ApiServer&) = delete;

  // 绑定端口并启动监听线程。端口被占用等绑定失败时返回 false（监听线程已退出并回收）。
  bool start();

  // 关闭监听并等待在途请求结束。可重复调用。
  void stop();

  // 监听线程是否在运行。
  bool running() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wbc::api
