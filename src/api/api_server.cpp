// 职责：HTTP 接口服务（ApiServer）——在独立线程上提供 API.md 定义的 8 个接口。
//
// 本文件只处理 HTTP 协议层：路由、请求体校验、状态码与 JSON 响应。
// 各接口对应的实际动作由调用方提供的处理函数完成（见 include/api/api_server.h）。

#include "api/api_server.h"

#include <atomic>
#include <cstdint>
#include <exception>
#include <future>
#include <limits>
#include <thread>
#include <utility>

#include <sys/socket.h>

#include <httplib.h>
#include <nlohmann/json.hpp>

#include "common/logging.h"

namespace wbc::api {
namespace {

using json = nlohmann::json;

constexpr const char* kLogTag = "api";

constexpr const char* kRouteSwitchFsm = "/api/wbc/switch_fsm";
constexpr const char* kRouteGetFsm = "/api/wbc/get_fsm";
constexpr const char* kRouteRecord = "/api/wbc/record";
constexpr const char* kRouteGetRecordState = "/api/wbc/get_record_state";
constexpr const char* kRouteDeleteLast = "/api/wbc/delete_last";
constexpr const char* kRoutePause = "/api/wbc/pause";
constexpr const char* kRouteGetVoltage = "/api/wbc/get_voltage";
constexpr const char* kRouteGetTask = "/api/wbc/get_task";

// 请求体上限：接口只接收一个整数，放宽到 64 KiB 足够，同时避免异常大的请求占用内存。
constexpr size_t kMaxPayloadLength = 64 * 1024;

// 单次读 / 写超时（秒）。请求与响应都很小，超时即可认为对端异常；
// 取值比 httplib 默认的 5 秒短，是为了有连接卡在半途时 stop() 不至于等太久。
constexpr time_t kSocketTimeoutSeconds = 3;

// 模板参数可以是 nlohmann::json（键按字母序）或 nlohmann::ordered_json（保持写入顺序）。
// 字符串里不是合法 UTF-8 的字节（例如下游传入的任务名）替换成 U+FFFD，而不是抛异常：
// 否则这类请求会一直失败，调用方也看不出原因。
template <typename Json>
void setJson(httplib::Response& response, int status, const Json& payload) {
  response.status = status;
  response.set_content(payload.dump(-1, ' ', false, Json::error_handler_t::replace),
                       "application/json; charset=utf-8");
}

template <typename Json>
void setOk(httplib::Response& response, const Json& payload) {
  setJson(response, 200, payload);
}

void setFail(httplib::Response& response, const std::string& error) {
  setJson(response, 555, json{{"ok", false}, {"error", error}});
}

}  // namespace

struct ApiServer::Impl {
  Impl(ApiHandlers in_handlers, ServerConfig in_config)
      : handlers(std::move(in_handlers)), config(std::move(in_config)) {
    setupServer();
    setupRoutes();
  }

  ~Impl() { stop(); }

  bool start() {
    if (running.exchange(true)) {
      return true;
    }
    // 绑定端口放在监听线程里做：线程创建失败时还没有绑定任何端口，不存在泄漏。
    // start() 等绑定结果出来后再返回，调用方拿到的仍然是"端口是否可用"。
    std::promise<bool> bound;
    std::future<bool> bound_future = bound.get_future();
    try {
      worker = std::thread([this, &bound] {
        const bool ok = server.bind_to_port(config.host, config.port);
        bound.set_value(ok);
        if (ok) {
          server.listen_after_bind();
        }
        running.store(false);
      });
    } catch (const std::exception& e) {
      running.store(false);
      WBC_LOG_ERROR(kLogTag, "监听线程启动失败: {}", e.what());
      return false;
    }
    if (!bound_future.get()) {
      WBC_LOG_ERROR(kLogTag, "无法绑定 {}:{}（端口可能已被占用）", config.host, config.port);
      worker.join();
      return false;
    }
    return true;
  }

  void stop() {
    if (worker.joinable()) {
      // Server::stop() 只在监听线程进入 accept 循环之后才有效：
      // 等它就绪再关闭监听 socket，否则 stop() 可能赶在 listen 之前而不起作用，
      // 下面的 join 会永远等下去。
      server.wait_until_ready();
      server.stop();
      worker.join();
    }
    running.store(false);
  }

  void setupServer() {
    // 允许浏览器前端跨域调用（前端页面与本程序通常不在同一个源）。
    server.set_default_headers({
        {"Access-Control-Allow-Origin", "*"},
        {"Access-Control-Allow-Methods", "GET, POST, OPTIONS"},
        {"Access-Control-Allow-Headers", "Content-Type"},
    });
    server.set_payload_max_length(kMaxPayloadLength);
    // 监听 socket 不设置 SO_REUSEPORT（httplib 默认会设置）：否则同一台机器上的第二个
    // 实例（或其它同样使用 cpp-httplib 的程序）也能绑定同一个端口，连接会被内核分给
    // 两个进程，控制请求可能落到错误的进程里，而且绑定不会失败、没有任何提示。
    // 这里只设置 SO_REUSEADDR：程序重启时不被 TIME_WAIT 状态的旧连接挡住。
    server.set_socket_options([](::socket_t sock) {
      const int enable = 1;
      ::setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &enable, sizeof(enable));
    });
    server.set_read_timeout(kSocketTimeoutSeconds);
    server.set_write_timeout(kSocketTimeoutSeconds);
    // 请求体超过上限时 httplib 在进入路由之前就返回 413：改写成接口约定的 555。
    // 其它状态码（含各处理函数自己返回的 555）保持原样。
    server.set_error_handler([](const httplib::Request&, httplib::Response& response) {
      if (response.status != 413) {
        return httplib::Server::HandlerResponse::Unhandled;
      }
      setFail(response, "请求体过大（上限 64 KiB）");
      return httplib::Server::HandlerResponse::Handled;
    });
    // 响应都很小：关闭 Nagle 算法，避免与对端延迟确认叠加出额外的等待时间。
    server.set_tcp_nodelay(true);
    // 连接层面的错误（对端提前断开等）只记 debug 日志，避免前端重连时刷屏。
    server.set_error_logger([](const httplib::Error& error, const httplib::Request* request) {
      WBC_LOG_DEBUG(kLogTag, "HTTP 连接错误: {}（{} {}）", httplib::to_string(error),
                    request ? request->method : "-", request ? request->path : "-");
    });
  }

  void setupRoutes() {
    server.Options(R"(/api/wbc/.*)", [](const httplib::Request&, httplib::Response& response) {
      response.status = 204;
    });

    server.Post(kRouteSwitchFsm,
                [this](const httplib::Request& request, httplib::Response& response) {
                  try {
                    // 先判断接口是否可用：G1D / H2D 没有运控，不注册这个处理函数，
                    // 此时无论请求体是什么都返回"接口不可用"。
                    if (!handlers.switch_fsm) {
                      setFail(response, "switch_fsm 接口不可用");
                      return;
                    }
                    json body;
                    try {
                      body = json::parse(request.body);
                    } catch (const json::parse_error&) {
                      setFail(response, "请求体不是合法的 JSON");
                      return;
                    }
                    if (!body.contains("fsm") || !body["fsm"].is_number_integer()) {
                      setFail(response, "请求体必须包含整数字段 fsm");
                      return;
                    }
                    // 先在 64 位范围内取值再判断能否放进 int，避免超出范围的整数被静默截断。
                    int target = 0;
                    if (body["fsm"].is_number_unsigned()) {
                      const auto value = body["fsm"].get<std::uint64_t>();
                      if (value > static_cast<std::uint64_t>(std::numeric_limits<int>::max())) {
                        setFail(response, "fsm 超出整数范围");
                        return;
                      }
                      target = static_cast<int>(value);
                    } else {
                      const auto value = body["fsm"].get<std::int64_t>();
                      if (value < std::numeric_limits<int>::min() ||
                          value > std::numeric_limits<int>::max()) {
                        setFail(response, "fsm 超出整数范围");
                        return;
                      }
                      target = static_cast<int>(value);
                    }
                    const FsmResult result = handlers.switch_fsm(target);
                    if (!result.ok) {
                      setFail(response, result.error.empty() ? "切换运控状态失败" : result.error);
                      return;
                    }
                    setOk(response, json{{"fsm", result.fsm}});
                  } catch (const std::exception& e) {
                    setFail(response, e.what());
                  }
                });

    server.Get(kRouteGetFsm, [this](const httplib::Request&, httplib::Response& response) {
      try {
        if (!handlers.get_fsm) {
          setFail(response, "get_fsm 接口不可用");
          return;
        }
        const FsmResult result = handlers.get_fsm();
        if (!result.ok) {
          setFail(response, result.error.empty() ? "获取运控状态失败" : result.error);
          return;
        }
        setOk(response, json{{"fsm", result.fsm}});
      } catch (const std::exception& e) {
        setFail(response, e.what());
      }
    });

    server.Post(kRouteRecord, [this](const httplib::Request&, httplib::Response& response) {
      try {
        if (!handlers.toggle_record) {
          setFail(response, "record 接口不可用");
          return;
        }
        const StateResult result = handlers.toggle_record();
        if (!result.ok) {
          setFail(response, result.error.empty() ? "开始 / 结束录制失败" : result.error);
          return;
        }
        setOk(response, json{{"state", result.state}});
      } catch (const std::exception& e) {
        setFail(response, e.what());
      }
    });

    server.Get(kRouteGetRecordState, [this](const httplib::Request&, httplib::Response& response) {
      try {
        if (!handlers.get_record_state) {
          setFail(response, "get_record_state 接口不可用");
          return;
        }
        const StateResult result = handlers.get_record_state();
        if (!result.ok) {
          setFail(response, result.error.empty() ? "获取录制状态失败" : result.error);
          return;
        }
        setOk(response, json{{"state", result.state}});
      } catch (const std::exception& e) {
        setFail(response, e.what());
      }
    });

    server.Post(kRouteDeleteLast, [this](const httplib::Request&, httplib::Response& response) {
      try {
        if (!handlers.delete_last) {
          setFail(response, "delete_last 接口不可用");
          return;
        }
        const SimpleResult result = handlers.delete_last();
        if (!result.ok) {
          setFail(response, result.error.empty() ? "删除上一条数据失败" : result.error);
          return;
        }
        setOk(response, json{{"ok", true}});
      } catch (const std::exception& e) {
        setFail(response, e.what());
      }
    });

    server.Post(kRoutePause, [this](const httplib::Request&, httplib::Response& response) {
      try {
        if (!handlers.toggle_pause) {
          setFail(response, "pause 接口不可用");
          return;
        }
        const StateResult result = handlers.toggle_pause();
        if (!result.ok) {
          setFail(response, result.error.empty() ? "暂停 / 恢复操作失败" : result.error);
          return;
        }
        setOk(response, json{{"state", result.state}});
      } catch (const std::exception& e) {
        setFail(response, e.what());
      }
    });

    server.Get(kRouteGetVoltage, [this](const httplib::Request&, httplib::Response& response) {
      try {
        if (!handlers.get_voltage) {
          setFail(response, "get_voltage 接口不可用");
          return;
        }
        const VoltageResult result = handlers.get_voltage();
        if (!result.ok) {
          setFail(response, result.error.empty() ? "获取机器人电量失败" : result.error);
          return;
        }
        setOk(response, json{{"voltage", result.voltage}});
      } catch (const std::exception& e) {
        setFail(response, e.what());
      }
    });

    server.Get(kRouteGetTask, [this](const httplib::Request&, httplib::Response& response) {
      try {
        if (!handlers.get_task) {
          setFail(response, "get_task 接口不可用");
          return;
        }
        const TaskResult result = handlers.get_task();
        if (!result.ok) {
          setFail(response, result.error.empty() ? "获取采集任务失败" : result.error);
          return;
        }
        // 字段顺序与 API.md 的示例一致。
        setOk(response, nlohmann::ordered_json{{"task_name", result.task_name},
                                               {"current", result.current},
                                               {"total", result.total}});
      } catch (const std::exception& e) {
        setFail(response, e.what());
      }
    });
  }

  ApiHandlers handlers;
  ServerConfig config;
  httplib::Server server;
  std::thread worker;
  std::atomic_bool running{false};
};

ApiServer::ApiServer(ApiHandlers handlers, ServerConfig config)
    : impl_(std::make_unique<Impl>(std::move(handlers), std::move(config))) {}

ApiServer::~ApiServer() = default;

bool ApiServer::start() { return impl_->start(); }

void ApiServer::stop() { impl_->stop(); }

bool ApiServer::running() const { return impl_->running.load(); }

}  // namespace wbc::api
