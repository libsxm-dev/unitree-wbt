// 职责：程序入口。
//
// 启动顺序：
//   1. 宽松预扫描 --log_dir / --log_level 并初始化日志（保证任何情况下都留下日志文件）；
//   2. 严格解析命令行（parseArgs 失败时记 error 并以非 0 退出）；
//      wbc 模式再读取 configs/robot.config（运控编号、头部双目相机来源），无效时拒绝启动；
//   3. 注册 SIGINT / SIGTERM 处理函数（只置原子标志）并忽略 SIGPIPE；
//   4. 按 --robot 选择主程序：wbc 用 TeleopApp（全身遥操作），g1d / h2d 用 MobileTeleopApp；
//      两者同时在独立线程上启动 HTTP 接口并运行 50 Hz 主循环；
//      信号到来后由监视线程调用 requestStop()；
//   5. 主循环退出后调用 TeleopApp::shutdown() 做有序收尾（清零速度、停止遥操作发送流、
//      机器人处于全身遥操作时切回走跑运控、末端下发走跑运控预设、保存录制、停止各工作线程）；
//      收尾期间再按一次 Ctrl+C 会强制结束其中的等待。
//
// 退出方式：收尾完成后不析构 TeleopApp，直接用 std::_Exit() 结束进程。
// 原因：CycloneDDS 的 C++ 封装在"关闭订阅者时回调仍在执行"时会断言并 abort；
// 机器人的状态话题（如 rt/lowstate）频率很高，退出时关闭订阅者存在这个竞态。
// 有序收尾已经把机器人置于安全状态，进程直接结束时机器人侧按"数据流消失"处理。

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <memory>
#include <string>
#include <thread>

#include "app/mobile_teleop_app.h"
#include "app/teleop_app.h"
#include "common/config.h"
#include "common/logging.h"

namespace {

constexpr const char* kLogTag = "app";

// 退出码。
constexpr int kExitOk = 0;
constexpr int kExitStartFailed = 1;
constexpr int kExitBadArguments = 2;
constexpr int kExitBadRobotConfig = 3;

// 信号处理函数只置这个计数（异步信号安全）；监视线程看到后先调用 TeleopApp::requestStop()，
// 第二次及以后的信号再调用 requestAbort()，让收尾中的等待立即结束。
std::atomic<int> g_signal_count{0};
// 收尾已结束：监视线程看到后直接退出，不等第二次信号。
std::atomic<bool> g_shutdown_done{false};

void handleSignal(int /*signum*/) { g_signal_count.fetch_add(1); }

// 宽松预扫描日志参数：只认 --log_dir / --log_level 后面的一个取值，
// 其它内容一律忽略（真正的校验交给 parseArgs）。
void prescanLogOptions(int argc, char** argv, std::string& log_dir, std::string& log_level) {
  for (int i = 1; i + 1 < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--log_dir") {
      log_dir = argv[i + 1];
    } else if (arg == "--log_level") {
      log_level = argv[i + 1];
    }
  }
}

// 启动与退出日志共用的配置摘要。
std::string describeConfig(const wbc::AppConfig& config, const std::string& log_file) {
  std::string summary = "robot=" + std::string(wbc::toString(config.robot)) +
         "，use_waist=" + (config.use_waist ? "true" : "false") +
         "，use_head=" + (config.use_head ? "true" : "false") +
         "，stream_vr=" + (config.stream_vr ? "true" : "false") +
         "，vr_net=" + (config.vr_net.empty() ? config.network_interface : config.vr_net) +
         "，eef=" + std::string(wbc::toString(config.eef)) +
         "，control_mode=" + wbc::toString(config.control_mode) +
         "，name=" + wbc::toString(config.teleop_mode) + "，dataset_dir=" + config.dataset_dir +
         "，task_name=" + config.task_name + "，total=" +
         std::to_string(config.total_episodes) + "，log_dir=" + config.log_dir +
         "，网卡=" + config.network_interface + "，日志文件=" + log_file;
  if (config.robot == wbc::RobotType::Wbc) {
    const wbc::RobotConfig& robot = config.robot_config;
    summary += "，robot.config=" + robot.model + "（走跑 " + std::to_string(robot.walk_run) +
               "，遥操 " + std::to_string(robot.teleop) + "，head_cam_source " +
               wbc::toString(robot.head_cam_source) + "，teleop_version " +
               wbc::toString(robot.teleop_version) + "）";
  }
  return summary;
}

// 结束进程：刷盘日志与标准输出后直接退出，不运行任何析构（原因见文件头）。
[[noreturn]] void finish(int exit_code) {
  wbc::log::flush();
  std::fflush(nullptr);
  std::_Exit(exit_code);
}

}  // namespace

int main(int argc, char** argv) {
  std::string log_dir;
  std::string log_level = "info";
  prescanLogOptions(argc, argv, log_dir, log_level);
  if (log_dir.empty()) {
    log_dir = (std::filesystem::path(wbc::projectRootDir()) / "logs").string();
  }
  const std::string log_file = wbc::log::init(
      log_dir, log_level == "debug" ? wbc::log::Level::Debug : wbc::log::Level::Info);

  std::signal(SIGINT, handleSignal);
  std::signal(SIGTERM, handleSignal);
  std::signal(SIGPIPE, SIG_IGN);

  wbc::AppConfig config;
  try {
    config = wbc::parseArgs(argc, argv);
  } catch (const std::exception& e) {
    WBC_LOG_ERROR(kLogTag, "参数解析失败: {}", e.what());
    finish(kExitBadArguments);
  }

  // wbc 模式的运控编号与头部双目相机来源：每次启动都从 configs/robot.config 读取。
  // 文件缺失或内容无效时拒绝启动——运控编号配错会让程序把机器人切到意料之外的状态。
  // g1d / h2d 没有运控状态，不读这个文件。
  if (config.robot == wbc::RobotType::Wbc) {
    try {
      config.robot_config = wbc::loadRobotConfig(wbc::robotConfigPath());
    } catch (const std::exception& e) {
      WBC_LOG_ERROR(kLogTag, "机器人配置无效，程序不会启动: {}", e.what());
      finish(kExitBadRobotConfig);
    }
  }

  const std::string summary = describeConfig(config, log_file);
  WBC_LOG_INFO(kLogTag, "启动：{}", summary);
  if (config.robot == wbc::RobotType::Wbc && config.use_waist) {
    WBC_LOG_WARN(kLogTag, "--use_waist 只对 g1d / h2d 有效，全身遥操作下忽略");
  }
  if (config.use_head && config.robot != wbc::RobotType::H2D) {
    WBC_LOG_WARN(kLogTag, "--use-head 只对 h2d 有效，{} 模式没有头部电机，忽略", wbc::toString(config.robot));
  }

  // 用堆分配并故意不析构（见文件头"退出方式"）；所有退出路径都走 finish()。
  // 全身遥操作与 G1D / H2D 遥操作用同一套流程驱动，只是对象不同。
  const bool whole_body = config.robot == wbc::RobotType::Wbc;
  std::unique_ptr<wbc::app::TeleopApp> wbc_app;
  std::unique_ptr<wbc::app::MobileTeleopApp> mobile_app;
  if (whole_body) {
    wbc_app = std::make_unique<wbc::app::TeleopApp>(config);
  } else {
    mobile_app = std::make_unique<wbc::app::MobileTeleopApp>(config);
  }
  const auto start = [&] { return whole_body ? wbc_app->start() : mobile_app->start(); };
  const auto run = [&] { whole_body ? wbc_app->run() : mobile_app->run(); };
  const auto request_stop = [&] { whole_body ? wbc_app->requestStop() : mobile_app->requestStop(); };
  const auto request_abort = [&] { whole_body ? wbc_app->requestAbort() : mobile_app->requestAbort(); };
  const auto shutdown = [&] { whole_body ? wbc_app->shutdown() : mobile_app->shutdown(); };

  int exit_code = kExitOk;
  std::thread signal_watcher;
  if (!start()) {
    WBC_LOG_ERROR(kLogTag, "启动失败：{}", summary);
    exit_code = kExitStartFailed;
  } else {
    // 主循环运行在当前线程；监视线程把"收到信号"转成 requestStop()。
    // 监视线程在 shutdown() 之后才 join：收尾期间再按一次 Ctrl+C 会转成 requestAbort()，
    // 让运控状态轮询、episode 保存、语音排空这些等待立即结束。
    signal_watcher = std::thread([&] {
      while (g_signal_count.load() == 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      WBC_LOG_INFO(kLogTag, "收到退出信号，请求停止主循环");
      request_stop();
      while (!g_shutdown_done.load() && g_signal_count.load() < 2) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      if (!g_shutdown_done.load() && g_signal_count.load() >= 2) {
        WBC_LOG_WARN(kLogTag, "再次收到退出信号，强制结束收尾中的等待");
        request_abort();
      }
    });
    try {
      run();
    } catch (const std::exception& e) {
      WBC_LOG_ERROR(kLogTag, "主循环异常退出: {}", e.what());
      g_signal_count.fetch_add(1);
      exit_code = kExitStartFailed;
    }
  }

  try {
    shutdown();
  } catch (const std::exception& e) {
    WBC_LOG_ERROR(kLogTag, "收尾过程中出现异常: {}", e.what());
  }
  if (signal_watcher.joinable()) {
    // 监视线程最多再睡 10 ms 就会看到标志并退出。
    g_shutdown_done.store(true);
    signal_watcher.join();
  }
  WBC_LOG_INFO(kLogTag, "退出：{}", summary);
  // 交出指针：进程直接结束，不运行任何析构
  if (whole_body) {
    wbc_app.release();
  } else {
    mobile_app.release();
  }
  finish(exit_code);
}
