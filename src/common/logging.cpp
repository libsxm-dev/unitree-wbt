// 职责：spdlog 日志器的初始化（控制台 + 轮转文件）、级别设置与刷盘。

#include "common/logging.h"

#include <chrono>
#include <cstdio>
#include <ctime>
#include <exception>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include <unistd.h>

#include <spdlog/sinks/rotating_file_sink.h>
#include <spdlog/sinks/stdout_color_sinks.h>

namespace wbc::log {
namespace {

constexpr const char* kLoggerName = "wbc";
constexpr size_t kMaxFileSize = 50 * 1024 * 1024;  // 单个日志文件上限 50 MB
constexpr size_t kMaxFiles = 5;                     // 超出后轮转，最多保留 5 个

bool g_debug = false;

// 生成一次运行唯一的日志文件名：wbc_YYYYmmdd_HHMMSS_<进程号>.log
// 加进程号是为了保证同一秒内启动两次也不会写进同一个文件（每次运行都有自己的日志）。
std::string makeLogFileName() {
  const std::time_t now = std::time(nullptr);
  std::tm local{};
  localtime_r(&now, &local);
  char buffer[64] = {};
  std::strftime(buffer, sizeof(buffer), "wbc_%Y%m%d_%H%M%S", &local);
  return std::string(buffer) + "_" + std::to_string(static_cast<long>(::getpid())) + ".log";
}

// 依次尝试候选目录，返回第一个可写的日志文件完整路径；全部失败时返回空串。
std::string createLogFile(const std::string& dir) {
  namespace fs = std::filesystem;
  std::vector<fs::path> candidates;
  if (!dir.empty()) {
    candidates.emplace_back(dir);
  }
  candidates.emplace_back("logs");
  candidates.emplace_back(".");

  for (const fs::path& base : candidates) {
    std::error_code error;
    fs::create_directories(base, error);
    if (error) {
      continue;
    }
    const fs::path file = base / makeLogFileName();
    std::ofstream probe(file, std::ios::app);
    if (probe.is_open()) {
      probe.close();
      return file.string();
    }
  }
  return {};
}

}  // namespace

std::string init(const std::string& dir, Level level) {
  g_debug = (level == Level::Debug);

  std::vector<spdlog::sink_ptr> sinks;
  auto console = std::make_shared<spdlog::sinks::stdout_color_sink_mt>();
  console->set_pattern("[%Y-%m-%d %H:%M:%S.%e] [%^%l%$] %v");
  sinks.push_back(console);

  std::string log_file;
  try {
    log_file = createLogFile(dir);
    if (!log_file.empty()) {
      auto file = std::make_shared<spdlog::sinks::rotating_file_sink_mt>(log_file, kMaxFileSize,
                                                                          kMaxFiles);
      file->set_pattern("[%Y-%m-%d %H:%M:%S.%e] [%l] %v");
      sinks.push_back(file);
    }
  } catch (const std::exception& e) {
    // 文件日志创建失败不应影响程序运行。
    log_file.clear();
    std::fprintf(stderr, "[wbc] 创建日志文件失败: %s\n", e.what());
  }

  auto logger = std::make_shared<spdlog::logger>(kLoggerName, sinks.begin(), sinks.end());
  logger->set_level(g_debug ? spdlog::level::debug : spdlog::level::info);
  logger->flush_on(spdlog::level::warn);
  spdlog::set_default_logger(logger);
  spdlog::flush_every(std::chrono::seconds(1));

  if (log_file.empty()) {
    SPDLOG_WARN("日志文件创建失败，仅输出到控制台");
  } else {
    SPDLOG_INFO("日志文件: {}", log_file);
  }
  SPDLOG_INFO("日志级别: {}", g_debug ? "debug" : "info");
  return log_file;
}

void flush() { spdlog::default_logger()->flush(); }

}  // namespace wbc::log
