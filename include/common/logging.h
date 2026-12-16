#pragma once
// 日志模块：基于 spdlog，每次运行都会在日志目录下生成一个新的日志文件。
//
// 级别语义：
//   - info ：只记录正常的运行状态与报错（info / warn / error）。
//   - debug：记录详细运行状态（额外包含 debug 级诊断信息与全部异常细节）。
//
// 用法：
//   wbc::log::init(log_dir, wbc::log::Level::Info);
//   WBC_LOG_INFO("app", "启动完成，末端类型: {}", eef);

#include <string>
#include <utility>

#include <spdlog/spdlog.h>

namespace wbc::log {

enum class Level { Info, Debug };

// 初始化全局日志器。会在 dir 下创建 wbc_YYYYmmdd_HHMMSS_<进程号>.log。
// 该函数不会抛异常：目录不可写时依次回退到 ./logs、./，仍失败则只输出到控制台。
// 返回最终日志文件的路径（仅控制台时为空字符串）。
std::string init(const std::string& dir, Level level);

// 立即刷盘（退出前调用）。
void flush();

}  // namespace wbc::log

// ---------------------------------------------------------------------------
// 日志宏：统一带模块标签，便于在日志文件中定位来源。
//
// 输出格式固定为 "[模块名] 消息"。实现上用函数模板而不是直接拼 SPDLOG_*：
// spdlog 的格式串必须放在参数表最前面，宏无法把 tag 插到格式串与其余参数之间，
// 直接展开成 SPDLOG_*(("[{}] " fmt, args..., tag)) 会让 tag 落到最后一个占位符上。
// 这里把格式串交给 fmt 在编译期检查，级别在运行期按日志器设置过滤，
// 因此 --log_level debug 对所有模块都生效（不受 SPDLOG_ACTIVE_LEVEL 影响）。
// ---------------------------------------------------------------------------
namespace wbc::log::detail {

template <typename... Args>
void log(spdlog::level::level_enum level, const char* tag, fmt::format_string<Args...> format,
         Args&&... args) {
  spdlog::logger* logger = spdlog::default_logger_raw();
  if (!logger->should_log(level)) {
    return;  // 级别未启用：不做任何格式化
  }
  logger->log(level, "[{}] {}", tag, fmt::format(format, std::forward<Args>(args)...));
}

}  // namespace wbc::log::detail

#define WBC_LOG_DEBUG(tag, ...) \
  ::wbc::log::detail::log(spdlog::level::debug, tag, __VA_ARGS__)
#define WBC_LOG_INFO(tag, ...) \
  ::wbc::log::detail::log(spdlog::level::info, tag, __VA_ARGS__)
#define WBC_LOG_WARN(tag, ...) \
  ::wbc::log::detail::log(spdlog::level::warn, tag, __VA_ARGS__)
#define WBC_LOG_ERROR(tag, ...) \
  ::wbc::log::detail::log(spdlog::level::err, tag, __VA_ARGS__)
