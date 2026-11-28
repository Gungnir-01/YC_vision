// tools/logger.hpp — 线程安全的控制台 + 文件日志
#ifndef TOOLS__LOGGER_HPP
#define TOOLS__LOGGER_HPP

#include <atomic>
#include <fstream>
#include <mutex>
#include <string>
#include <utility>

#include "tools/format.hpp"

namespace tools
{
enum class LogLevel
{
  debug = 0,
  info = 1,
  warn = 2,
  error = 3
};

class Logger
{
public:
  static Logger & instance();

  void set_level(LogLevel level);
  void set_level(const std::string & level);

  bool enabled(LogLevel level) const;

  template <typename... Args>
  void debug(const std::string & format_string, Args &&... args)
  {
    if (!enabled(LogLevel::debug)) return;
    write(LogLevel::debug, tools::format(format_string, std::forward<Args>(args)...));
  }

  template <typename... Args>
  void info(const std::string & format_string, Args &&... args)
  {
    if (!enabled(LogLevel::info)) return;
    write(LogLevel::info, tools::format(format_string, std::forward<Args>(args)...));
  }

  template <typename... Args>
  void warn(const std::string & format_string, Args &&... args)
  {
    if (!enabled(LogLevel::warn)) return;
    write(LogLevel::warn, tools::format(format_string, std::forward<Args>(args)...));
  }

  template <typename... Args>
  void error(const std::string & format_string, Args &&... args)
  {
    if (!enabled(LogLevel::error)) return;
    write(LogLevel::error, tools::format(format_string, std::forward<Args>(args)...));
  }

private:
  Logger();
  ~Logger() = default;
  Logger(const Logger &) = delete;
  Logger & operator=(const Logger &) = delete;

  void write(LogLevel level, const std::string & message);

  std::atomic<LogLevel> level_{LogLevel::info};
  std::mutex mutex_;
  std::ofstream file_;
  bool file_ok_ = false;
};

inline Logger * logger() { return &Logger::instance(); }
}  // namespace tools

#endif  // TOOLS__LOGGER_HPP
