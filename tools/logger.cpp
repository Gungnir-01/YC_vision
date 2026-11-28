#include "tools/logger.hpp"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace tools
{
namespace
{
const char * level_name(LogLevel level)
{
  switch (level) {
    case LogLevel::debug:
      return "DEBUG";
    case LogLevel::info:
      return "INFO";
    case LogLevel::warn:
      return "WARN";
    case LogLevel::error:
      return "ERROR";
    default:
      return "UNKNOWN";
  }
}

std::string timestamp(bool file_name)
{
  const auto now = std::chrono::system_clock::now();
  const auto seconds = std::chrono::system_clock::to_time_t(now);
  const auto millis =
    std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;

  std::tm tm{};
  localtime_r(&seconds, &tm);

  char buffer[64];
  if (file_name) {
    std::strftime(buffer, sizeof(buffer), "%Y-%m-%d_%H-%M-%S", &tm);
    return buffer;
  }

  std::strftime(buffer, sizeof(buffer), "%Y-%m-%d %H:%M:%S", &tm);
  std::ostringstream os;
  os << buffer << '.' << std::setw(3) << std::setfill('0') << millis.count();
  return os.str();
}

std::string log_directory()
{
  const char * env = std::getenv("YC_LOG_DIR");
  return (env == nullptr || *env == '\0') ? "logs" : env;
}
}  // namespace

Logger::Logger()
{
  try {
    const std::filesystem::path dir(log_directory());
    std::filesystem::create_directories(dir);
    const std::filesystem::path path = dir / (timestamp(true) + ".log");
    file_.open(path, std::ios::out | std::ios::app);
    file_ok_ = file_.is_open();
    if (!file_ok_) {
      std::cerr << "[logger] failed to open log file: " << path << '\n';
    }
  } catch (const std::exception & e) {
    file_ok_ = false;
    std::cerr << "[logger] failed to create log directory: " << e.what() << '\n';
  }
}

Logger & Logger::instance()
{
  static Logger logger;
  return logger;
}

void Logger::set_level(LogLevel level) { level_.store(level); }

void Logger::set_level(const std::string & level)
{
  if (level == "debug" || level == "DEBUG") {
    set_level(LogLevel::debug);
  } else if (level == "info" || level == "INFO") {
    set_level(LogLevel::info);
  } else if (level == "warn" || level == "WARN") {
    set_level(LogLevel::warn);
  } else if (level == "error" || level == "ERROR") {
    set_level(LogLevel::error);
  } else {
    std::cerr << "[logger] unknown log level '" << level << "', fallback to info\n";
    set_level(LogLevel::info);
  }
}

bool Logger::enabled(LogLevel level) const
{
  return static_cast<int>(level) >= static_cast<int>(level_.load());
}

void Logger::write(LogLevel level, const std::string & message)
{
  std::lock_guard<std::mutex> lock(mutex_);

  const std::string line = "[" + timestamp(false) + "] [" + level_name(level) + "] " + message;

  std::ostream & out = (level >= LogLevel::warn) ? std::cerr : std::cout;
  out << line << '\n';
  if (level >= LogLevel::warn) out.flush();

  if (file_ok_) {
    file_ << line << '\n';
    if (level >= LogLevel::info) file_.flush();
  }
}
}  // namespace tools
