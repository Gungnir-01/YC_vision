// tools/format.hpp — C++17 下的轻量 {} 格式化
//
// 只依赖标准库。支持：
//   "{}"        任意可流式输出类型
//   "{:.2f}"    浮点固定小数位
//   "{:.3f}"    ...
//   "{{" "}}"   转义大括号
// 不支持位置参数、宽度、进制以外的复杂 fmt 语法，够日志和调试使用即可。
#ifndef TOOLS__FORMAT_HPP
#define TOOLS__FORMAT_HPP

#include <cstddef>
#include <iomanip>
#include <sstream>
#include <string>
#include <tuple>
#include <type_traits>

namespace tools
{
namespace detail
{
inline std::string float_to_string(double value, const std::string & spec)
{
  std::ostringstream os;
  if (!spec.empty() && (spec.back() == 'f' || spec.back() == 'g')) {
    std::string digits = spec.substr(0, spec.size() - 1);
    if (!digits.empty() && digits.front() == '.') digits.erase(digits.begin());
    int precision = 6;
    if (!digits.empty()) {
      try {
        precision = std::stoi(digits);
      } catch (...) {
        precision = 6;
      }
    }
    if (spec.back() == 'f') os << std::fixed;
    os << std::setprecision(precision) << value;
  } else {
    os << value;
  }
  return os.str();
}

template <typename T>
std::string value_to_string(const T & value, const std::string & spec)
{
  using U = std::decay_t<T>;
  if constexpr (std::is_same_v<U, bool>) {
    return value ? "true" : "false";
  } else if constexpr (std::is_floating_point_v<U>) {
    return float_to_string(static_cast<double>(value), spec);
  } else if constexpr (std::is_same_v<U, signed char> || std::is_same_v<U, unsigned char>) {
    std::ostringstream os;
    os << static_cast<int>(value);
    return os.str();
  } else if constexpr (std::is_integral_v<U>) {
    std::ostringstream os;
    if (spec == "x") {
      os << std::hex << value;
    } else if (spec == "X") {
      os << std::uppercase << std::hex << value;
    } else {
      os << value;
    }
    return os.str();
  } else {
    std::ostringstream os;
    os << value;
    return os.str();
  }
}

template <std::size_t I = 0, typename Tuple>
std::string tuple_value_to_string(std::size_t index, const std::string & spec, Tuple & tuple)
{
  if constexpr (I < std::tuple_size_v<Tuple>) {
    if (index == I) return value_to_string(std::get<I>(tuple), spec);
    return tuple_value_to_string<I + 1>(index, spec, tuple);
  } else {
    return {};
  }
}
}  // namespace detail

template <typename... Args>
std::string format(const std::string & format_string, Args &&... args)
{
  std::tuple<std::decay_t<Args>...> values(std::forward<Args>(args)...);

  std::string result;
  result.reserve(format_string.size() + 16);
  std::size_t arg_index = 0;

  for (std::size_t i = 0; i < format_string.size();) {
    const char ch = format_string[i];

    if (ch == '{') {
      if (i + 1 < format_string.size() && format_string[i + 1] == '{') {
        result.push_back('{');
        i += 2;
        continue;
      }

      const std::size_t close = format_string.find('}', i + 1);
      if (close == std::string::npos) {
        result.append(format_string.substr(i));
        break;
      }

      std::string content = format_string.substr(i + 1, close - i - 1);
      std::string spec;
      if (!content.empty() && content.front() == ':') spec = content.substr(1);

      if (arg_index < sizeof...(Args)) {
        result += detail::tuple_value_to_string(arg_index, spec, values);
        ++arg_index;
      } else {
        // 参数不足时保留原文，方便发现格式串写错
        result.append(format_string.substr(i, close - i + 1));
      }
      i = close + 1;
      continue;
    }

    if (ch == '}' && i + 1 < format_string.size() && format_string[i + 1] == '}') {
      result.push_back('}');
      i += 2;
      continue;
    }

    result.push_back(ch);
    ++i;
  }

  return result;
}
}  // namespace tools

#endif  // TOOLS__FORMAT_HPP
