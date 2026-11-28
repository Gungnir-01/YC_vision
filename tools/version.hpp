// tools/version.hpp — 编译期版本检查 + 运行时构建信息
#ifndef TOOLS__VERSION_HPP
#define TOOLS__VERSION_HPP

#include <opencv2/core/version.hpp>

#include <string>

static_assert(__cplusplus >= 201703L, "YC_vision 需要 C++17 或更高版本");

#if CV_VERSION_MAJOR < 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR < 5)
#error "YC_vision 需要 OpenCV 4.5 或更高版本"
#endif

#ifndef YC_VERSION
#define YC_VERSION "0.1.0"
#endif

namespace tools
{
const char * version_string();

// 多行构建信息：编译器、C++ 标准、OpenCV、构建类型
std::string build_info();
}  // namespace tools

#endif  // TOOLS__VERSION_HPP
