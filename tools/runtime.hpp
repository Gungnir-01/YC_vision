// tools/runtime.hpp — OpenCV 线程数等运行期配置
#ifndef TOOLS__RUNTIME_HPP
#define TOOLS__RUNTIME_HPP

#include "tools/yaml.hpp"

namespace tools
{
// 读取可选段 runtime.opencv_threads；<=0/缺省时保持 OpenCV 默认行为。
// 在启动相机采集线程前调用，避免 OpenCV 默认线程池和 OpenVINO 推理线程抢核。
void apply_runtime_config(const Yaml & config);
}  // namespace tools

#endif  // TOOLS__RUNTIME_HPP
