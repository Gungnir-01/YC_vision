#include "tools/runtime.hpp"

#include <opencv2/core.hpp>

#include "tools/logger.hpp"

namespace tools
{
void apply_runtime_config(const Yaml & config)
{
  const auto runtime = config["runtime"];
  if (runtime.is_null()) return;

  const int threads = read<int>(runtime, "opencv_threads", 0);
  if (threads <= 0) return;
  if (threads > 64) {
    logger()->warn("[runtime] opencv_threads={} 过大，忽略", threads);
    return;
  }

  cv::setNumThreads(threads);
  logger()->info("[runtime] OpenCV threads={}", threads);
}
}  // namespace tools
