// io/camera.hpp — 相机接口 + 采集线程
#ifndef IO__CAMERA_HPP
#define IO__CAMERA_HPP

#include <opencv2/core.hpp>

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "tools/thread_safe_queue.hpp"

namespace io
{
// CameraBase：具体后端（Mock/USB/Hik）只负责“同步读一帧”；
// Camera 包装类负责起采集线程、丢旧留新、按 camera.rotate_180 把倒置相机
// 的原始帧旋转 180°，主循环从队列取最新帧（始终是正立画面）。
class CameraBase
{
public:
  virtual ~CameraBase() = default;

  // 同步读取一帧；false 表示当前失败（可重试）
  virtual bool read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp) = 0;
};

class Camera
{
public:
  explicit Camera(const std::string & config_path);
  ~Camera();

  Camera(const Camera &) = delete;
  Camera & operator=(const Camera &) = delete;

  // 从最新帧队列取帧；超时返回 false
  bool read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp);

private:
  struct Frame
  {
    cv::Mat img;
    std::chrono::steady_clock::time_point timestamp;
  };

  void capture_loop();

  std::unique_ptr<CameraBase> camera_;
  tools::ThreadSafeQueue<Frame, true> queue_{2};
  std::atomic<bool> quit_{false};
  std::thread thread_;
  bool rotate_180_ = false;  // 相机倒置安装：采集线程把原始帧旋转 180° 再入队
  int expected_width_ = 0;   // 配置里的相机分辨率；用于首帧尺寸不一致时告警
  int expected_height_ = 0;
  bool frame_size_warned_ = false;
};
}  // namespace io

#endif  // IO__CAMERA_HPP
