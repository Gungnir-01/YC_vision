#include "io/camera.hpp"

#include <chrono>
#include <stdexcept>
#include <thread>

#include "io/hikrobot_camera.hpp"
#include "io/mock_camera.hpp"
#include "io/usb_camera.hpp"
#include "io/winbridge_camera.hpp"
#include "tools/logger.hpp"
#include "tools/yaml.hpp"

using namespace std::chrono_literals;

namespace io
{
// Camera 包装类：把具体相机后端和主循环解耦。
// 采集线程持续 read()，帧放进容量 2 的丢旧队列；主循环永远拿最新帧，
// 不会因为算法偶尔慢一拍而处理一堆过期图像。
Camera::Camera(const std::string & config_path)
{
  const auto yaml = tools::load(config_path);
  const auto camera = yaml["camera"];
  const std::string name = tools::read<std::string>(camera, "name", "mock");

  if (name == "mock") {
    camera_ = std::make_unique<MockCamera>(config_path);
  } else if (name == "usb") {
    camera_ = std::make_unique<UsbCamera>(config_path);
  } else if (name == "hikrobot") {
    camera_ = std::make_unique<HikrobotCamera>(config_path);
  } else if (name == "winbridge") {
    camera_ = std::make_unique<WinBridgeCamera>(config_path);
  } else if (name == "mindvision") {
    throw std::runtime_error(
      "mindvision 相机尚未集成：请安装迈德威视 SDK 后实现 io/mindvision_camera 并接入工厂。");
  } else {
    throw std::runtime_error("未知 camera.name: " + name);
  }

  thread_ = std::thread(&Camera::capture_loop, this);
  tools::logger()->info("[Camera] backend '{}' started", name);
}

Camera::~Camera()
{
  quit_ = true;
  if (thread_.joinable()) thread_.join();
}

void Camera::capture_loop()
{
  int failures = 0;

  // 采集线程只做 取一帧 + 打时间戳 + 入队 ，不做检测/解算；
  // 这样相机 SDK 的阻塞不会拖慢算法主循环。
  while (!quit_) {
    cv::Mat img;
    std::chrono::steady_clock::time_point timestamp;

    if (camera_->read(img, timestamp)) {
      failures = 0;
      queue_.push(Frame{img, timestamp});
      continue;
    }

    ++failures;
    if (failures == 1 || failures % 50 == 0) {
      tools::logger()->warn("[Camera] failed to read frame ({} consecutive failures)", failures);
    }
    std::this_thread::sleep_for(50ms);
  }
}

bool Camera::read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
{
  // 主循环从这里拿帧。try_pop 超时 2 s：相机掉线时主程序能退出，
  // 而不是永久阻塞。
  Frame frame;
  if (!queue_.try_pop(frame, 2000ms)) {
    tools::logger()->warn("[Camera] no frame received in 2s");
    return false;
  }
  img = frame.img;
  timestamp = frame.timestamp;
  return true;
}
}  // namespace io
