#include "io/camera.hpp"

#include <chrono>
#include <stdexcept>
#include <thread>

#include "io/hikrobot_camera.hpp"
#include "io/mock_camera.hpp"
#include "io/usb_camera.hpp"
#include "tools/camera_orientation.hpp"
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
  // 相机倒置安装时置 true：所有后端（含 Mock）的原始帧都在采集线程统一旋转 180°，
  // 保证主循环、显示、录像、采图拿到同一套正立画面（也是 transform 内参对应的画面）。
  rotate_180_ = tools::read<bool>(camera, "rotate_180", false);
  // 分辨率用于首帧校验：rotate_180 的主点镜像 (W-1-cx, H-1-cy) 和标定内参都绑定
  // 标定分辨率，实际帧尺寸不一致时必须告警，否则 PnP 会静默偏。
  const auto backend = camera[name];
  expected_width_ = tools::read<int>(backend, "width", 0);
  expected_height_ = tools::read<int>(backend, "height", 0);

  if (name == "mock") {
    camera_ = std::make_unique<MockCamera>(config_path);
  } else if (name == "usb") {
    camera_ = std::make_unique<UsbCamera>(config_path);
  } else if (name == "hikrobot") {
    camera_ = std::make_unique<HikrobotCamera>(config_path);
  } else if (name == "mindvision") {
    throw std::runtime_error(
      "mindvision 相机尚未集成：请安装迈德威视 SDK 后实现 io/mindvision_camera 并接入工厂。");
  } else {
    throw std::runtime_error("未知 camera.name: " + name);
  }

  thread_ = std::thread(&Camera::capture_loop, this);
  tools::logger()->info("[Camera] backend '{}' started", name);
  if (rotate_180_) {
    tools::logger()->info(
      "[Camera] camera.rotate_180=true: raw frames are rotated 180° before detection/display/"
      "recording (transform intrinsics must match the rotated upright image)");
  }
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
      // 首帧尺寸与配置分辨率不一致时只告警一次：标定内参和 rotate_180 主点镜像都按
      // 配置分辨率计算，改 ROI/分辨率后必须重标。
      if (!frame_size_warned_ && expected_width_ > 0 && expected_height_ > 0 &&
          (img.cols != expected_width_ || img.rows != expected_height_)) {
        frame_size_warned_ = true;
        tools::logger()->warn(
          "[Camera] frame size {}x{} differs from configured {}x{}; transform intrinsics and "
          "rotate_180 principal-point mirror assume the configured resolution, PnP may be biased",
          img.cols, img.rows, expected_width_, expected_height_);
      }
      // 相机倒置安装：在入队前翻转，后续主循环/录像/采图/显示都只看到正立画面。
      // 这里用软件翻转而不是相机硬件 ReverseX/ReverseY：BayerRG8 下硬件翻转可能
      // 改变 Bayer 相位，导致 R/B 通道互换，软件翻转在 Bayer→BGR 之后更可控。
      if (rotate_180_) tools::rotate_image_180(img);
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
