// io/mock_camera.hpp — 无硬件时的合成相机
#ifndef IO__MOCK_CAMERA_HPP
#define IO__MOCK_CAMERA_HPP

#include <chrono>
#include <string>

#include "io/camera.hpp"

namespace io
{
class MockCamera : public CameraBase
{
public:
  explicit MockCamera(const std::string & config_path);

  // 与真实后端一致：返回“相机原始帧”。当 camera.rotate_180=true 时，本类先按
  // 正立画面绘制，再翻转 180° 返回（模拟倒置相机），由 io::Camera 翻回正立。
  bool read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp) override;

  // 仅供测试：最近一帧中第一块装甲板的真实距离（米）
  double last_target_distance() const { return last_target_distance_; }

private:
  void draw_frame(cv::Mat & img, double t_seconds);

  int width_ = 1440;
  int height_ = 1080;
  double fps_ = 120.0;
  int target_count_ = 1;
  double min_distance_ = 1.5;
  double max_distance_ = 3.0;
  double motion_period_ = 4.0;

  double fx_ = 1818.0;
  double fy_ = 1822.0;
  double cx_ = 751.0;
  double cy_ = 530.0;
  bool is_blue_ = true;
  bool rotate_180_ = false;

  cv::Matx33d R_camera2gimbal_ = cv::Matx33d::eye();
  cv::Vec3d t_camera2gimbal_{0.0, 0.0, 0.0};

  std::chrono::steady_clock::time_point next_frame_;
  long long frame_index_ = 0;
  double last_target_distance_ = 0.0;
};
}  // namespace io

#endif  // IO__MOCK_CAMERA_HPP
