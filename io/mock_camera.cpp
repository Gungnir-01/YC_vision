#include "io/mock_camera.hpp"

#include <opencv2/core.hpp>

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>
#include <thread>
#include <vector>

#include "tools/camera_orientation.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

namespace io
{
namespace
{
constexpr double PI = 3.14159265358979323846;

double clamp_distance(double value, double min_value, double max_value)
{
  return std::max(min_value, std::min(max_value, value));
}
}  // namespace

MockCamera::MockCamera(const std::string & config_path)
{
  const auto yaml = tools::load(config_path);
  const auto camera = yaml["camera"];
  const auto mock = camera["mock"];

  // Mock 也遵守 camera.rotate_180：绘制时用配置里的（正立画面）内参，
  // 返回前翻转成“倒置相机原始帧”，由 io::Camera 统一翻回正立。
  // 注意：transform.camera_matrix 必须与“正立画面”一致，这一点与真实相机相同。
  rotate_180_ = tools::read<bool>(camera, "rotate_180", false);
  width_ = tools::read<int>(mock, "width", 1440);
  height_ = tools::read<int>(mock, "height", 1080);
  fps_ = tools::read<double>(mock, "fps", 120.0);
  target_count_ = tools::read<int>(mock, "target_count", 1);
  min_distance_ = tools::read<double>(mock, "min_distance", 1.5);
  max_distance_ = tools::read<double>(mock, "max_distance", 3.0);
  motion_period_ = tools::read<double>(mock, "motion_period", 4.0);

  const std::string enemy_color = tools::read<std::string>(yaml, "enemy_color", "blue");
  is_blue_ = enemy_color != "red";

  const auto transform = yaml["transform"];
  const std::vector<double> default_matrix = {
    1818.3669452465165, 0.0, 751.06226574703498,
    0.0, 1822.494494078506, 530.43671556112133,
    0.0, 0.0, 1.0};
  const auto camera_matrix =
    tools::read<std::vector<double>>(transform, "camera_matrix", default_matrix);
  if (camera_matrix.size() >= 9) {
    fx_ = camera_matrix[0];
    fy_ = camera_matrix[4];
    cx_ = camera_matrix[2];
    cy_ = camera_matrix[5];
  }

  const std::vector<double> identity3 = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  const auto R_camera2gimbal =
    tools::read<std::vector<double>>(transform, "R_camera2gimbal", identity3);
  const auto t_camera2gimbal =
    tools::read<std::vector<double>>(transform, "t_camera2gimbal", {0, 0, 0});
  if (R_camera2gimbal.size() == 9) {
    R_camera2gimbal_ = cv::Matx33d(
      R_camera2gimbal[0], R_camera2gimbal[1], R_camera2gimbal[2], R_camera2gimbal[3],
      R_camera2gimbal[4], R_camera2gimbal[5], R_camera2gimbal[6], R_camera2gimbal[7],
      R_camera2gimbal[8]);
  }
  if (t_camera2gimbal.size() == 3) {
    t_camera2gimbal_ = cv::Vec3d(t_camera2gimbal[0], t_camera2gimbal[1], t_camera2gimbal[2]);
  }

  if (width_ < 320) width_ = 320;
  if (height_ < 240) height_ = 240;
  if (fps_ < 1.0) fps_ = 1.0;
  if (target_count_ < 1) target_count_ = 1;
  if (max_distance_ < min_distance_) std::swap(max_distance_, min_distance_);
  if (min_distance_ < 0.5) min_distance_ = 0.5;
  if (motion_period_ < 0.5) motion_period_ = 0.5;

  next_frame_ = std::chrono::steady_clock::now();
  tools::logger()->info(
    "[MockCamera] {}x{} @ {} fps, targets={}, distance=[{:.2f}, {:.2f}] m, enemy={}, "
    "rotate_180={}",
    width_, height_, fps_, target_count_, min_distance_, max_distance_,
    is_blue_ ? "blue" : "red", rotate_180_);
}

bool MockCamera::read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
{
  const auto period = std::chrono::duration<double>(1.0 / fps_);
  auto now = std::chrono::steady_clock::now();
  if (next_frame_ < now) next_frame_ = now;
  std::this_thread::sleep_until(next_frame_);
  next_frame_ += std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);

  timestamp = std::chrono::steady_clock::now();
  const double t_seconds = static_cast<double>(frame_index_) / fps_;

  img = cv::Mat(height_, width_, CV_8UC3, cv::Scalar(20, 20, 20));
  draw_frame(img, t_seconds);
  // 模拟倒置相机：返回未旋转的倒置原始帧，io::Camera 会再翻回正立。
  // 直接使用 MockCamera（例如 pipeline_test）时，如果需要正立画面需自行翻转。
  if (rotate_180_) tools::rotate_image_180(img);
  ++frame_index_;
  return true;
}

void MockCamera::draw_frame(cv::Mat & img, double t_seconds)
{
  const double mid_distance = 0.5 * (min_distance_ + max_distance_);
  const double amplitude = 0.5 * (max_distance_ - min_distance_);
  const cv::Scalar color = is_blue_ ? cv::Scalar(255, 200, 150) : cv::Scalar(150, 180, 255);

  // 合成目标定义在“云台系”，不是直接画在图像固定位置。
  // 原因：真实相机相对云台有安装偏角/平移；如果直接画在图像中心，
  // PnP 解出的云台系方向和距离会与真实系统不一致，Mock 就失去意义。
  // 这里先给出云台系 3D 点，再用 R_camera2gimbal/t 反投影到相机系，
  // 最后用相机内参投影到像素，形成一个“物理上大致自洽”的目标。
  for (int index = 0; index < target_count_; ++index) {
    const double phase = 2.0 * PI * static_cast<double>(index) /
                         static_cast<double>(std::max(1, target_count_));

    // 目标距离/横向/高度都做正弦运动，模拟目标移动；
    // last_target_distance() 给 pipeline_test 当真值用。
    const double omega = 2.0 * PI / motion_period_;
    const double distance = clamp_distance(
      mid_distance + amplitude * std::sin(omega * t_seconds + phase), min_distance_, max_distance_);

    const double lane_offset =
      (static_cast<double>(index) - 0.5 * static_cast<double>(target_count_ - 1)) * 0.9;
    const double lateral = lane_offset + 0.45 * std::sin(omega * t_seconds + phase);
    const double height_offset = 0.20 * std::sin(omega * 0.7 * t_seconds + phase * 1.7);

    // 合成目标定义在云台系：x 前、y 左、z 上；再投影到相机系，
    // 这样即使相机相对云台有安装偏角，PnP 解出的云台系坐标也能对上。
    const cv::Vec3d xyz_in_gimbal(distance, lateral, height_offset);
    const cv::Vec3d xyz_in_camera = R_camera2gimbal_.t() * (xyz_in_gimbal - t_camera2gimbal_);
    if (xyz_in_camera[2] <= 0.1) continue;

    const double center_x = fx_ * xyz_in_camera[0] / xyz_in_camera[2] + cx_;
    const double center_y = fy_ * xyz_in_camera[1] / xyz_in_camera[2] + cy_;

    const double armor_width = fx_ * 0.135 / xyz_in_camera[2];  // 小装甲板宽 135 mm
    const double bar_height = fy_ * 0.056 / xyz_in_camera[2];   // 灯条长 56 mm
    const double bar_width = std::max(3.0, bar_height / 4.0);

    for (int side = -1; side <= 1; side += 2) {
      const double bar_center_x = center_x + side * armor_width * 0.5;
      const int x = static_cast<int>(std::lround(bar_center_x - bar_width * 0.5));
      const int y = static_cast<int>(std::lround(center_y - bar_height * 0.5));
      cv::Rect rect(
        x, y, static_cast<int>(std::lround(bar_width)), static_cast<int>(std::lround(bar_height)));
      rect &= cv::Rect(0, 0, img.cols, img.rows);
      if (rect.width > 0 && rect.height > 0) cv::rectangle(img, rect, color, cv::FILLED);
    }

    if (index == 0) last_target_distance_ = cv::norm(xyz_in_gimbal);
  }
}
}  // namespace io
