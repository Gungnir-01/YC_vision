// tests/camera_rotate_180_test.cpp — 相机倒置（camera.rotate_180）端到端回归
//
// 目的：不接真实相机，用 Mock 相机验证“倒置原始帧 -> io::Camera 统一旋转 180° ->
// 检测/PnP”整条链路仍然能解出正确的云台系目标位置。
//
// 做法：
//   1. 复制 configs/infantry.yaml 到临时文件，把 Mock 目标固定在云台系 (2, 0, 0) m
//      附近（min=max=2.0 m、超长运动周期，横向/高度偏移可忽略）；
//   2. 场景 A：rotate_180=false（基准）；场景 B：rotate_180=true（相机倒置）。
//      Mock 在 B 中返回倒置原始帧，io::Camera 应翻回正立；
//   3. 两个场景都应稳定检出并解出 distance≈2.0 m、y≈z≈0，且重投影误差小。
//      若漏掉任意一次翻转，PnP 会把目标解到镜像方向/错误位置，y/z 或距离明显偏离。
//   4. 额外直接比较 Mock 原始帧翻转后与 io::Camera 输出，防止“两边都没翻”的假阳性。
//
// 局限：MockCamera 只用针孔 K 绘制、不模拟畸变；K/D 的 180° 换算精确性由 unit_test 的
// 投影等价性测试与独立数值验证覆盖，这里验证的是采集/翻转/检测/PnP 链路。
#include <opencv2/opencv.hpp>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "io/camera.hpp"
#include "io/mock_camera.hpp"
#include "tasks/auto_aim/detector.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/transform.hpp"
#include "tools/camera_orientation.hpp"
#include "tools/logger.hpp"

#ifndef YC_SOURCE_DIR
#define YC_SOURCE_DIR "."
#endif

namespace
{
struct Scenario
{
  bool rotate_180 = false;
  std::string config_path;
};

struct Stats
{
  int frames = 0;
  int detected_frames = 0;
  int solved = 0;
  double avg_reproj_px = 0.0;
  double avg_x = 0.0;
  double avg_y = 0.0;
  double avg_z = 0.0;
};

// 生成测试配置：基于 infantry.yaml，固定 Mock 距离，并按需打开 rotate_180。
bool write_temp_config(
  const std::string & source_path, const std::string & output_path, bool rotate_180)
{
  std::ifstream input(source_path);
  if (!input) return false;
  std::ostringstream buffer;
  buffer << input.rdbuf();
  std::string text = buffer.str();

  const std::string camera_anchor = "camera:\n  name: mock";
  const std::size_t camera_pos = text.find(camera_anchor);
  if (camera_pos == std::string::npos) return false;
  if (rotate_180) {
    text.insert(camera_pos + camera_anchor.size(), "\n  rotate_180: true");
  }

  // 把 Mock 目标固定到 2.0 m 附近，便于用几何真值判断翻转是否正确。
  const auto replace_line_value = [&text](const std::string & key, const std::string & value) {
    std::istringstream lines(text);
    std::ostringstream out;
    std::string line;
    bool replaced = false;
    while (std::getline(lines, line)) {
      const std::size_t key_pos = line.find(key + ":");
      const bool is_mock_key = key_pos != std::string::npos &&
                               line.find_first_not_of(' ') == key_pos;
      if (is_mock_key) {
        const std::size_t indent = line.find_first_not_of(' ');
        out << std::string(indent, ' ') << key << ": " << value << "\n";
        replaced = true;
      } else {
        out << line << "\n";
      }
    }
    text = out.str();
    return replaced;
  };
  if (!replace_line_value("min_distance", "2.0")) return false;
  if (!replace_line_value("max_distance", "2.0")) return false;
  if (!replace_line_value("motion_period", "100000.0")) return false;

  std::ofstream output(output_path);
  if (!output) return false;
  output << text;
  return static_cast<bool>(output);
}

Stats run_scenario(const Scenario & scenario)
{
  tools::logger()->set_level(tools::LogLevel::warn);

  io::Camera camera(scenario.config_path);
  auto_aim::Transform transform(scenario.config_path);
  transform.set_gimbal_angles(0.0, 0.0);
  auto_aim::Detector detector(scenario.config_path);
  auto_aim::Solver solver(scenario.config_path, transform);

  Stats stats;
  double reproj_sum = 0.0;
  double x_sum = 0.0;
  double y_sum = 0.0;
  double z_sum = 0.0;
  const int kFrames = 60;

  for (int i = 0; i < kFrames; ++i) {
    cv::Mat img;
    std::chrono::steady_clock::time_point timestamp;
    if (!camera.read(img, timestamp)) break;
    ++stats.frames;

    auto armors = detector.detect(img);
    if (!armors.empty()) ++stats.detected_frames;

    for (auto & armor : armors) {
      if (!solver.solve(armor)) continue;
      ++stats.solved;
      reproj_sum += armor.reprojection_error;
      x_sum += armor.xyz_in_gimbal[0];
      y_sum += armor.xyz_in_gimbal[1];
      z_sum += armor.xyz_in_gimbal[2];
      break;  // 场景只有一个目标，取第一块即可
    }
  }

  if (stats.solved > 0) {
    stats.avg_reproj_px = reproj_sum / static_cast<double>(stats.solved);
    stats.avg_x = x_sum / static_cast<double>(stats.solved);
    stats.avg_y = y_sum / static_cast<double>(stats.solved);
    stats.avg_z = z_sum / static_cast<double>(stats.solved);
  }
  return stats;
}

cv::Point2d bright_centroid(const cv::Mat & img)
{
  cv::Mat gray;
  cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
  cv::Mat mask = gray > 100;
  const cv::Moments moments = cv::moments(mask, true);
  if (moments.m00 <= 0.0) return {-1.0, -1.0};
  return {moments.m10 / moments.m00, moments.m01 / moments.m00};
}

// 直接读 MockCamera 拿到的是“倒置原始帧”；翻转后应与 io::Camera 输出（正立）一致。
// 这一步专门防止“Mock 和 Camera 都没翻转”这类两边同时错、PnP 却自洽的假阳性。
bool verify_flip_plumbing(const std::string & rotated_config)
{
  io::MockCamera raw_mock(rotated_config);
  cv::Mat raw_img;
  std::chrono::steady_clock::time_point timestamp;
  if (!raw_mock.read(raw_img, timestamp) || raw_img.empty()) {
    std::printf("  [FAIL] MockCamera raw read failed\n");
    return false;
  }
  const cv::Point2d raw_centroid = bright_centroid(raw_img);
  tools::rotate_image_180(raw_img);
  const cv::Point2d flipped_centroid = bright_centroid(raw_img);

  io::Camera camera(rotated_config);
  cv::Mat upright_img;
  if (!camera.read(upright_img, timestamp) || upright_img.empty()) {
    std::printf("  [FAIL] io::Camera read failed\n");
    return false;
  }
  const cv::Point2d upright_centroid = bright_centroid(upright_img);
  cv::Mat diff;
  cv::absdiff(raw_img, upright_img, diff);
  const double mean_diff = cv::mean(diff)[0];

  const double shift = cv::norm(flipped_centroid - upright_centroid);
  std::printf(
    "[plumbing] mock_raw=(%.1f, %.1f) -> flipped=(%.1f, %.1f), io::Camera=(%.1f, %.1f), "
    "shift=%.2f px, mean_diff=%.3f\n",
    raw_centroid.x, raw_centroid.y, flipped_centroid.x, flipped_centroid.y, upright_centroid.x,
    upright_centroid.y, shift, mean_diff);

  bool ok = true;
  if (flipped_centroid.x < 0.0 || upright_centroid.x < 0.0) {
    std::printf("  [FAIL] no bright target found\n");
    ok = false;
  }
  if (shift > 2.0 || mean_diff > 2.0) {
    std::printf(
      "  [FAIL] Mock raw frame flipped 180° does not match io::Camera output "
      "(check MockCamera raw inversion / Camera rotate_180)\n");
    ok = false;
  }
  // 原始帧与正立帧的目标位置应明显不同（否则说明没有真正翻转）。
  if (cv::norm(raw_centroid - upright_centroid) < 20.0) {
    std::printf("  [FAIL] raw mock frame is not inverted relative to io::Camera output\n");
    ok = false;
  }
  return ok;
}

bool check_stats(const char * name, const Stats & s)
{
  bool ok = true;
  std::printf(
    "[%s] frames=%d detected=%d solved=%d avg_reproj=%.3fpx avg_xyz=(%.3f, %.3f, %.3f) m\n",
    name, s.frames, s.detected_frames, s.solved, s.avg_reproj_px, s.avg_x, s.avg_y, s.avg_z);
  if (s.frames < 55) {
    std::printf("  [FAIL] %s: too few frames\n", name);
    ok = false;
  }
  if (s.detected_frames < 50) {
    std::printf("  [FAIL] %s: detection rate too low\n", name);
    ok = false;
  }
  if (s.solved < 50) {
    std::printf("  [FAIL] %s: solved count too low\n", name);
    ok = false;
  }
  if (s.avg_reproj_px > 2.0) {
    std::printf("  [FAIL] %s: avg_reproj=%.2f px > 2 px\n", name, s.avg_reproj_px);
    ok = false;
  }
  // 目标固定在云台系 (2, 0, 0) m 附近；漏翻时 PnP 会解出 y≈0.22 m、z≈0.12 m，
  // 因此这里把 y/z 容差收紧到 0.06 m（基准实测约 0.001 m / 0.000 m），提高灵敏度。
  if (std::abs(s.avg_x - 2.0) > 0.08) {
    std::printf("  [FAIL] %s: avg x=%.3f, expected ~2.0 m\n", name, s.avg_x);
    ok = false;
  }
  if (std::abs(s.avg_y) > 0.06 || std::abs(s.avg_z) > 0.06) {
    std::printf("  [FAIL] %s: avg y/z=(%.3f, %.3f), expected ~0\n", name, s.avg_y, s.avg_z);
    ok = false;
  }
  return ok;
}
}  // namespace

int main()
{
  const std::string source_config = std::string(YC_SOURCE_DIR) + "/configs/infantry.yaml";
  const std::filesystem::path temp_dir = std::filesystem::temp_directory_path();
  const std::string normal_path = (temp_dir / "yc_vision_rotate180_normal.yaml").string();
  const std::string rotated_path = (temp_dir / "yc_vision_rotate180_flipped.yaml").string();

  if (!write_temp_config(source_config, normal_path, false) ||
      !write_temp_config(source_config, rotated_path, true)) {
    std::printf("FAIL: 无法生成临时测试配置（源：%s）\n", source_config.c_str());
    return 1;
  }

  std::printf("=== camera_rotate_180_test ===\n");
  const Stats normal = run_scenario(Scenario{false, normal_path});
  const Stats rotated = run_scenario(Scenario{true, rotated_path});

  int failures = 0;
  if (!check_stats("rotate_180=false", normal)) ++failures;
  if (!check_stats("rotate_180=true", rotated)) ++failures;
  if (!verify_flip_plumbing(rotated_path)) ++failures;

  // 两场景应解出几乎相同的云台系位置；若翻转链路有误，这里通常出现明显镜像偏差。
  const double dx = rotated.avg_x - normal.avg_x;
  const double dy = rotated.avg_y - normal.avg_y;
  const double dz = rotated.avg_z - normal.avg_z;
  std::printf("rotated - normal: dx=%.4f, dy=%.4f, dz=%.4f m\n", dx, dy, dz);
  if (std::abs(dx) > 0.04 || std::abs(dy) > 0.04 || std::abs(dz) > 0.04) {
    std::printf("  [FAIL] rotate_180 与基准解算结果偏差过大（检查图像翻转/内参/外参）\n");
    ++failures;
  }

  std::error_code ec;
  std::filesystem::remove(normal_path, ec);
  std::filesystem::remove(rotated_path, ec);

  if (failures == 0) {
    std::printf("=== camera_rotate_180_test PASS ===\n");
    return 0;
  }
  std::printf("=== camera_rotate_180_test FAIL: %d checks failed ===\n", failures);
  return 1;
}
