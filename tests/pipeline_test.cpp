// tests/pipeline_test.cpp — Mock 相机全链路 + 合成图 PnP 精度基线
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "io/gimbal.hpp"
#include "io/mock_camera.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/detector.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/transform.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

#ifndef YC_SOURCE_DIR
#define YC_SOURCE_DIR "."
#endif

int main()
{
  const std::string config_path = std::string(YC_SOURCE_DIR) + "/configs/infantry.yaml";
  tools::logger()->set_level(tools::LogLevel::warn);

  io::MockCamera camera(config_path);
  io::Gimbal gimbal(config_path);
  auto_aim::Transform transform(config_path);
  auto_aim::Detector detector(config_path);
  auto_aim::Solver solver(config_path, transform);
  auto_aim::Tracker tracker(config_path);
  auto_aim::Aimer aimer(config_path);

  constexpr int kFrames = 120;
  int frames = 0;
  int detection_frames = 0;
  int solved_count = 0;
  int locked_frame = -1;
  int control_count = 0;
  int fire_count = 0;
  double reproj_sum = 0.0;
  double error_sum = 0.0;
  int error_count = 0;

  for (int i = 0; i < kFrames; ++i) {
    cv::Mat img;
    std::chrono::steady_clock::time_point timestamp;
    if (!camera.read(img, timestamp)) break;
    ++frames;

    const io::GimbalState state = gimbal.state();
    transform.set_gimbal_angles(state.yaw, state.pitch);

    auto armors = detector.detect(img);
    if (!armors.empty()) ++detection_frames;

    const double ground_truth = camera.last_target_distance();

    for (auto & armor : armors) {
      if (!solver.solve(armor)) continue;
      ++solved_count;
      reproj_sum += armor.reprojection_error;
      if (ground_truth > 0.1) {
        error_sum += std::abs(armor.distance - ground_truth) / ground_truth;
        ++error_count;
      }
      break;
    }

    auto targets = tracker.track(armors, timestamp, img.size());
    if (!targets.empty() && locked_frame < 0) locked_frame = i;

    const io::Command command = aimer.aim(targets, state, transform);
    if (command.control) ++control_count;
    if (command.fire) ++fire_count;

  }

  const double detection_rate = frames > 0 ? static_cast<double>(detection_frames) / frames : 0.0;
  const double avg_reproj = solved_count > 0 ? reproj_sum / solved_count : 0.0;
  const double avg_error = error_count > 0 ? error_sum / error_count : 1.0;

  std::printf("=== pipeline_test ===\n");
  std::printf(
    "frames=%d detection_rate=%.1f%% solved=%d avg_reproj=%.3fpx "
    "avg_pnp_relative_error=%.2f%% locked_frame=%d control=%d fire=%d\n",
    frames, detection_rate * 100.0, solved_count, avg_reproj, avg_error * 100.0, locked_frame,
    control_count, fire_count);

  int failures = 0;
  if (frames != kFrames) {
    std::printf("FAIL: frames=%d, expected %d\n", frames, kFrames);
    ++failures;
  }
  if (detection_rate < 0.9) {
    std::printf("FAIL: detection_rate=%.1f%% < 90%%\n", detection_rate * 100.0);
    ++failures;
  }
  if (avg_reproj > 2.0) {
    std::printf("FAIL: avg_reproj=%.2f px > 2 px\n", avg_reproj);
    ++failures;
  }
  if (avg_error > 0.10) {
    std::printf("FAIL: avg_pnp_relative_error=%.2f%% > 10%%\n", avg_error * 100.0);
    ++failures;
  }
  if (locked_frame < 0 || locked_frame > 30) {
    std::printf("FAIL: locked_frame=%d, expected <= 30\n", locked_frame);
    ++failures;
  }
  if (control_count <= 0) {
    std::printf("FAIL: control_count=%d\n", control_count);
    ++failures;
  }
  if (fire_count <= 0) {
    std::printf("FAIL: fire_count=%d\n", fire_count);
    ++failures;
  }

  if (failures == 0) {
    std::printf("=== pipeline_test PASS ===\n");
    return 0;
  }
  std::printf("=== pipeline_test FAIL: %d checks failed ===\n", failures);
  return 1;
}
