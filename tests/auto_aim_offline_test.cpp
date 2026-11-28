// tests/auto_aim_offline_test.cpp — 离线视频全链路回放
//
// 用于在开发机上打磨传统视觉：Detector -> Solver -> Tracker -> Aimer，
// 不接相机、不接串口，直接读视频。
//
// 说明：
//   - 时间戳用“当前主机时间”，不是视频帧时间；用于检测/PnP/跟踪算法
//     的离线验证足够，但不代表实车延迟/动态预测精度。
//   - 云台姿态目前固定为 0（set_gimbal_angles(0,0)）；带云台旋转的录像
//     需要额外姿态/IMU 时间序列，后续工具再支持。
//   - 输出指标：检出率、solved 数、跟踪率、control/fire 次数、平均重投影/距离。
//
// 用法：
//   ./build/auto_aim_offline_test <config> <video> [max_frames] [--display]
#include <opencv2/opencv.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "io/command.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/detector.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/transform.hpp"
#include "tools/format.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

int main(int argc, char ** argv)
{
  if (argc < 3) {
    std::printf(
      "用法: %s <config.yaml> <video> [max_frames] [--display]\n", argv[0]);
    return 1;
  }

  const std::string config_path = argv[1];
  const std::string video_path = argv[2];
  int max_frames = (argc > 3) ? std::atoi(argv[3]) : 300;
  if (max_frames <= 0) max_frames = 300;
  const bool display =
    (argc > 4 && std::string(argv[4]) == "--display") && std::getenv("DISPLAY") != nullptr;

  tools::logger()->set_level(tools::LogLevel::warn);

  try {
    auto_aim::Transform transform(config_path);
    transform.set_gimbal_angles(0.0, 0.0);

    auto_aim::Detector detector(config_path);
    auto_aim::Solver solver(config_path, transform);
    auto_aim::Tracker tracker(config_path);
    auto_aim::Aimer aimer(config_path);

    cv::VideoCapture capture(video_path, cv::CAP_FFMPEG);
    if (!capture.isOpened()) {
      std::printf("打不开视频: %s\n", video_path.c_str());
      return 1;
    }

    const int total = static_cast<int>(capture.get(cv::CAP_PROP_FRAME_COUNT));
    std::printf(
      "video=%s resolution=%dx%d total_frames=%d\n", video_path.c_str(),
      static_cast<int>(capture.get(cv::CAP_PROP_FRAME_WIDTH)),
      static_cast<int>(capture.get(cv::CAP_PROP_FRAME_HEIGHT)), total);

    io::GimbalState state;
    state.mode = io::GimbalMode::AUTO_AIM;
    state.bullet_speed = 25.0;

    int frames = 0;
    int detected_frames = 0;
    int armors_total = 0;
    int solved_total = 0;
    int target_frames = 0;
    int control_frames = 0;
    int fire_frames = 0;
    double reproj_sum = 0.0;
    double distance_sum = 0.0;

    cv::Mat img;
    while (frames < max_frames && capture.read(img)) {
      const auto timestamp = std::chrono::steady_clock::now();
      ++frames;

      auto armors = detector.detect(img);
      if (!armors.empty()) ++detected_frames;
      armors_total += static_cast<int>(armors.size());

      for (auto & armor : armors) {
        if (!solver.solve(armor)) continue;
        ++solved_total;
        reproj_sum += armor.reprojection_error;
        distance_sum += armor.distance;
      }

      auto targets = tracker.track(armors, timestamp, img.size());
      if (!targets.empty()) ++target_frames;

      const io::Command command = aimer.aim(targets, state, transform);
      if (command.control) ++control_frames;
      if (command.fire) ++fire_frames;

      if (display) {
        for (const auto & armor : armors) {
          if (!armor.solved) continue;
          tools::draw_points(img, armor.points, cv::Scalar(0, 255, 0), 2);
          tools::draw_text(
            img,
            tools::format("{:.2f}m {:.1f}px", armor.distance, armor.reprojection_error),
            cv::Point(static_cast<int>(armor.center.x) + 6,
                      static_cast<int>(armor.center.y) - 6));
        }
        tools::draw_text(
          img,
          tools::format(
            "{} cmd=({:.1f},{:.1f}) fire={}", tracker.state(),
            tools::rad2deg(command.yaw), tools::rad2deg(command.pitch), command.fire),
          cv::Point(20, 40), cv::Scalar(0, 255, 255), 0.8, 2);
        cv::imshow("auto_aim_offline_test", img);
        if (cv::waitKey(1) == 'q') break;
      }
    }

    const double detection_rate =
      frames > 0 ? 100.0 * static_cast<double>(detected_frames) / frames : 0.0;
    const double target_rate =
      frames > 0 ? 100.0 * static_cast<double>(target_frames) / frames : 0.0;
    const double avg_reproj = solved_total > 0 ? reproj_sum / solved_total : 0.0;
    const double avg_distance = solved_total > 0 ? distance_sum / solved_total : 0.0;

    std::printf("=== auto_aim_offline_test ===\n");
    std::printf(
      "frames=%d detection_rate=%.1f%% armors=%d solved=%d target_rate=%.1f%% "
      "control=%d fire=%d avg_reproj=%.2fpx avg_distance=%.2fm\n",
      frames, detection_rate, armors_total, solved_total, target_rate, control_frames,
      fire_frames, avg_reproj, avg_distance);

    if (frames == 0 || solved_total == 0) return 1;
    return 0;
  } catch (const std::exception & e) {
    std::printf("fatal: %s\n", e.what());
    return 1;
  }
}
