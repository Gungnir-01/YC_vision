// tests/detector_video_test.cpp — 用真实视频验证传统检测 + PnP（不接相机/串口）
//
// 用法：
//   ./build/detector_video_test <config> <video> [max_frames] [--display]
#include <opencv2/opencv.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "tasks/auto_aim/detector.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/transform.hpp"
#include "tools/format.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"

int main(int argc, char ** argv)
{
  if (argc < 3) {
    std::printf("用法: %s <config.yaml> <video> [max_frames] [--display]\n", argv[0]);
    return 1;
  }

  const std::string config_path = argv[1];
  const std::string video_path = argv[2];
  int max_frames = (argc > 3) ? std::atoi(argv[3]) : 200;
  if (max_frames <= 0) max_frames = 200;
  const bool display =
    (argc > 4 && std::string(argv[4]) == "--display") && std::getenv("DISPLAY") != nullptr;

  tools::logger()->set_level(tools::LogLevel::warn);

  try {
    auto_aim::Transform transform(config_path);
    transform.set_gimbal_angles(0.0, 0.0);
    auto_aim::Detector detector(config_path);
    auto_aim::Solver solver(config_path, transform);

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

    int frames = 0;
    int detected_frames = 0;
    int armors_total = 0;
    int solved_total = 0;
    double distance_sum = 0.0;
    double reproj_sum = 0.0;
    const auto start = std::chrono::steady_clock::now();

    cv::Mat img;
    while (frames < max_frames && capture.read(img)) {
      ++frames;

      auto armors = detector.detect(img);
      if (!armors.empty()) ++detected_frames;
      armors_total += static_cast<int>(armors.size());

      for (auto & armor : armors) {
        if (!solver.solve(armor)) continue;
        ++solved_total;
        distance_sum += armor.distance;
        reproj_sum += armor.reprojection_error;

        if (display) {
          tools::draw_points(img, armor.points, cv::Scalar(0, 255, 0), 2);
          const std::string text =
            tools::format("{:.2f}m {:.1f}px", armor.distance, armor.reprojection_error);
          tools::draw_text(img, text, cv::Point(static_cast<int>(armor.center.x) + 6,
                                                static_cast<int>(armor.center.y) - 6));
        }
      }

      if (display) {
        cv::imshow("detector_video_test", img);
        if (cv::waitKey(1) == 'q') break;
      }
    }

    const double elapsed =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    const double detection_rate =
      frames > 0 ? 100.0 * static_cast<double>(detected_frames) / frames : 0.0;
    const double avg_distance = solved_total > 0 ? distance_sum / solved_total : 0.0;
    const double avg_reproj = solved_total > 0 ? reproj_sum / solved_total : 0.0;
    const double fps = elapsed > 1e-9 ? frames / elapsed : 0.0;

    std::printf("=== detector_video_test ===\n");
    std::printf(
      "frames=%d fps=%.1f detection_rate=%.1f%% armors=%d solved=%d "
      "avg_distance=%.2fm avg_reproj=%.2fpx\n",
      frames, fps, detection_rate, armors_total, solved_total, avg_distance, avg_reproj);

    return solved_total > 0 ? 0 : 1;
  } catch (const std::exception & e) {
    std::printf("fatal: %s\n", e.what());
    return 1;
  }
}
