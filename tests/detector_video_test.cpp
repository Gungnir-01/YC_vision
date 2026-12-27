// tests/detector_video_test.cpp — 用真实视频验证传统检测 + PnP（不接相机/串口）
//
// 用法：
//   ./build/detector_video_test <config> <video> [max_frames] [--display] [--verbose]
//       [--rotate-180] [--dump-jsonl output.jsonl]
//
// --verbose 会逐帧打印每块装甲板的类型/ratio/灯条像素长度/距离/重投影，
// 用来发现“平均距离 10 m，其实是画面边缘反光被误检成 BIG 装甲板”这类问题。
// --rotate-180 把视频帧翻转 180° 后再检测：用于回放相机倒置时直接录下的
//   未旋转原始视频（config 的 transform 内参应填旋转后正立画面的值）。
//   注意：camera_record_test 录下的视频已经过 rotate_180，回放时不要再加此参数。
// --dump-jsonl 写出逐帧检测的 JSONL，用于和 Python 参考推理做一致性对比。
#include <opencv2/opencv.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <string>
#include <vector>

#include "tasks/auto_aim/detector.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/transform.hpp"
#include "tools/camera_orientation.hpp"
#include "tools/format.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/runtime.hpp"

int main(int argc, char ** argv)
{
  if (argc < 3) {
    std::printf(
      "用法: %s <config.yaml> <video> [max_frames] [--display] [--verbose] "
      "[--rotate-180] [--dump-jsonl path]\n", argv[0]);
    return 1;
  }

  const std::string config_path = argv[1];
  const std::string video_path = argv[2];
  int max_frames = 200;
  bool display = false;
  bool verbose = false;
  bool rotate_180 = false;
  std::string dump_jsonl_path;
  for (int i = 3; i < argc; ++i) {
    const std::string flag = argv[i];
    if (flag == "--display") {
      display = true;
    } else if (flag == "--verbose") {
      verbose = true;
    } else if (flag == "--rotate-180") {
      rotate_180 = true;
    } else if (flag == "--dump-jsonl" && i + 1 < argc) {
      dump_jsonl_path = argv[++i];
    } else {
      const int value = std::atoi(flag.c_str());
      if (value > 0) max_frames = value;
    }
  }
  display = display && std::getenv("DISPLAY") != nullptr;

  tools::logger()->set_level(tools::LogLevel::warn);

  try {
    tools::apply_runtime_config(tools::load(config_path));
    auto_aim::Transform transform(config_path);
    transform.set_gimbal_angles(0.0, 0.0);
    auto_aim::Detector detector(config_path);
    auto_aim::Solver solver(config_path, transform);

    std::ofstream jsonl;
    if (!dump_jsonl_path.empty()) {
      jsonl.open(dump_jsonl_path);
      if (!jsonl) {
        std::printf("无法写入 JSONL: %s\n", dump_jsonl_path.c_str());
        return 1;
      }
      jsonl << std::setprecision(9);
    }

    cv::VideoCapture capture(video_path, cv::CAP_FFMPEG);
    if (!capture.isOpened()) {
      std::printf("打不开视频: %s\n", video_path.c_str());
      return 1;
    }

    const int total = static_cast<int>(capture.get(cv::CAP_PROP_FRAME_COUNT));
    std::printf(
      "backend=%s video=%s resolution=%dx%d total_frames=%d rotate_180=%d\n",
      detector.backend_name().c_str(), video_path.c_str(),
      static_cast<int>(capture.get(cv::CAP_PROP_FRAME_WIDTH)),
      static_cast<int>(capture.get(cv::CAP_PROP_FRAME_HEIGHT)), total, rotate_180 ? 1 : 0);

    int frames = 0;
    int detected_frames = 0;
    int armors_total = 0;
    int solved_total = 0;
    double distance_sum = 0.0;
    double reproj_sum = 0.0;
    std::vector<double> detect_ms;
    detect_ms.reserve(static_cast<std::size_t>(max_frames));
    const auto start = std::chrono::steady_clock::now();

    cv::Mat img;
    while (frames < max_frames && capture.read(img)) {
      ++frames;
      // 回放倒置相机原始视频时翻转回正立；config 内参应已按旋转后画面填写。
      // 若视频由 camera_record_test 录制，采集端已经翻转，不要再传 --rotate-180。
      if (rotate_180) tools::rotate_image_180(img);

      const auto detect_begin = std::chrono::steady_clock::now();
      auto armors = detector.detect(img);
      detect_ms.push_back(
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - detect_begin)
          .count());
      if (!armors.empty()) ++detected_frames;
      armors_total += static_cast<int>(armors.size());

      if (jsonl.is_open()) {
        jsonl << "{\"frame\":" << frames << ",\"detections\":[";
        bool first_detection = true;
        for (const auto & armor : armors) {
          if (!first_detection) jsonl << ',';
          first_detection = false;
          const char * color =
            armor.color == auto_aim::Color::blue
              ? "blue"
              : (armor.color == auto_aim::Color::red ? "red" : "unknown");
          jsonl << "{\"color\":\"" << color << "\",\"type\":\""
                << (armor.type == auto_aim::ArmorType::big ? "big" : "small")
                << "\",\"center\":[" << armor.center.x << ',' << armor.center.y
                << "],\"points\":[";
          for (std::size_t i = 0; i < armor.points.size(); ++i) {
            if (i > 0) jsonl << ',';
            jsonl << '[' << armor.points[i].x << ',' << armor.points[i].y << ']';
          }
          jsonl << "]}";
        }
        jsonl << "]}\n";
      }

      for (auto & armor : armors) {
        if (!solver.solve(armor)) continue;
        ++solved_total;
        distance_sum += armor.distance;
        reproj_sum += armor.reprojection_error;

        const std::string type = armor.type == auto_aim::ArmorType::big ? "BIG" : "small";
        const bool has_bars = armor.points.size() == 4 && armor.left.length > 0.0;
        const std::string text = tools::format(
          "{} {:.2f}m ratio={:.2f} {:.1f}px", type, armor.distance, armor.ratio,
          armor.reprojection_error);

        if (verbose) {
          if (has_bars) {
            std::printf(
              "frame=%d type=%s ratio=%.2f bars=%.1f/%.1f wpx=%.1f center=(%.0f,%.0f) "
              "dist=%.2fm reproj=%.2fpx\n",
              frames, type.c_str(), armor.ratio, armor.left.length, armor.right.length,
              cv::norm(armor.right.center - armor.left.center), armor.center.x, armor.center.y,
              armor.distance, armor.reprojection_error);
          } else if (armor.points.size() == 4) {
            std::printf(
              "frame=%d type=%s ratio=%.2f center=(%.0f,%.0f) pts=(%.1f,%.1f) "
              "dist=%.2fm reproj=%.2fpx\n",
              frames, type.c_str(), armor.ratio, armor.center.x, armor.center.y,
              armor.points[0].x, armor.points[0].y, armor.distance, armor.reprojection_error);
          }
        }

        if (display) {
          tools::draw_points(img, armor.points, cv::Scalar(0, 255, 0), 2);
          tools::draw_text(
            img, text, cv::Point(static_cast<int>(armor.center.x) + 6,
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
    double p50_ms = 0.0;
    double p95_ms = 0.0;
    if (!detect_ms.empty()) {
      std::sort(detect_ms.begin(), detect_ms.end());
      p50_ms = detect_ms[detect_ms.size() / 2];
      p95_ms = detect_ms[static_cast<std::size_t>(0.95 * (detect_ms.size() - 1))];
    }

    std::printf("=== detector_video_test ===\n");
    std::printf(
      "backend=%s frames=%d fps=%.1f detect_p50=%.2fms detect_p95=%.2fms "
      "detection_rate=%.1f%% armors=%d solved=%d avg_distance=%.2fm avg_reproj=%.2fpx\n",
      detector.backend_name().c_str(), frames, fps, p50_ms, p95_ms, detection_rate, armors_total,
      solved_total, avg_distance, avg_reproj);

    return (solved_total > 0 || !dump_jsonl_path.empty()) ? 0 : 1;
  } catch (const std::exception & e) {
    std::printf("fatal: %s\n", e.what());
    return 1;
  }
}
