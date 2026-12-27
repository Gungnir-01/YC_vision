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
//   ./build/auto_aim_offline_test <config> <video> [max_frames] [--display] [--rotate-180]
//
// --rotate-180：把视频帧翻转 180° 后再处理，用于回放相机倒置时直接录下的未旋转
//   原始视频；config 的 transform 内参应填旋转后正立画面的值。camera_record_test
//   录下的视频已经过 rotate_180，回放时不要加此参数（否则会翻两次）。
#include <opencv2/opencv.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "io/command.hpp"
#include "src/aim_view.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/detector.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/transform.hpp"
#include "tools/camera_orientation.hpp"
#include "tools/logger.hpp"
#include "tools/runtime.hpp"

int main(int argc, char ** argv)
{
  if (argc < 3) {
    std::printf(
      "用法: %s <config.yaml> <video> [max_frames] [--display] [--rotate-180]\n", argv[0]);
    return 1;
  }

  const std::string config_path = argv[1];
  const std::string video_path = argv[2];
  int max_frames = 300;
  bool display_arg = false;
  bool rotate_180 = false;
  for (int i = 3; i < argc; ++i) {
    const std::string flag = argv[i];
    if (flag == "--display") {
      display_arg = true;
    } else if (flag == "--rotate-180") {
      rotate_180 = true;
    } else {
      const int value = std::atoi(flag.c_str());
      if (value > 0) max_frames = value;
    }
  }
  const bool display = display_arg && std::getenv("DISPLAY") != nullptr;

  tools::logger()->set_level(tools::LogLevel::warn);

  try {
    tools::apply_runtime_config(tools::load(config_path));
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
      "video=%s resolution=%dx%d total_frames=%d rotate_180=%d\n", video_path.c_str(),
      static_cast<int>(capture.get(cv::CAP_PROP_FRAME_WIDTH)),
      static_cast<int>(capture.get(cv::CAP_PROP_FRAME_HEIGHT)), total, rotate_180 ? 1 : 0);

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

    double display_fps = 0.0;
    auto last_frame_time = std::chrono::steady_clock::now();
    cv::Mat img;
    while (frames < max_frames && capture.read(img)) {
      if (rotate_180) tools::rotate_image_180(img);
      const auto timestamp = std::chrono::steady_clock::now();
      const double frame_dt = std::chrono::duration<double>(timestamp - last_frame_time).count();
      last_frame_time = timestamp;
      if (frame_dt > 1e-6) {
        const double instant_fps = 1.0 / frame_dt;
        display_fps = display_fps > 0.0 ? 0.9 * display_fps + 0.1 * instant_fps : instant_fps;
      }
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
        aim_view::Info info;
        info.robot = "OFFLINE";
        info.gimbal_mode = "AUTO_AIM";
        info.tracker_state = tracker.state();
        info.armors = static_cast<int>(armors.size());
        info.fps = display_fps;
        info.latency_ms = -1.0; // 离线回放没有真实相机延迟
        info.distance_m = targets.empty() ? 0.0 : targets.front().distance();
        aim_view::draw(
          img, armors, tracker.tracked_armor(), targets, command, info, tracker.tracks());
        if (!aim_view::show(img, "YC_vision Offline [q/ESC]")) break;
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
