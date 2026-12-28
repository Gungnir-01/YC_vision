// tests/auto_aim_offline_test.cpp — 离线视频全链路回放
//
// 用于在开发机上打磨传统视觉：Detector -> Solver -> Tracker -> Aimer，
// 不接相机、不接串口，直接读视频。
//
// 说明：
//   - 默认时间戳用“当前主机时间”，不是视频帧时间；用于检测/PnP/跟踪算法
//     的离线验证足够，但不代表实车延迟/动态预测精度。
//     做 11D/EKF 动态回放时请加 `--fixed-fps=40 --paced`（按视频帧率生成时间戳并
//     真实 sleep；Aimer 内部 now() 才能与帧时间一致），否则处理速度约 200+ fps，
//     会把目标角速度/速度放大数倍。
//   - 云台姿态目前固定为 0（set_gimbal_angles(0,0)）；带云台旋转的录像
//     需要额外姿态/IMU 时间序列，后续工具再支持。
//   - 输出指标：检出率、solved 数、跟踪率、control/fire 次数、平均重投影/距离，
//     以及车辆/轨迹统计（track id、selected 切换、tracking/temp_lost 帧数、yaw 命令）。
//
// 用法：
//   ./build/auto_aim_offline_test <config> <video> [max_frames]
//       [--display] [--rotate-180] [--fixed-fps=40] [--paced]
//
// --rotate-180：把视频帧翻转 180° 后再处理，用于回放相机倒置时直接录下的未旋转
//   原始视频；config 的 transform 内参应填旋转后正立画面的值。camera_record_test
//   录下的视频已经过 rotate_180，回放时不要加此参数（否则会翻两次）。
// --fixed-fps=N：按 N fps 生成固定时间戳（不 sleep；适合只看 tracker 指标，Aimer
//   的 now() 与时间戳不一致，不适合看命令角）。缺省 40。
// --paced：配合 --fixed-fps 使用，按视频时间真实 sleep，适合 Aimer/命令回放与 --display。
#include <opencv2/opencv.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <set>
#include <string>
#include <thread>

#include "io/command.hpp"
#include "src/aim_view.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/fire_controller.hpp"
#include "tasks/auto_aim/projection.hpp"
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
      "用法: %s <config.yaml> <video> [max_frames] [--display] [--rotate-180] "
      "[--fixed-fps=N] [--paced]\n",
      argv[0]);
    return 1;
  }

  const std::string config_path = argv[1];
  const std::string video_path = argv[2];
  int max_frames = 300;
  bool display_arg = false;
  bool rotate_180 = false;
  bool paced = false;
  double fixed_fps = 0.0;
  std::string save_frame_path;
  for (int i = 3; i < argc; ++i) {
    const std::string flag = argv[i];
    if (flag == "--display") {
      display_arg = true;
    } else if (flag == "--rotate-180") {
      rotate_180 = true;
    } else if (flag == "--paced") {
      paced = true;
    } else if (flag == "--save-frame" && i + 1 < argc) {
      save_frame_path = argv[++i];
    } else if (flag.rfind("--save-frame=", 0) == 0) {
      save_frame_path = flag.substr(13);
    } else if (flag.rfind("--fixed-fps=", 0) == 0) {
      fixed_fps = std::atof(flag.substr(12).c_str());
    } else if (flag == "--fixed-fps" && i + 1 < argc) {
      fixed_fps = std::atof(argv[++i]);
    } else {
      const int value = std::atoi(flag.c_str());
      if (value > 0) max_frames = value;
    }
  }
  if (paced && fixed_fps <= 0.0) fixed_fps = 40.0;
  if (fixed_fps > 0.0 && fixed_fps < 1.0) fixed_fps = 1.0;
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

    // 跟踪/命令诊断统计（11D 回放验收用）。
    std::set<int> all_track_ids;
    std::set<int> confirmed_track_ids;
    std::set<int> selected_track_ids;
    int selected_changes = 0;
    int previous_selected = -1;
    int tracking_frames = 0;
    int temp_lost_frames = 0;
    int lost_frames = 0;
    double max_abs_yaw_deg = 0.0;
    int yaw_gt5 = 0;
    int yaw_gt10 = 0;

    const auto fixed_t0 = std::chrono::steady_clock::now();
    double display_fps = 0.0;
    auto last_frame_time = std::chrono::steady_clock::now();
    cv::Mat img;
    while (frames < max_frames && capture.read(img)) {
      if (rotate_180) tools::rotate_image_180(img);
      std::chrono::steady_clock::time_point timestamp;
      if (fixed_fps > 0.0) {
        timestamp = fixed_t0 + std::chrono::microseconds(
                                  static_cast<long long>(frames * 1e6 / fixed_fps));
        if (paced) std::this_thread::sleep_until(timestamp);
        display_fps = fixed_fps;
      } else {
        timestamp = std::chrono::steady_clock::now();
        const double frame_dt =
          std::chrono::duration<double>(timestamp - last_frame_time).count();
        if (frame_dt > 1e-6) {
          const double instant_fps = 1.0 / frame_dt;
          display_fps =
            display_fps > 0.0 ? 0.9 * display_fps + 0.1 * instant_fps : instant_fps;
        }
      }
      last_frame_time = timestamp;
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

      {
        const std::string tracker_state = tracker.state();
        if (tracker_state == "tracking") {
          ++tracking_frames;
        } else if (tracker_state == "temp_lost") {
          ++temp_lost_frames;
        } else {
          ++lost_frames;
        }
        for (const auto & info : tracker.tracks()) {
          all_track_ids.insert(info.id);
          if (info.state == "tracking" || info.state == "temp_lost") {
            confirmed_track_ids.insert(info.id);
          }
        }
        const int selected = tracker.selected_track_id();
        if (selected != previous_selected) {
          if (previous_selected >= 0 || selected >= 0) ++selected_changes;
          previous_selected = selected;
        }
        if (selected >= 0) selected_track_ids.insert(selected);
      }

      const auto aim_now = std::chrono::steady_clock::now();
      auto_aim::AimDebug aim_debug;
      const io::Command command = aimer.aim(targets, state, transform, &aim_debug, aim_now);
      aim_debug.track_id = tracker.selected_track_id();
      if (command.control) ++control_frames;
      if (command.fire) ++fire_frames;
      if (targets.size() > 0) {
        const double yaw_deg = std::fabs(tools::rad2deg(command.yaw));
        max_abs_yaw_deg = std::max(max_abs_yaw_deg, yaw_deg);
        if (yaw_deg > 5.0) ++yaw_gt5;
        if (yaw_deg > 10.0) ++yaw_gt10;
      }

      const bool render = display || !save_frame_path.empty();
      if (render) {
        aim_view::Info info;
        info.robot = "OFFLINE";
        info.gimbal_mode = "AUTO_AIM";
        info.tracker_state = tracker.state();
        info.armors = static_cast<int>(armors.size());
        info.fps = display_fps;
        info.latency_ms = -1.0; // 离线回放没有真实相机延迟
        info.distance_m = targets.empty() ? 0.0 : targets.front().distance();
        info.send_enabled = false;

        auto_aim::FireStatus fire_status;
        fire_status.fire = command.fire;
        fire_status.eligible = command.fire;
        fire_status.auto_fire = aim_debug.auto_fire;
        fire_status.reason = command.fire ? auto_aim::FireReason::Firing : auto_aim::FireReason::Idle;
        auto_aim::Projection projection(
          solver.camera_matrix(), solver.distort_coeffs(), transform, img.size());
        aim_view::DebugOverlay overlay;
        overlay.aim = &aim_debug;
        overlay.projection = &projection;
        overlay.fire = &fire_status;
        overlay.tx_enabled = false;
        overlay.heartbeat_enabled = false;
        aim_view::draw(
          img, armors, tracker.tracked_armor(), targets, command, info, tracker.tracks(),
          &overlay);
        if (!save_frame_path.empty()) cv::imwrite(save_frame_path, img);
        if (display && !aim_view::show(img, "YC_vision Offline [q/ESC]")) break;
      }
    }

    const double detection_rate =
      frames > 0 ? 100.0 * static_cast<double>(detected_frames) / frames : 0.0;
    const double target_rate =
      frames > 0 ? 100.0 * static_cast<double>(target_frames) / frames : 0.0;
    const double avg_reproj = solved_total > 0 ? reproj_sum / solved_total : 0.0;
    const double avg_distance = solved_total > 0 ? distance_sum / solved_total : 0.0;

    const char * time_mode = fixed_fps > 0.0 ? (paced ? "paced" : "fixed") : "realtime";
    std::printf("=== auto_aim_offline_test ===\n");
    std::printf(
      "frames=%d detection_rate=%.1f%% armors=%d solved=%d target_rate=%.1f%% "
      "control=%d fire=%d avg_reproj=%.2fpx avg_distance=%.2fm time_mode=%s fps=%.1f\n",
      frames, detection_rate, armors_total, solved_total, target_rate, control_frames,
      fire_frames, avg_reproj, avg_distance, time_mode, fixed_fps);
    std::printf(
      "tracks: all_ids=%zu confirmed_ids=%zu selected_ids=%zu selected_changes=%d | "
      "states tracking=%d temp_lost=%d lost=%d | yaw_cmd max=%.1fdeg >5deg=%d >10deg=%d\n",
      all_track_ids.size(), confirmed_track_ids.size(), selected_track_ids.size(),
      selected_changes, tracking_frames, temp_lost_frames, lost_frames, max_abs_yaw_deg,
      yaw_gt5, yaw_gt10);

    if (frames == 0 || solved_total == 0) return 1;
    return 0;
  } catch (const std::exception & e) {
    std::printf("fatal: %s\n", e.what());
    return 1;
  }
}
