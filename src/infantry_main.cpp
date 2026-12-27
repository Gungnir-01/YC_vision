// src/infantry_main.cpp — 步兵自瞄入口
#include <opencv2/opencv.hpp>

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <list>
#include <exception>
#include <iostream>
#include <string>
#include <vector>

#include "io/camera.hpp"
#include "io/command.hpp"
#include "io/gimbal.hpp"
#include "src/aim_view.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/detector.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/transform.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/runtime.hpp"
#include "tools/math_tools.hpp"
#include "tools/version.hpp"
#include "tools/yaml.hpp"

namespace
{
const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{version v | false | 输出编译器/C++/OpenCV/构建信息}"
  "{@config-path | configs/infantry.yaml | yaml 配置文件路径}"
  "{frames n | 0 | 运行帧数，0 表示无限}"
  "{display d | false | 是否显示调试画面}"
  "{log-level l | | 日志级别 debug/info/warn/error，空则读配置}";

}  // namespace

int main(int argc, char ** argv)
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  if (cli.get<bool>("version")) {
    std::cout << tools::build_info();
    return 0;
  }

  const std::string config_path = cli.get<std::string>(0);
  if (config_path.empty()) {
    cli.printMessage();
    return 1;
  }

  try {
    const auto config = tools::load(config_path);
    const auto debug = config["debug"];

    std::string log_level = cli.get<std::string>("log-level");
    if (log_level.empty()) log_level = tools::read<std::string>(debug, "log_level", "info");
    tools::logger()->set_level(log_level);
    tools::logger()->info("[build]\n{}", tools::build_info());
    tools::apply_runtime_config(config);

    const int cli_frames = cli.get<int>("frames");
    int max_frames = cli_frames > 0 ? cli_frames : tools::read<int>(debug, "max_frames", 0);
    if (max_frames < 0) max_frames = 0;

    bool show = cli.get<bool>("display") || tools::read<bool>(debug, "show", false);
    if (show && std::getenv("DISPLAY") == nullptr) {
      tools::logger()->warn("[main] display requested but DISPLAY is not set; disable");
      show = false;
    }

    const double log_interval = tools::read<double>(debug, "log_interval", 1.0);

    tools::Exiter exiter;

    io::Camera camera(config_path);
    io::Gimbal gimbal(config_path);
    auto_aim::Transform transform(config_path);
    auto_aim::Detector detector(config_path);
    auto_aim::Solver solver(config_path, transform);
    auto_aim::Tracker tracker(config_path);
    auto_aim::Aimer aimer(config_path);

    int frame_count = 0;
    int fps_frames = 0;
    double reproj_sum = 0.0;
    int reproj_count = 0;
    double latency_sum_ms = 0.0;
    int latency_count = 0;
    bool quit_by_user = false;

    double view_fps = 0.0;
    auto last_frame_time = std::chrono::steady_clock::now();
    const std::string window_name = "YC_vision Infantry [q/ESC]";

    // 调试窗口：画相机画面 + 候选/锁定目标 + HUD；返回 false 表示用户退出。
    auto show_view = [&](
                       cv::Mat & frame_img, const std::list<auto_aim::Armor> & armors,
                       const std::list<auto_aim::Target> & targets,
                       const io::Command & command, const io::GimbalState & gimbal_state,
                       double latency_ms) {
      const bool auto_aim = gimbal_state.mode == io::GimbalMode::AUTO_AIM;
      aim_view::Info info;
      info.robot = "INFANTRY";
      info.gimbal_mode = auto_aim ? "AUTO_AIM" : "IDLE";
      info.tracker_state = auto_aim ? tracker.state() : "idle";
      info.armors = static_cast<int>(armors.size());
      info.fps = view_fps;
      info.latency_ms = latency_ms;
      info.distance_m = targets.empty() ? 0.0 : targets.front().distance();
      const std::vector<auto_aim::TrackInfo> track_infos =
        auto_aim ? tracker.tracks() : std::vector<auto_aim::TrackInfo>{};
      aim_view::draw(
        frame_img, armors, auto_aim ? tracker.tracked_armor() : nullptr, targets, command, info,
        track_infos);
      return aim_view::show(frame_img, window_name);
    };

    auto log_start = std::chrono::steady_clock::now();
    auto last_mode = io::GimbalMode::IDLE;

    while (!exiter.exit() && !quit_by_user) {
      if (max_frames > 0 && frame_count >= max_frames) break;

      cv::Mat img;
      std::chrono::steady_clock::time_point timestamp;
      if (!camera.read(img, timestamp)) {
        tools::logger()->error("[main] camera read failed, exit");
        break;
      }

      const auto frame_now = std::chrono::steady_clock::now();
      const double frame_dt = tools::delta_time(frame_now, last_frame_time);
      last_frame_time = frame_now;
      if (frame_dt > 1e-6) {
        const double instant_fps = 1.0 / frame_dt;
        view_fps = view_fps > 0.0 ? 0.9 * view_fps + 0.1 * instant_fps : instant_fps;
      }

      // 下位机模式：只有 AUTO_AIM 才由视觉控制，其余模式发“不控制”让电控手动。
      const io::GimbalState state = gimbal.state();
      if (state.mode != last_mode) {
        tools::logger()->info("[main] gimbal mode -> {}", static_cast<int>(state.mode));
        last_mode = state.mode;
      }

      if (state.mode != io::GimbalMode::AUTO_AIM) {
        gimbal.send(io::Command{});
        if (show) {
          const std::list<auto_aim::Armor> no_armors;
          const std::list<auto_aim::Target> no_targets;
          const io::Command idle_command{};
          if (!show_view(img, no_armors, no_targets, idle_command, state, -1.0)) {
            quit_by_user = true;
          }
        }
        ++frame_count;
        continue;
      }

      // 步兵：用下位机反馈的云台角更新“世界系”。
      // 注意：没有 IMU，底盘旋转无法补偿；步兵的相对角命令可以规避一部分漂移。
      transform.set_gimbal_angles(state.yaw, state.pitch);

      // 1) 传统视觉检测：输出 2D 灯条/装甲板候选。
      auto armors = detector.detect(img);

      // 2) PnP：给每个候选填 3D 位置/姿态/重投影误差；失败的不进 Tracker。
      for (auto & armor : armors) {
        if (solver.solve(armor)) {
          reproj_sum += armor.reprojection_error;
          ++reproj_count;
        }
      }

      // 3) 跟踪：多帧关联 + EKF 预测；输出最多一个 Target。
      auto targets = tracker.track(armors, timestamp, img.size());

      // 4) 决策：提前量/弹道/开火判定；无目标/不可解时 control=false。
      io::Command command = aimer.aim(targets, state, transform);

      // 5) 发送：CRC16 + SP 协议；Mock 模式只记录，不写串口。
      gimbal.send(command);

      const auto now = std::chrono::steady_clock::now();
      const double latency_ms = tools::delta_time(now, timestamp) * 1000.0;
      latency_sum_ms += latency_ms;
      ++latency_count;

      ++frame_count;
      ++fps_frames;

      if (show) {
        if (!show_view(img, armors, targets, command, state, latency_ms)) quit_by_user = true;
      }

      const double elapsed = tools::delta_time(now, log_start);
      if (elapsed >= log_interval) {
        const double fps = static_cast<double>(fps_frames) / std::max(elapsed, 1e-6);
        const double avg_reproj = reproj_count > 0 ? reproj_sum / reproj_count : 0.0;
        const double avg_latency = latency_count > 0 ? latency_sum_ms / latency_count : 0.0;
        const double target_distance = targets.empty() ? 0.0 : targets.front().distance();
        std::string vehicle_log;
        for (const auto & info : tracker.tracks()) {
          if (!info.selected || !info.vehicle || !info.target.initialized()) continue;
          vehicle_log = tools::format(
            " veh=({:.2f},{:.2f},{:.2f}) w={:+.2f} r={:.3f} plate={}",
            info.vehicle_center[0], info.vehicle_center[1], info.vehicle_center[2],
            info.vehicle_yaw_rate, info.vehicle_radius, info.selected_armor + 1);
          break;
        }
        tools::logger()->info(
          "[main] fps={:.1f} frames={} armors={} tracks={} selected={} reproj={:.2f}px "
          "target={} dist={:.2f}m cmd=({:.2f},{:.2f})deg fire={} latency={:.1f}ms{}",
          fps, frame_count, armors.size(), tracker.track_count(), tracker.selected_track_id(),
          avg_reproj, tracker.state(), target_distance, tools::rad2deg(command.yaw),
          tools::rad2deg(command.pitch), command.fire, avg_latency, vehicle_log);

        log_start = now;
        fps_frames = 0;
        reproj_sum = 0.0;
        reproj_count = 0;
        latency_sum_ms = 0.0;
        latency_count = 0;
      }
    }

    tools::logger()->info("[main] exit, frames={}", frame_count);
  } catch (const std::exception & e) {
    tools::logger()->error("[main] fatal: {}", e.what());
    return 1;
  }

  return 0;
}
