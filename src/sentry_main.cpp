// src/sentry_main.cpp — 哨兵自瞄入口（IMU 世界系预测）
#include <opencv2/opencv.hpp>

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <list>
#include <string>
#include <vector>

#include "io/camera.hpp"
#include "io/command.hpp"
#include "io/gimbal.hpp"
#include "io/imu.hpp"
#include "io/wdu_sentry_protocol.hpp"
#include "src/aim_view.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/detector.hpp"
#include "tasks/auto_aim/fire_controller.hpp"
#include "tasks/auto_aim/projection.hpp"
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
const char * fire_mode_text(int mode)
{
  switch (mode) {
    case io::wdu::kFireNoFire: return "NO_FIRE";
    case io::wdu::kFireAutoFire: return "AUTO_FIRE";
    case io::wdu::kFireAutoAim: return "AUTO_AIM";
    default: return "";
  }
}

const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{version v | false | 输出编译器/C++/OpenCV/构建信息}"
  "{@config-path | configs/sentry.yaml | yaml 配置文件路径}"
  "{frames n | 0 | 运行帧数，0 表示无限}"
  "{display d | false | 是否显示调试画面}"
  "{allow-fire | false | 显式允许发送 AUTO_FIRE；默认闭锁，需同时配置 aimer.auto_fire=true}"
  "{tracking-only | false | 安全跟踪：只发 NO_FIRE（摩擦轮 OFF/拨弹停），云台仍跟踪；禁火}"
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

    // 安全闸：默认不允许 AUTO_FIRE；必须显式 --allow-fire 且配置 auto_fire=true。
    // --tracking-only 时仅发 NO_FIRE（摩擦轮 OFF/拨弹停），云台仍跟踪。
    const bool allow_fire = cli.get<bool>("allow-fire");
    const bool tracking_only = cli.get<bool>("tracking-only");

    const double log_interval = tools::read<double>(debug, "log_interval", 1.0);

    tools::Exiter exiter;

    io::Camera camera(config_path);
    io::Gimbal gimbal(config_path);
    // imu.name=seasky 时直接复用 Gimbal 的 0x0002 姿态（到达时间插值）；
    // mock/dm 来源会忽略这个指针。
    io::Imu imu(config_path, &gimbal);
    auto_aim::Transform transform(config_path);
    auto_aim::Detector detector(config_path);
    auto_aim::Solver solver(config_path, transform);
    auto_aim::Tracker tracker(config_path);
    auto_aim::Aimer aimer(config_path);
    auto_aim::FireController fire_controller(config_path);
    const bool config_auto_fire = tools::read<bool>(config["aimer"], "auto_fire", false);
    if (tracking_only && allow_fire) {
      tools::logger()->warn("[SAFETY] --tracking-only overrides --allow-fire; NO_FIRE only");
    }
    if (allow_fire && !tracking_only && !config_auto_fire) {
      tools::logger()->warn(
        "[SAFETY] --allow-fire set but config aimer.auto_fire=false; AUTO_FIRE stays blocked");
    }
    fire_controller.set_allow_live_fire(allow_fire && !tracking_only && config_auto_fire);
    if (tracking_only) fire_controller.set_safe_tracking(true);
    // 心跳只在真正 AUTO_AIM + 可发送时启用（下面每帧按状态更新）。
    gimbal.set_heartbeat_enabled(false);

    int frame_count = 0;
    int fps_frames = 0;
    double reproj_sum = 0.0;
    int reproj_count = 0;
    double latency_sum_ms = 0.0;
    int latency_count = 0;
    bool quit_by_user = false;

    double view_fps = 0.0;
    auto last_frame_time = std::chrono::steady_clock::now();
    const std::string window_name = "YC_vision Sentry [q/ESC]";

    // 调试窗口：画相机画面 + 候选/锁定目标 + HUD；返回 false 表示用户退出。
    auto show_view = [&](
                       cv::Mat & frame_img, const std::list<auto_aim::Armor> & armors,
                       const std::list<auto_aim::Target> & targets,
                       const io::Command & command, const io::GimbalState & gimbal_state,
                       double latency_ms, const aim_view::DebugOverlay * overlay) {
      const bool auto_aim = gimbal_state.mode == io::GimbalMode::AUTO_AIM;
      aim_view::Info info;
      info.robot = "SENTRY";
      info.gimbal_mode = auto_aim ? "AUTO_AIM" : "IDLE";
      info.tracker_state = auto_aim ? tracker.state() : "idle";
      info.armors = static_cast<int>(armors.size());
      info.fps = view_fps;
      info.latency_ms = latency_ms;
      info.distance_m = targets.empty() ? 0.0 : targets.front().distance();
      info.send_enabled = true;
      if (overlay != nullptr && overlay->tx_fire_mode >= 0) {
        info.fire_mode = fire_mode_text(overlay->tx_fire_mode);
        info.friction_on = overlay->tx_fire_mode != io::wdu::kFireNoFire;
      }
      const std::vector<auto_aim::TrackInfo> track_infos =
        auto_aim ? tracker.tracks() : std::vector<auto_aim::TrackInfo>{};
      aim_view::draw(
        frame_img, armors, auto_aim ? tracker.tracked_armor() : nullptr, targets, command, info,
        track_infos, overlay);
      return aim_view::show(frame_img, window_name);
    };

    std::chrono::steady_clock::time_point last_tx_time{};
    bool has_tx = false;
    int last_tx_fire_mode = -1;
    int last_tx_target_state = -1;
    auto update_tx = [&](const io::Command & tx) {
      const std::uint16_t flags = io::wdu::aim_flags(tx);
      last_tx_fire_mode = static_cast<int>(flags & 0x03u);
      last_tx_target_state = static_cast<int>((flags >> 2) & 0x03u);
      last_tx_time = std::chrono::steady_clock::now();
      has_tx = true;
    };
    auto fill_tx_overlay = [&](aim_view::DebugOverlay & overlay, bool tx_enabled) {
      overlay.tx_enabled = tx_enabled;
      overlay.manual_mode = !tx_enabled;
      overlay.tx_hz = 0.0;
      overlay.tx_age_ms = has_tx ? tools::delta_time(std::chrono::steady_clock::now(), last_tx_time) * 1000.0 : -1.0;
      overlay.tx_fire_mode = has_tx ? last_tx_fire_mode : -1;
      overlay.tx_target_state = has_tx ? last_tx_target_state : -1;
      overlay.heartbeat_enabled = gimbal.heartbeat_enabled();
      overlay.heartbeat_active = gimbal.heartbeat_active();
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

      const io::GimbalState state = gimbal.state();
      if (state.mode != last_mode) {
        tools::logger()->info("[main] gimbal mode -> {}", static_cast<int>(state.mode));
        if (state.mode != io::GimbalMode::AUTO_AIM) {
          tools::logger()->warn(
            "[SAFETY] lower IDLE/manual: upper TX stopped; VRA/SWD control fire "
            "independently! Keep VRA LEFT, SWA UP; SWB up is NOT a fire stop");
        }
        last_mode = state.mode;
      }

      if (state.mode != io::GimbalMode::AUTO_AIM) {
        // 手动/IDLE：上位机不发送任何 0x0001；停止心跳（下位机看门狗会自行停发射）。
        // 下位机此时由 VRA/SWD 直接控制，绝不能用“上位机没发 AUTO_FIRE”推断不会开火。
        auto_aim::FireStatus idle_fire;
        const io::Command idle_command = fire_controller.idle(state, &idle_fire);
        gimbal.set_heartbeat_enabled(false);
        if (show) {
          const std::list<auto_aim::Armor> no_armors;
          const std::list<auto_aim::Target> no_targets;
          aim_view::DebugOverlay overlay;
          overlay.fire = &idle_fire;
          fill_tx_overlay(overlay, false);
          if (!show_view(img, no_armors, no_targets, idle_command, state, -1.0, &overlay)) {
            quit_by_user = true;
          }
        }
        ++frame_count;
        continue;
      }
      gimbal.set_heartbeat_enabled(fire_controller.keep_friction());

      // 哨兵核心：IMU 四元数 -> 世界系。
      // 用 timestamp - 1ms 取帧时刻附近的姿态，避免 IMU 最新样本比图像“超前”。
      // 世界系 EKF 后再按当前姿态算命令，这样底盘旋转不会把目标“带跑”。
      transform.set_R_gimbal2world(imu.imu_at(timestamp - std::chrono::milliseconds(1)));

      // 1) 检测 2D 候选；2) PnP 填 3D 信息；3) 跟踪；4) 瞄准；5) 发送。
      auto armors = detector.detect(img);
      for (auto & armor : armors) {
        if (solver.solve(armor)) {
          reproj_sum += armor.reprojection_error;
          ++reproj_count;
        }
      }

      auto targets = tracker.track(armors, timestamp, img.size());
      const auto aim_now = std::chrono::steady_clock::now();
      auto_aim::AimDebug aim_debug;
      io::Command raw_command = aimer.aim(targets, state, transform, &aim_debug, aim_now);
      aim_debug.track_id = tracker.selected_track_id();
      auto_aim::FireStatus fire_status;
      io::Command command = fire_controller.apply(raw_command, aim_debug, state, aim_now, &fire_status);
      gimbal.send(command);
      update_tx(command);

      const auto now = std::chrono::steady_clock::now();
      const double latency_ms = tools::delta_time(now, timestamp) * 1000.0;
      latency_sum_ms += latency_ms;
      ++latency_count;

      ++frame_count;
      ++fps_frames;

      if (show) {
        auto_aim::Projection projection(
          solver.camera_matrix(), solver.distort_coeffs(), transform, img.size());
        aim_view::DebugOverlay overlay;
        overlay.aim = &aim_debug;
        overlay.projection = &projection;
        overlay.fire = &fire_status;
        overlay.safe_tracking = fire_controller.safe_tracking();
        overlay.live_fire_armed = fire_controller.allow_live_fire();
        fill_tx_overlay(overlay, true);
        if (!show_view(img, armors, targets, command, state, latency_ms, &overlay)) {
          quit_by_user = true;
        }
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
        const std::string fire_log =
          fire_status.fire
            ? tools::format(
                " fire_cmd={} [{}] lead={:.2f}m", command.fire ? 1 : 0,
                auto_aim::fire_reason_name(fire_status.reason), aim_debug.lead_clamped_m)
            : tools::format(
                " fire_cmd=0 [{}] lead={:.2f}m",
                auto_aim::fire_reason_name(fire_status.reason), aim_debug.lead_clamped_m);
        tools::logger()->info(
          "[main] fps={:.1f} frames={} armors={} tracks={} selected={} reproj={:.2f}px "
          "target={} dist={:.2f}m cmd=({:.2f},{:.2f})deg fire={} latency={:.1f}ms{}{}",
          fps, frame_count, armors.size(), tracker.track_count(), tracker.selected_track_id(),
          avg_reproj, tracker.state(), target_distance, tools::rad2deg(command.yaw),
          tools::rad2deg(command.pitch), command.fire, avg_latency, vehicle_log, fire_log);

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
