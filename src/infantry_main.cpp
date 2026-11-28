// src/infantry_main.cpp — 步兵自瞄入口
#include <opencv2/opencv.hpp>

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <list>
#include <exception>
#include <iostream>
#include <string>

#include "io/camera.hpp"
#include "io/command.hpp"
#include "io/gimbal.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/detector.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/transform.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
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

void draw_debug(
  cv::Mat & img, const std::list<auto_aim::Armor> & armors,
  const std::list<auto_aim::Target> & targets, const io::Command & command)
{
  for (const auto & armor : armors) {
    if (!armor.solved) continue;
    tools::draw_points(img, armor.points, cv::Scalar(0, 255, 0), 2);
    tools::draw_point(img, armor.center, cv::Scalar(0, 0, 255), 3);
    const std::string text = tools::format(
      "{:.2f}m {:.1f}px", armor.distance, armor.reprojection_error);
    tools::draw_text(img, text, cv::Point(static_cast<int>(armor.center.x) + 6,
                                          static_cast<int>(armor.center.y) - 6));
  }

  const std::string state = targets.empty() ? "lost" : "tracking";
  const std::string info = tools::format(
    "{} cmd=({:.1f},{:.1f}) fire={}", state, tools::rad2deg(command.yaw),
    tools::rad2deg(command.pitch), command.fire);
  tools::draw_text(img, info, cv::Point(20, 40), cv::Scalar(0, 255, 255), 0.8, 2);
}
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

      // 下位机模式：只有 AUTO_AIM 才由视觉控制，其余模式发“不控制”让电控手动。
      const io::GimbalState state = gimbal.state();
      if (state.mode != last_mode) {
        tools::logger()->info("[main] gimbal mode -> {}", static_cast<int>(state.mode));
        last_mode = state.mode;
      }

      if (state.mode != io::GimbalMode::AUTO_AIM) {
        gimbal.send(io::Command{});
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
      latency_sum_ms += tools::delta_time(now, timestamp) * 1000.0;
      ++latency_count;

      ++frame_count;
      ++fps_frames;

      if (show) {
        draw_debug(img, armors, targets, command);
        cv::imshow("infantry", img);
        if (cv::waitKey(1) == 'q') quit_by_user = true;
      }

      const double elapsed = tools::delta_time(now, log_start);
      if (elapsed >= log_interval) {
        const double fps = static_cast<double>(fps_frames) / std::max(elapsed, 1e-6);
        const double avg_reproj = reproj_count > 0 ? reproj_sum / reproj_count : 0.0;
        const double avg_latency = latency_count > 0 ? latency_sum_ms / latency_count : 0.0;
        const double target_distance = targets.empty() ? 0.0 : targets.front().distance();
        tools::logger()->info(
          "[main] fps={:.1f} frames={} armors={} reproj={:.2f}px target={} dist={:.2f}m "
          "cmd=({:.2f},{:.2f})deg fire={} latency={:.1f}ms",
          fps, frame_count, armors.size(), avg_reproj, tracker.state(), target_distance,
          tools::rad2deg(command.yaw), tools::rad2deg(command.pitch), command.fire, avg_latency);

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
