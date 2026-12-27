// tests/camera_record_test.cpp — 用当前相机后端录视频，供开发机离线调传统视觉
//
// 在 NUC 上配合 configs/sentry_hik.yaml 使用：
//   ./build/camera_record_test configs/sentry_hik.yaml data/capture_3m.avi 300 120
// 开发机也可以先拿 Mock 验证录制链路。
//
// 采集线程已经应用 camera.rotate_180，所以录下的视频是正立画面（与 transform 内参
// 口径一致）。离线回放这种视频时直接用同一份配置即可，不要再加 --rotate-180；
// 只有回放相机直接保存的原始倒置视频时才需要 --rotate-180。
#include <opencv2/opencv.hpp>

#include <cstdio>
#include <cstdlib>
#include <string>

#include "io/camera.hpp"
#include "tools/logger.hpp"
#include "tools/yaml.hpp"

int main(int argc, char ** argv)
{
  if (argc < 3) {
    std::printf(
      "用法: %s <config.yaml> <output.avi> [max_frames] [fps]\n"
      "fps 建议与 camera.*.fps 一致（sentry_hik 默认 120），否则回放时间会变慢/变快。\n"
      "建议在 NUC 上用真实相机录制，再拷到开发机 data/ 离线调参。\n",
      argv[0]);
    return 1;
  }

  const std::string config_path = argv[1];
  const std::string output_path = argv[2];
  int max_frames = (argc > 3) ? std::atoi(argv[3]) : 300;
  double fps = (argc > 4) ? std::atof(argv[4]) : 60.0;
  if (max_frames <= 0) max_frames = 300;
  if (fps <= 1.0 || fps > 300.0) fps = 60.0;

  tools::logger()->set_level(tools::LogLevel::info);

  try {
    const bool rotate_180 =
      tools::read<bool>(tools::load(config_path)["camera"], "rotate_180", false);
    if (rotate_180) {
      tools::logger()->info(
        "[record] camera.rotate_180=true: frames are rotated upright before writing; replay "
        "with the same config and do NOT add --rotate-180 to offline tools");
    }
    io::Camera camera(config_path);

    cv::VideoWriter writer;
    cv::Mat img;
    std::chrono::steady_clock::time_point timestamp;
    int frames = 0;

    while (frames < max_frames) {
      if (!camera.read(img, timestamp)) {
        tools::logger()->error("[record] camera read failed");
        break;
      }
      if (img.empty()) continue;

      if (!writer.isOpened()) {
        writer.open(
          output_path, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), fps, img.size());
        if (!writer.isOpened()) {
          tools::logger()->error("[record] failed to open output: {}", output_path);
          return 1;
        }
        tools::logger()->info("[record] {} {}x{} @ {:.1f} fps", output_path, img.cols, img.rows, fps);
      }

      writer.write(img);
      ++frames;
      if (frames % 60 == 0) {
        tools::logger()->info("[record] {} frames", frames);
      }
    }

    writer.release();
    tools::logger()->info("[record] saved {} frames to {}", frames, output_path);
    return frames > 0 ? 0 : 1;
  } catch (const std::exception & e) {
    tools::logger()->error("[record] fatal: {}", e.what());
    return 1;
  }
}
