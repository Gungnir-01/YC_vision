// tests/camera_snapshot_test.cpp — 用当前相机后端采集标定用 PNG 静帧
//
// 交互模式（推荐，有显示器）：
//   ./build/camera_snapshot configs/sentry_hik.yaml data/calibration/images board
//   按键：s/空格=保存，u=撤销上一张，q/ESC=退出
//
// 无显示器 / 定时抓拍：
//   ./build/camera_snapshot configs/sentry_hik.yaml data/calibration/images board --interval 2.0 --max 40
//
// 保存的是无损 PNG（原分辨率、原始宽高比），不要用录屏/JPEG 代替标定图。
#include <opencv2/opencv.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <string>

#include "io/camera.hpp"
#include "tools/logger.hpp"

namespace
{
std::string image_path(
  const std::filesystem::path & dir, const std::string & prefix, int index)
{
  std::ostringstream name;
  name << prefix << "_" << std::setw(4) << std::setfill('0') << index << ".png";
  return (dir / name.str()).string();
}

void print_usage(const char * program)
{
  std::printf(
    "用法: %s <config.yaml> <output_dir> [prefix] [--interval SEC] [--max N]\n"
    "\n"
    "  prefix      输出文件名前缀，默认 calib\n"
    "  --interval  定时模式：每隔 SEC 秒自动保存一张（无窗口）；默认 0 = 交互模式\n"
    "  --max       本次最多保存多少张，默认 60\n"
    "\n"
    "交互模式：s/空格=保存，u=撤销上一张，q/ESC=退出。\n"
    "示例：%s configs/sentry_hik.yaml data/calibration/images board\n",
    program, program);
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 3)
  {
    print_usage(argv[0]);
    return 1;
  }

  const std::string config_path = argv[1];
  std::filesystem::path output_dir = argv[2];
  std::string prefix = "calib";
  double interval_sec = 0.0;
  int max_images = 60;

  for (int i = 3; i < argc; ++i)
  {
    const std::string arg = argv[i];
    if (arg == "--interval")
    {
      if (i + 1 >= argc)
      {
        std::printf("错误：--interval 缺少数值\n");
        return 1;
      }
      interval_sec = std::atof(argv[++i]);
    }
    else if (arg == "--max")
    {
      if (i + 1 >= argc)
      {
        std::printf("错误：--max 缺少数值\n");
        return 1;
      }
      max_images = std::atoi(argv[++i]);
    }
    else if (arg == "-h" || arg == "--help")
    {
      print_usage(argv[0]);
      return 0;
    }
    else if (!arg.empty() && arg[0] == '-')
    {
      std::printf("错误：未知参数 %s\n", arg.c_str());
      print_usage(argv[0]);
      return 1;
    }
    else
    {
      prefix = arg;
    }
  }

  if (interval_sec < 0.0)
  {
    std::printf("错误：--interval 必须大于等于 0\n");
    return 1;
  }
  if (max_images <= 0)
  {
    std::printf("错误：--max 必须是正整数\n");
    return 1;
  }

  std::error_code ec;
  std::filesystem::create_directories(output_dir, ec);
  if (ec)
  {
    std::printf("错误：无法创建输出目录 %s: %s\n", output_dir.string().c_str(), ec.message().c_str());
    return 1;
  }

  const bool auto_mode = interval_sec > 0.0;
  const bool has_display =
    std::getenv("DISPLAY") != nullptr || std::getenv("WAYLAND_DISPLAY") != nullptr;
  if (!auto_mode && !has_display)
  {
    std::printf(
      "错误：当前没有 DISPLAY/WAYLAND_DISPLAY，无法打开预览窗口。\n"
      "请通过 SSH X11 转发/本机桌面运行，或改用：\n"
      "  %s %s %s %s --interval 2.0 --max 40\n",
      argv[0], config_path.c_str(), output_dir.string().c_str(), prefix.c_str());
    return 1;
  }

  tools::logger()->set_level(tools::LogLevel::info);

  try
  {
    io::Camera camera(config_path);
    cv::Mat img;
    std::chrono::steady_clock::time_point timestamp;

    int saved = 0;
    int next_index = 1;
    std::string last_saved_path;
    auto last_auto_save = std::chrono::steady_clock::now();
    auto last_key_save = std::chrono::steady_clock::now() - std::chrono::seconds(1);
    const std::string window = "camera_snapshot (s=save, u=undo, q=quit)";
    bool window_created = false;
    bool announced_size = false;

    while (saved < max_images)
    {
      if (!camera.read(img, timestamp) || img.empty())
      {
        tools::logger()->error("[snapshot] camera read failed");
        break;
      }

      if (!announced_size)
      {
        announced_size = true;
        std::printf(
          "相机图像: %dx%d，输出目录: %s，前缀: %s，目标张数: %d\n",
          img.cols, img.rows, output_dir.string().c_str(), prefix.c_str(), max_images);
        std::printf(
          "提示：保持整块标定板清晰、完整；覆盖画面四角、远近和左右/上下/旋转倾斜。\n");
      }

      auto save_image = [&]() -> bool {
        while (std::filesystem::exists(image_path(output_dir, prefix, next_index)))
        {
          ++next_index;
        }
        const std::string path = image_path(output_dir, prefix, next_index);
        if (!cv::imwrite(path, img))
        {
          tools::logger()->error("[snapshot] 写入失败: {}", path);
          return false;
        }
        ++next_index;
        ++saved;
        last_saved_path = path;
        std::printf("[snapshot] %d/%d 已保存 %s\n", saved, max_images, path.c_str());
        return true;
      };

      if (auto_mode)
      {
        const auto now = std::chrono::steady_clock::now();
        const double elapsed =
          std::chrono::duration<double>(now - last_auto_save).count();
        if (elapsed >= interval_sec)
        {
          last_auto_save = now;
          save_image();
        }
        continue;
      }

      if (!window_created)
      {
        cv::namedWindow(window, cv::WINDOW_NORMAL);
        cv::resizeWindow(window, 960, 720);
        window_created = true;
      }

      cv::Mat preview = img;
      const double scale = std::min(
        1.0, std::min(960.0 / static_cast<double>(img.cols), 720.0 / static_cast<double>(img.rows)));
      if (scale < 1.0)
      {
        cv::resize(img, preview, cv::Size(), scale, scale, cv::INTER_AREA);
      }

      cv::Mat canvas = preview.clone();
      cv::putText(
        canvas, "s=save  u=undo  q=quit", cv::Point(12, 28), cv::FONT_HERSHEY_SIMPLEX, 0.7,
        cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
      cv::putText(
        canvas, std::to_string(saved) + "/" + std::to_string(max_images), cv::Point(12, 58),
        cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
      cv::imshow(window, canvas);

      const int key = cv::waitKey(1);
      if (key == 'q' || key == 'Q' || key == 27)
      {
        break;
      }
      if (cv::getWindowProperty(window, cv::WND_PROP_VISIBLE) < 1.0)
      {
        break;
      }

      const auto now = std::chrono::steady_clock::now();
      if ((key == 's' || key == 'S' || key == ' ') &&
          now - last_key_save > std::chrono::milliseconds(300))
      {
        last_key_save = now;
        save_image();
      }
      else if ((key == 'u' || key == 'U') && !last_saved_path.empty())
      {
        std::error_code remove_ec;
        std::filesystem::remove(last_saved_path, remove_ec);
        if (remove_ec)
        {
          tools::logger()->warn("[snapshot] 无法撤销 {}: {}", last_saved_path, remove_ec.message());
        }
        else
        {
          std::printf("[snapshot] 已撤销 %s\n", last_saved_path.c_str());
          last_saved_path.clear();
          --saved;
          --next_index;
        }
      }
    }

    if (window_created)
    {
      cv::destroyWindow(window);
    }
    std::printf(
      "[snapshot] 结束：已保存 %d 张到 %s。下一步运行 calibrate_camera.py。\n",
      saved, output_dir.string().c_str());
    return saved > 0 ? 0 : 1;
  }
  catch (const std::exception & e)
  {
    tools::logger()->error("[snapshot] fatal: {}", e.what());
    return 1;
  }
}
