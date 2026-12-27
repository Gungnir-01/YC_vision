// tests/camera_snapshot_test.cpp — 用当前相机后端采集标定用 PNG 静帧
//
// 交互模式（推荐，有显示器）：
//   ./build/camera_snapshot configs/sentry_hik.yaml data/calibration/images board
//   按键：s/空格=保存，u=撤销上一张，q/ESC=退出
//
// 无显示器 / 定时抓拍：
//   ./build/camera_snapshot configs/sentry_hik.yaml data/calibration/images board --interval 2.0 --max 40
//
// 无显示器 / 浏览器手动采图（推荐用于 SSH/VS Code 远程）：
//   ./build/camera_snapshot_test configs/sentry_test.yaml data/calibration/images board --control-dir /tmp/yc_calib_ctl
//   python3 tools/calibration/calibration_ui.py --control-dir /tmp/yc_calib_ctl --images-dir data/calibration/images --port 8765
//   浏览器打开 http://127.0.0.1:8765/ ，点按钮/快捷键保存、撤销、退出；
//   C++ 工具把实时预览写入 <control-dir>/frame.jpg，并轮询 <control-dir>/command。
//
// 保存的是无损 PNG（原分辨率、原始宽高比），不要用录屏/JPEG 代替标定图。
//
// camera.rotate_180=true 时：工具保存/预览的是 io::Camera 旋转后的正立画面，
// 与 transform.camera_matrix/distort_coeffs 的口径一致，标定结果可直接写入配置。
// 如果标定图来自 MVS 客户端等直接保存的“原始倒置画面”，标定时加 --input-inverted。
#include <opencv2/opencv.hpp>

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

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

// ---------- 浏览器采图 IPC（与 tools/calibration/calibration_ui.py 配合） ----------
std::string trim_text(const std::string & text)
{
  const auto begin = text.find_first_not_of(" \t\r\n");
  if (begin == std::string::npos) return {};
  const auto end = text.find_last_not_of(" \t\r\n");
  return text.substr(begin, end - begin + 1);
}

bool write_bytes_atomic(const std::string & path, const void * data, std::size_t size)
{
  const std::string tmp_path = path + ".tmp";
  std::ofstream output(tmp_path, std::ios::binary | std::ios::trunc);
  if (!output) return false;
  output.write(static_cast<const char *>(data), static_cast<std::streamsize>(size));
  output.close();
  if (!output) {
    std::error_code ec;
    std::filesystem::remove(tmp_path, ec);
    return false;
  }
  std::error_code ec;
  std::filesystem::rename(tmp_path, path, ec);
  if (ec) {
    std::filesystem::remove(tmp_path, ec);
    return false;
  }
  return true;
}

bool write_preview_jpeg(const std::string & path, const cv::Mat & img)
{
  if (img.empty()) return false;
  std::vector<uchar> encoded;
  const std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, 85};
  if (!cv::imencode(".jpg", img, encoded, params)) return false;
  return write_bytes_atomic(path, encoded.data(), encoded.size());
}

// 读取并消费命令文件；Python 侧用临时文件 + rename 原子写入，避免读到半截内容。
std::string read_control_command(const std::string & path)
{
  std::ifstream input(path, std::ios::binary);
  if (!input) return {};
  std::ostringstream buffer;
  buffer << input.rdbuf();
  input.close();
  std::error_code ec;
  std::filesystem::remove(path, ec);
  return trim_text(buffer.str());
}

void write_control_status(
  const std::string & path, int saved, int max_images, bool done,
  const std::string & last_saved_path, const std::string & message, const cv::Mat & frame)
{
  std::ostringstream text;
  text << "saved=" << saved << "\n";
  text << "max=" << max_images << "\n";
  text << "done=" << (done ? 1 : 0) << "\n";
  if (!frame.empty()) text << "frame=" << frame.cols << "x" << frame.rows << "\n";
  text << "last=" << last_saved_path << "\n";
  text << "message=" << message << "\n";
  const std::string data = text.str();
  write_bytes_atomic(path, data.data(), data.size());
}

// 输出灰度均值/分位数，调低照度曝光时不用再拿图片去外部脚本里看。
void print_luminance_stats(const cv::Mat & img)
{
  if (img.empty()) return;
  cv::Mat gray;
  if (img.channels() == 3) {
    cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
  } else if (img.channels() == 4) {
    cv::cvtColor(img, gray, cv::COLOR_BGRA2GRAY);
  } else if (img.channels() == 1) {
    gray = img;
  } else {
    return;
  }

  int hist_size = 256;
  float range[] = {0.0f, 256.0f};
  const float * ranges[] = {range};
  cv::Mat hist;
  cv::calcHist(&gray, 1, nullptr, cv::Mat(), hist, 1, &hist_size, ranges);

  const double total = static_cast<double>(gray.rows) * gray.cols;
  double cumulative = 0.0;
  int p50 = 0;
  int p90 = 0;
  int p99 = 0;
  bool got_p50 = false;
  bool got_p90 = false;
  bool got_p99 = false;
  double clipped_fraction = 0.0;
  for (int i = 0; i < hist_size; ++i) {
    const double count = hist.at<float>(i);
    cumulative += count;
    if (!got_p50 && cumulative >= total * 0.50) {
      p50 = i;
      got_p50 = true;
    }
    if (!got_p90 && cumulative >= total * 0.90) {
      p90 = i;
      got_p90 = true;
    }
    if (!got_p99 && cumulative >= total * 0.99) {
      p99 = i;
      got_p99 = true;
    }
    if (i >= 250) clipped_fraction += count;
  }
  const double mean = cv::mean(gray)[0];
  std::printf(
    "[exposure] mean=%.1f/255 p50=%d p90=%d p99=%d >=250=%.2f%%\n", mean, p50, p90, p99,
    100.0 * clipped_fraction / total);
}

void print_usage(const char * program)
{
  std::printf(
    "用法: %s <config.yaml> <output_dir> [prefix] [--interval SEC] [--max N]\n"
    "       [--control-dir DIR] [--preview-fps N]\n"
    "\n"
    "  prefix        输出文件名前缀，默认 calib\n"
    "  --interval    定时模式：每隔 SEC 秒自动保存一张（无窗口）；默认 0 = 交互模式\n"
    "  --max         本次最多保存多少张，默认 60\n"
    "  --control-dir 浏览器采图控制目录：写 frame.jpg/status.txt，读 command(save|undo|quit)；\n"
    "                配合 tools/calibration/calibration_ui.py 使用，无需 DISPLAY\n"
    "  --preview-fps 浏览器预览写入帧率（仅 --control-dir），默认 8\n"
    "\n"
    "交互模式（有显示器）：s/空格=保存，u=撤销上一张，q/ESC=退出。\n"
    "浏览器模式（无显示器）：先启动本工具 --control-dir，再启动 calibration_ui.py 打开网页。\n"
    "camera.rotate_180=true 时保存的是旋转后的正立画面（与 transform 内参口径一致）；\n"
    "若标定图是相机直接保存的原始倒置画面，标定时给 calibrate_camera.py 加 --input-inverted。\n"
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
  std::string control_dir;
  double preview_fps = 8.0;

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
    else if (arg == "--control-dir")
    {
      if (i + 1 >= argc)
      {
        std::printf("错误：--control-dir 缺少目录\n");
        return 1;
      }
      control_dir = argv[++i];
    }
    else if (arg == "--preview-fps")
    {
      if (i + 1 >= argc)
      {
        std::printf("错误：--preview-fps 缺少数值\n");
        return 1;
      }
      preview_fps = std::atof(argv[++i]);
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

  const bool control_mode = !control_dir.empty();
  if (control_mode && (preview_fps < 0.5 || preview_fps > 30.0))
  {
    std::printf("错误：--preview-fps 必须在 0.5~30 之间\n");
    return 1;
  }

  std::error_code ec;
  std::filesystem::create_directories(output_dir, ec);
  if (ec)
  {
    std::printf("错误：无法创建输出目录 %s: %s\n", output_dir.string().c_str(), ec.message().c_str());
    return 1;
  }
  if (control_mode)
  {
    std::filesystem::create_directories(control_dir, ec);
    if (ec)
    {
      std::printf(
        "错误：无法创建控制目录 %s: %s\n", control_dir.c_str(), ec.message().c_str());
      return 1;
    }
  }

  const bool auto_mode = interval_sec > 0.0;
  const bool has_display =
    std::getenv("DISPLAY") != nullptr || std::getenv("WAYLAND_DISPLAY") != nullptr;
  if (!auto_mode && !control_mode && !has_display)
  {
    std::printf(
      "错误：当前没有 DISPLAY/WAYLAND_DISPLAY，无法打开预览窗口。\n"
      "请通过 SSH X11 转发/本机桌面运行，或改用：\n"
      "  定时抓拍: %s %s %s %s --interval 2.0 --max 40\n"
      "  浏览器采图: %s %s %s %s --control-dir /tmp/yc_calib_ctl\n"
      "              再运行 tools/calibration/calibration_ui.py 打开网页\n",
      argv[0], config_path.c_str(), output_dir.string().c_str(), prefix.c_str(),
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
    auto last_preview_write = std::chrono::steady_clock::now() - std::chrono::seconds(1);
    const std::string window = "camera_snapshot (s=save, u=undo, q=quit)";
    bool window_created = false;
    bool announced_size = false;

    // 浏览器采图控制文件（与 tools/calibration/calibration_ui.py 约定）：
    //   <control-dir>/frame.jpg   最新预览（JPEG，无叠加，供 MJPEG 页面显示）
    //   <control-dir>/status.txt  saved/max/done/frame/last/message
    //   <control-dir>/command     UI 写入 save / undo / quit，本工具消费后删除
    const std::filesystem::path control_path(control_dir);
    const std::string control_frame_path = (control_path / "frame.jpg").string();
    const std::string control_command_path = (control_path / "command").string();
    const std::string control_status_path = (control_path / "status.txt").string();
    if (control_mode)
    {
      std::error_code cleanup_ec;
      std::filesystem::remove(control_frame_path, cleanup_ec);
      std::filesystem::remove(control_command_path, cleanup_ec);
      write_control_status(
        control_status_path, 0, max_images, false, "", "等待相机第一帧...", cv::Mat());
    }
    std::string final_message = "采集结束";
    std::string control_message = "就绪：摆好标定板后点击“保存当前画面”";

    while (saved < max_images)
    {
      if (!camera.read(img, timestamp) || img.empty())
      {
        tools::logger()->error("[snapshot] camera read failed");
        final_message = "相机读取失败";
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
        if (control_mode && !has_display)
        {
          std::printf(
            "浏览器采图模式：预览写入 %s\n"
            "请启动: python3 tools/calibration/calibration_ui.py --control-dir %s "
            "--images-dir %s --port 8765\n",
            control_frame_path.c_str(), control_dir.c_str(), output_dir.string().c_str());
        }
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
        print_luminance_stats(img);
        return true;
      };

      auto undo_image = [&]() -> bool {
        if (last_saved_path.empty()) return false;
        std::error_code remove_ec;
        std::filesystem::remove(last_saved_path, remove_ec);
        if (remove_ec)
        {
          tools::logger()->warn("[snapshot] 无法撤销 {}: {}", last_saved_path, remove_ec.message());
          return false;
        }
        std::printf("[snapshot] 已撤销 %s\n", last_saved_path.c_str());
        last_saved_path.clear();
        if (saved > 0) --saved;
        if (next_index > 1) --next_index;
        return true;
      };

      bool did_auto_save = false;
      if (auto_mode)
      {
        const auto now = std::chrono::steady_clock::now();
        const double elapsed = std::chrono::duration<double>(now - last_auto_save).count();
        if (elapsed >= interval_sec)
        {
          last_auto_save = now;
          did_auto_save = save_image();
          control_message = did_auto_save ? "定时保存成功" : "定时保存失败";
        }
      }

      if (control_mode)
      {
        const auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration<double>(now - last_preview_write).count() >= 1.0 / preview_fps)
        {
          last_preview_write = now;
          write_preview_jpeg(control_frame_path, img);
        }

        const std::string command = read_control_command(control_command_path);
        if (command == "save")
        {
          control_message = save_image() ? "已保存当前画面" : "保存失败";
        }
        else if (command == "undo")
        {
          control_message = undo_image() ? "已撤销上一张" : "没有可撤销的图片";
        }
        else if (command == "quit")
        {
          final_message = "用户结束采集";
          break;
        }
        else if (!did_auto_save && control_message.empty())
        {
          control_message = "就绪：摆好标定板后点击“保存当前画面”";
        }

        if (saved >= max_images)
        {
          final_message = "已达到目标张数";
          break;
        }
        write_control_status(
          control_status_path, saved, max_images, false, last_saved_path, control_message, img);
        continue;
      }

      if (auto_mode) continue;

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
        final_message = "用户结束采集";
        break;
      }
      if (cv::getWindowProperty(window, cv::WND_PROP_VISIBLE) < 1.0)
      {
        final_message = "窗口关闭";
        break;
      }

      const auto now = std::chrono::steady_clock::now();
      if ((key == 's' || key == 'S' || key == ' ') &&
          now - last_key_save > std::chrono::milliseconds(300))
      {
        last_key_save = now;
        save_image();
      }
      else if (key == 'u' || key == 'U')
      {
        undo_image();
      }
    }

    if (window_created)
    {
      cv::destroyWindow(window);
    }
    if (control_mode)
    {
      write_control_status(
        control_status_path, saved, max_images, true, last_saved_path, final_message,
        img.empty() ? cv::Mat() : img);
    }
    std::printf(
      "[snapshot] 结束：已保存 %d 张到 %s。下一步运行 calibrate_camera.py。\n",
      saved, output_dir.string().c_str());
    return saved > 0 ? 0 : 1;
  }
  catch (const std::exception & e)
  {
    tools::logger()->error("[snapshot] fatal: {}", e.what());
    if (control_mode)
    {
      write_control_status(
        (std::filesystem::path(control_dir) / "status.txt").string(), 0, max_images, true, "",
        std::string("错误: ") + e.what(), cv::Mat());
    }
    return 1;
  }
}
