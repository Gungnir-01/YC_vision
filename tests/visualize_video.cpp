// tests/visualize_video.cpp — 把检测/PnP/跟踪/瞄准过程输出成浏览器可视化页面
//
// 用法：
//   ./build/visualize_video <config> <video> [max_frames] [--out <dir>] [--video <out.mp4>]
//       [--display] [--rotate-180]
//
// --rotate-180：把视频帧翻转 180° 后再处理/输出，用于回放相机倒置时直接录下的
//   未旋转原始视频；camera_record_test 录制的视频已经过 rotate_180，回放时不要加。
//
// 输出目录默认 visualization/<视频名>_<时间戳>/
//   frames/frame_00000.jpg  ... 每帧原图 + 灯条/候选装甲板/最终装甲板/二值图
//   index.html                  浏览器逐帧播放器（播放/暂停/上一帧/下一帧/滑条）
//   --video out.mp4             额外输出一个可直接播放的标注 MP4（推荐）
//
// 看页面：
//   1) Windows 浏览器直接打开 WSL 路径：
//      \\wsl.localhost\Ubuntu\home\jesse\YC_vision\visualization\...\index.html
//   2) 或起静态服务器：
//      cd <输出目录> && python3 -m http.server 8000
//      然后打开 http://localhost:8000
//
// 说明：本工具不接相机、不接串口，只读视频；不依赖 MVS SDK。

#include <opencv2/opencv.hpp>                 

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>

#include "io/command.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/detector.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/transform.hpp"
#include "tools/camera_orientation.hpp"
#include "tools/logger.hpp"

namespace
{
std::string timestamp_string()
{
  const auto now = std::chrono::system_clock::now();
  const auto t = std::chrono::system_clock::to_time_t(now);
  std::tm tm{};
  localtime_r(&t, &tm);
  char buffer[64];
  std::strftime(buffer, sizeof(buffer), "%Y%m%d_%H%M%S", &tm);
  return buffer;
}

std::string video_stem(const std::string & path)
{
  std::filesystem::path p(path);
  const std::string stem = p.stem().string();
  return stem.empty() ? "video" : stem;
}

void draw_scaled_rotated_rect(cv::Mat & image, const cv::RotatedRect & rect, double scale, const cv::Scalar & color, int thickness)
{
  cv::Point2f pts[4];
  rect.points(pts);
  std::vector<cv::Point> poly;
  poly.reserve(4);
  for (const auto & p : pts) {
    poly.emplace_back(static_cast<int>(p.x * scale), static_cast<int>(p.y * scale));
  }
  cv::polylines(image, poly, true, color, thickness);
}

void draw_scaled_points(cv::Mat & image, const std::vector<cv::Point2f> & points, double scale, const cv::Scalar & color, int thickness)
{
  std::vector<cv::Point> poly;
  poly.reserve(points.size());
  for (const auto & p : points) {
    poly.emplace_back(static_cast<int>(p.x * scale), static_cast<int>(p.y * scale));
  }
  if (!poly.empty()) cv::polylines(image, poly, true, color, thickness);
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 3) {
    std::printf(
      "用法: %s <config.yaml> <video> [max_frames] [--out <dir>] [--video <out.mp4>] "
      "[--display] [--rotate-180]\n", argv[0]);
    return 1;
  }

  const std::string config_path = argv[1];
  const std::string video_path = argv[2];
  int max_frames = 300;
  bool display = false;
  bool rotate_180 = false;
  std::string output_dir;
  std::string video_out_path;

  for (int i = 3; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--display") {
      display = true;
    } 
    else if (arg == "--rotate-180") {
      rotate_180 = true;
    }
    else if (arg == "--out" && i + 1 < argc) {
      output_dir = argv[++i];
    } 
    else if (arg.rfind("--out=", 0) == 0) {
      output_dir = arg.substr(6);
    } 
    else if (arg == "--video" && i + 1 < argc) {
      video_out_path = argv[++i];
    } 
    else if (arg.rfind("--video=", 0) == 0) {
      video_out_path = arg.substr(8);
    } 
    else {
      const int value = std::atoi(arg.c_str());
      if (value > 0) max_frames = value;
    }
  }

  if (output_dir.empty()) {
    output_dir = "visualization/" + video_stem(video_path) + "_" + timestamp_string();
  }
  const std::filesystem::path out_path(output_dir);
  const std::filesystem::path frames_path = out_path / "frames";
  std::filesystem::create_directories(frames_path);

  tools::logger()->set_level(tools::LogLevel::warn);

  try {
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

    double fps = capture.get(cv::CAP_PROP_FPS);
    if (fps < 1.0 || fps > 300.0) fps = 30.0;

    io::GimbalState state;
    state.mode = io::GimbalMode::AUTO_AIM;
    state.bullet_speed = 25.0;

    constexpr double PANEL_SCALE = 0.5;
    constexpr int HEADER_H = 58;
    int panel_w = 0;
    int panel_h = 0;
    int frames_written = 0;
    bool quit = false;

    cv::VideoWriter video_writer;
    if (!video_out_path.empty()) {
      // 选一个兼容性较好的编码器：.mp4 先试 avc1(H.264)，失败退 mp4v；
      // .avi 用 MJPG。尺寸要在第一帧后才知道，所以在循环里 open。
      const auto parent = std::filesystem::path(video_out_path).parent_path();
      if (!parent.empty()) std::filesystem::create_directories(parent);
    }

    cv::Mat img;
    while (!quit && frames_written < max_frames && capture.read(img)) {
      if (rotate_180) tools::rotate_image_180(img);
      auto_aim::DetectionDebug debug;
      auto armors = detector.detect(img, &debug);

      for (auto & armor : armors) solver.solve(armor);
      auto targets = tracker.track(armors, std::chrono::steady_clock::now(), img.size());
      const io::Command command = aimer.aim(targets, state, transform);

      if (panel_w == 0) {
        panel_w = static_cast<int>(img.cols * PANEL_SCALE);
        panel_h = static_cast<int>(img.rows * PANEL_SCALE);
      }

      cv::Mat canvas(panel_h + HEADER_H, panel_w * 2, CV_8UC3, cv::Scalar(18, 18, 18));

      // -------- 左：原图 + 灯条/候选装甲板/最终装甲板 --------
      cv::Mat left;
      cv::resize(img, left, cv::Size(panel_w, panel_h));

      for (const auto & lightbar : debug.lightbars) {
        draw_scaled_rotated_rect(left, lightbar.rotated_rect, PANEL_SCALE, cv::Scalar(0, 255, 255), 1);
      }

      for (const auto & armor : debug.candidate_armors) {
        draw_scaled_points(left, armor.points, PANEL_SCALE, cv::Scalar(255, 160, 0), 1);
      }

      for (const auto & armor : armors) {
        if (!armor.solved) continue;
        draw_scaled_points(left, armor.points, PANEL_SCALE, cv::Scalar(0, 255, 0), 2);
        cv::circle(
          left, cv::Point(static_cast<int>(armor.center.x * PANEL_SCALE),
                          static_cast<int>(armor.center.y * PANEL_SCALE)),
          3, cv::Scalar(0, 0, 255), -1);
        char text[192];
        std::snprintf(
          text, sizeof(text), "%s d=%.2fm reproj=%.2f", armor.type == auto_aim::ArmorType::big ? "BIG" : "small",
          armor.distance, armor.reprojection_error);
        cv::putText(
          left, text,
          cv::Point(static_cast<int>(armor.center.x * PANEL_SCALE) + 5,
                    static_cast<int>(armor.center.y * PANEL_SCALE) - 5),
          cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(0, 255, 0), 1);
      }
      cv::putText(left, "original + lightbars(yellow) + candidates(blue) + final(green)",
                  cv::Point(8, 18), cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(220, 220, 220), 1);

      // -------- 右：二值图 --------
      cv::Mat right(panel_h, panel_w, CV_8UC3, cv::Scalar(30, 30, 30));
      if (!debug.binary.empty()) {
        cv::Mat binary_bgr;
        cv::cvtColor(debug.binary, binary_bgr, cv::COLOR_GRAY2BGR);
        cv::resize(binary_bgr, right, cv::Size(panel_w, panel_h));
      }
      cv::putText(right, "threshold/binary", cv::Point(8, 18), cv::FONT_HERSHEY_SIMPLEX,
                  0.5, cv::Scalar(0, 255, 255), 1);

      left.copyTo(canvas(cv::Rect(0, HEADER_H, panel_w, panel_h)));
      right.copyTo(canvas(cv::Rect(panel_w, HEADER_H, panel_w, panel_h)));

      const std::string target_state = tracker.state();
      char header[512];
      std::snprintf(
        header, sizeof(header),
        "frame=%d armors=%zu solved=%zu target=%s cmd=(%.1f, %.1f)deg fire=%d",
        frames_written, armors.size(),
        static_cast<std::size_t>(std::count_if(armors.begin(), armors.end(), [](const auto & a) { return a.solved; })),
        target_state.c_str(), command.yaw * 180.0 / CV_PI, command.pitch * 180.0 / CV_PI,
        command.fire ? 1 : 0);
      cv::putText(canvas, header, cv::Point(10, 24), cv::FONT_HERSHEY_SIMPLEX, 0.55,
                  cv::Scalar(255, 255, 255), 1);
      cv::putText(
        canvas,
        "yellow=lightbar  blue=candidate armor  green=final armor  right=binary threshold",
        cv::Point(10, 46), cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(190, 190, 190), 1);

      if (!video_out_path.empty() && !video_writer.isOpened()) {
        const auto ext = std::filesystem::path(video_out_path).extension().string();
        int fourcc = cv::VideoWriter::fourcc('M', 'J', 'P', 'G');
        if (ext == ".mp4" || ext == ".MP4") {
          fourcc = cv::VideoWriter::fourcc('a', 'v', 'c', '1');
        }
        video_writer.open(video_out_path, fourcc, fps, canvas.size());
        if (!video_writer.isOpened() && (ext == ".mp4" || ext == ".MP4")) {
          fourcc = cv::VideoWriter::fourcc('m', 'p', '4', 'v');
          video_writer.open(video_out_path, fourcc, fps, canvas.size());
        }
        if (!video_writer.isOpened()) {
          std::printf("警告: 打不开视频输出 %s，只生成逐帧页面\n", video_out_path.c_str());
          video_out_path.clear();
        }
      }
      if (video_writer.isOpened()) video_writer.write(canvas);

      char file_name[64];
      std::snprintf(file_name, sizeof(file_name), "frame_%05d.jpg", frames_written);
      const std::filesystem::path frame_path = frames_path / file_name;
      std::vector<int> jpeg_params = {cv::IMWRITE_JPEG_QUALITY, 88};
      cv::imwrite(frame_path.string(), canvas, jpeg_params);
      ++frames_written;

      if (display) {
        cv::imshow("visualize_video", canvas);
        if (cv::waitKey(1) == 'q') quit = true;
      }
    }

    if (frames_written == 0) {
      std::printf("没有读到有效帧\n");
      return 1;
    }
    if (video_writer.isOpened()) video_writer.release();

    // -------- 生成浏览器播放器 --------
    std::ofstream html(out_path / "index.html");
    html << R"(<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<title>YC_vision 视觉识别可视化</title>
<style>
  html, body { margin: 0; background: #111; color: #eee; font-family: system-ui, sans-serif; }
  .wrap { max-width: 1500px; margin: 0 auto; padding: 16px; }
  h1 { font-size: 18px; margin: 0 0 8px; }
  .meta { color: #aaa; font-size: 13px; margin-bottom: 12px; }
  img { width: 100%; display: block; background: #000; border-radius: 6px; }
  .controls { display: flex; gap: 10px; align-items: center; margin-top: 12px; flex-wrap: wrap; }
  button { background: #2b6cb0; color: #fff; border: 0; border-radius: 5px; padding: 7px 14px; cursor: pointer; }
  button:hover { background: #3182ce; }
  input[type=range] { flex: 1; min-width: 240px; }
  select { background: #222; color: #eee; border: 1px solid #444; border-radius: 5px; padding: 5px; }
  #counter { color: #aaa; font-variant-numeric: tabular-nums; min-width: 90px; }
</style>
</head>
<body>
<div class="wrap">
  <h1>YC_vision 传统视觉识别过程</h1>
  <div class="meta" id="meta"></div>
  <img id="frame" alt="frame">
  <div class="controls">
    <button id="prev">上一帧</button>
    <button id="play">播放</button>
    <button id="next">下一帧</button>
    <input id="slider" type="range" min="0" value="0">
    <span id="counter"></span>
    <label>速度
      <select id="speed">
        <option value="0.25">0.25x</option>
        <option value="0.5">0.5x</option>
        <option value="1" selected>1x</option>
        <option value="2">2x</option>
        <option value="4">4x</option>
      </select>
    </label>
  </div>
</div>
<script>
  const frameCount = )" << frames_written << R"(;
  const fps = )" << std::fixed << std::setprecision(2) << fps << R"(;
  const img = document.getElementById('frame');
  const slider = document.getElementById('slider');
  const counter = document.getElementById('counter');
  const playBtn = document.getElementById('play');
  const speedSel = document.getElementById('speed');
  document.getElementById('meta').textContent =
    '视频: )" << video_path << R"(   帧数: ' + frameCount + '   原始 fps: ' + fps.toFixed(2) +
    '   黄色=灯条  蓝色=候选装甲板  绿色=最终装甲板  右侧=二值化';

  let index = 0;
  let timer = null;

  function pad(n) { return String(n).padStart(5, '0'); }
  function src(i) { return 'frames/frame_' + pad(i) + '.jpg'; }
  function render() {
    img.src = src(index);
    slider.value = index;
    counter.textContent = (index + 1) + ' / ' + frameCount;
  }
  function setIndex(i) {
    index = Math.max(0, Math.min(frameCount - 1, i));
    render();
  }
  function stop() {
    if (timer) { clearTimeout(timer); timer = null; playBtn.textContent = '播放'; }
  }
  function tick() {
    if (index >= frameCount - 1) { stop(); return; }
    setIndex(index + 1);
    timer = setTimeout(tick, 1000 / fps / parseFloat(speedSel.value));
  }
  function play() {
    if (timer) { stop(); return; }
    if (index >= frameCount - 1) index = 0;
    playBtn.textContent = '暂停';
    tick();
  }

  slider.max = frameCount - 1;
  playBtn.onclick = play;
  document.getElementById('prev').onclick = () => { stop(); setIndex(index - 1); };
  document.getElementById('next').onclick = () => { stop(); setIndex(index + 1); };
  slider.oninput = () => { stop(); setIndex(parseInt(slider.value, 10)); };
  speedSel.onchange = () => { if (timer) { stop(); play(); } };
  document.addEventListener('keydown', (e) => {
    if (e.key === ' ') { e.preventDefault(); play(); }
    if (e.key === 'ArrowLeft') { stop(); setIndex(index - 1); }
    if (e.key === 'ArrowRight') { stop(); setIndex(index + 1); }
  });
  render();
</script>
</body>
</html>
)";
    html.close();

    std::printf("=== visualize_video ===\n");
    std::printf("frames=%d output=%s\n", frames_written, out_path.c_str());
    if (!video_out_path.empty()) {
      std::printf("视频=%s\n", video_out_path.c_str());
    }
    std::string abs_path = std::filesystem::absolute(out_path).string();
    std::replace(abs_path.begin(), abs_path.end(), '/', '\\');
    std::printf("打开方式 1（Windows 资源管理器）：\\\\wsl.localhost\\Ubuntu%s\\index.html\n",
                abs_path.c_str());
    std::printf("打开方式 2（WSL 静态服务器）：cd %s && python3 -m http.server 8000\n",
                out_path.c_str());
    std::printf("然后浏览器打开 http://localhost:8000\n");
    return 0;
  } catch (const std::exception & e) {
    std::printf("fatal: %s\n", e.what());
    return 1;
  }
}
