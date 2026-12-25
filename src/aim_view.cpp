#include "src/aim_view.hpp"

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <vector>

#include "tools/format.hpp"
#include "tools/img_tools.hpp"
#include "tools/math_tools.hpp"

namespace aim_view
{
namespace
{
const cv::Scalar kCandidateColor(0, 200, 255); // BGR：细黄框
const cv::Scalar kLockedColor(0, 255, 0);      // 锁定：绿色
const cv::Scalar kTempLostColor(0, 165, 255);  // 短暂丢失：橙色
const cv::Scalar kLostColor(120, 140, 255);    // 丢失：淡红
const cv::Scalar kOtherTrackColor(255, 170, 0); // 3v3 其余跟踪目标：蓝色
const cv::Scalar kHudText(240, 240, 240);
const cv::Scalar kPanelColor(15, 15, 15);

std::string track_class_label(const auto_aim::TrackInfo & track)
{
  if (track.priority_group == "infantry") return "INFANTRY";
  if (track.priority_group == "sentry") return "SENTRY";
  if (track.priority_group == "heavy") return "HEAVY";
  if (!track.name.empty() && track.name != "not_armor" && track.name != "unknown") {
    return track.name;
  }
  return "UNKNOWN";
}

cv::Scalar state_color(const std::string & state)
{
  if (state == "tracking") return kLockedColor;
  if (state == "temp_lost") return kTempLostColor;
  if (state == "idle") return cv::Scalar(0, 220, 255);
  return kLostColor;
}

// 在 anchor 左上角画一块带底色的文字标签，自动避免超出画面。
void draw_tag(
  cv::Mat & img, const std::string & text, cv::Point anchor, const cv::Scalar & fg,
  const cv::Scalar & bg = kPanelColor, double scale = 0.65, int thickness = 2)
{
  int baseline = 0;
  const cv::Size text_size =
    cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, scale, thickness, &baseline);
  const int pad = 7;
  const int box_w = text_size.width + 2 * pad;
  const int box_h = text_size.height + baseline + 2 * pad;
  cv::Rect box(anchor.x, anchor.y, box_w, box_h);
  box.x = std::clamp(box.x, 0, std::max(0, img.cols - box.width));
  box.y = std::clamp(box.y, 0, std::max(0, img.rows - box.height));
  cv::rectangle(img, box, bg, cv::FILLED);
  cv::putText(
    img, text, cv::Point(box.x + pad, box.y + pad + text_size.height),
    cv::FONT_HERSHEY_SIMPLEX, scale, fg, thickness, cv::LINE_AA);
}

// 取装甲板四角的外接矩形（像素坐标），向外扩 margin；用于锁定框。
cv::Rect armor_box(const auto_aim::Armor & armor, int margin)
{
  if (armor.points.empty()) {
    return cv::Rect(
      static_cast<int>(armor.center.x) - 20, static_cast<int>(armor.center.y) - 20, 40, 40);
  }
  float min_x = armor.points.front().x;
  float max_x = armor.points.front().x;
  float min_y = armor.points.front().y;
  float max_y = armor.points.front().y;
  for (const auto & p : armor.points) {
    min_x = std::min(min_x, p.x);
    max_x = std::max(max_x, p.x);
    min_y = std::min(min_y, p.y);
    max_y = std::max(max_y, p.y);
  }
  return cv::Rect(
    static_cast<int>(std::floor(min_x)) - margin, static_cast<int>(std::floor(min_y)) - margin,
    static_cast<int>(std::ceil(max_x - min_x)) + 2 * margin,
    static_cast<int>(std::ceil(max_y - min_y)) + 2 * margin);
}

void draw_hud(
  cv::Mat & img, const Info & info, const io::Command & command, const std::string & state,
  int tracks_count, const std::string & selected_tag)
{
  const int pad = 16;
  const int line_h = 34;
  const int panel_h = std::min(img.rows, pad * 2 + line_h * 2);
  if (panel_h <= 0 || img.cols <= 0) return;

  cv::Mat panel = img(cv::Rect(0, 0, img.cols, panel_h));
  cv::Mat tint(panel.size(), panel.type(), kPanelColor);
  cv::addWeighted(panel, 0.35, tint, 0.65, 0, panel);

  const std::string latency =
    info.latency_ms >= 0.0 ? tools::format("{:.1f} ms", info.latency_ms) : "--";
  std::string line1 = tools::format(
    "{}  |  mode: {}  |  FPS: {:.1f}  |  latency: {}  |  armors: {}", info.robot,
    info.gimbal_mode, info.fps, latency, info.armors);
  if (tracks_count > 1) line1 += tools::format("  |  tracks: {}", tracks_count);

  const bool auto_aim = info.gimbal_mode == "AUTO_AIM";
  const std::string target_text =
    (tracks_count > 1 && !selected_tag.empty())
      ? tools::format("{}  [{}]", state, selected_tag)
      : state;
  const std::string line2 =
    auto_aim
      ? tools::format(
          "TARGET: {}  |  dist: {:.2f} m  |  yaw: {:.1f} deg  pitch: {:.1f} deg  |  fire: {}",
          target_text, info.distance_m, tools::rad2deg(command.yaw),
          tools::rad2deg(command.pitch), command.fire ? "ON" : "OFF")
      : "TARGET: --  |  waiting for gimbal AUTO_AIM (enable SWA + SWB)";

  const int y1 = pad + 22;
  const int y2 = y1 + line_h;
  cv::putText(
    img, line1, cv::Point(pad, y1), cv::FONT_HERSHEY_SIMPLEX, 0.68, kHudText, 2,
    cv::LINE_AA);
  cv::putText(
    img, line2, cv::Point(pad, y2), cv::FONT_HERSHEY_SIMPLEX, 0.68,
    auto_aim ? state_color(state) : cv::Scalar(0, 220, 255), 2, cv::LINE_AA);

  // 左下角按键提示
  draw_tag(
    img, "q / ESC: quit", cv::Point(10, img.rows - 42), kHudText, kPanelColor, 0.55, 1);
}
}  // namespace

void draw(
  cv::Mat & img, const std::list<auto_aim::Armor> & armors,
  const auto_aim::Armor * locked_armor, const std::list<auto_aim::Target> & targets,
  const io::Command & command, const Info & info,
  const std::vector<auto_aim::TrackInfo> & tracks)
{
  if (img.empty()) return;

  // 统计活动轨迹（tentative 不画，候选黄框已经能提示新目标）。
  std::vector<const auto_aim::TrackInfo *> active_tracks;
  const auto_aim::TrackInfo * selected_track = nullptr;
  for (const auto & track : tracks) {
    if (track.state == "tentative") continue;
    active_tracks.push_back(&track);
    if (track.selected) selected_track = &track;
  }
  const bool multi = active_tracks.size() > 1;
  const std::string selected_tag =
    multi && selected_track != nullptr
      ? tools::format("#{} {}", selected_track->id, track_class_label(*selected_track))
      : std::string();

  // 1) 先画候选装甲板（细黄框）；避免把锁定目标重复画一遍。
  for (const auto & armor : armors) {
    if (!armor.solved) continue;
    const bool is_locked =
      locked_armor != nullptr && cv::norm(armor.center - locked_armor->center) < 1.5f;
    if (is_locked) continue;
    tools::draw_points(img, armor.points, kCandidateColor, 1);
    cv::circle(img, armor.center, 3, kCandidateColor, cv::FILLED);
  }

  // 2) 3v3 其他被跟踪目标：蓝框 + TRACK #id/兵种/距离，方便和选中目标区分。
  for (const auto * track : active_tracks) {
    if (track->selected || track->armor.points.empty()) continue;
    const bool temp_lost = track->state == "temp_lost";
    const cv::Scalar color = temp_lost ? kTempLostColor : kOtherTrackColor;
    const cv::Rect box = armor_box(track->armor, 10);
    tools::draw_points(img, track->armor.points, color, 2);
    cv::rectangle(img, box, color, 2);
    const std::string label =
      temp_lost ? tools::format("TRACK #{} {} TEMP LOST", track->id, track_class_label(*track))
                : tools::format(
                    "TRACK #{} {}  {:.2f} m", track->id, track_class_label(*track),
                    track->distance());
    cv::Point anchor(box.x, box.y - 38);
    if (anchor.y < 100) anchor.y = box.y + box.height + 8;
    draw_tag(img, label, anchor, color, kPanelColor, 0.60, 1);
  }

  // 3) 锁定目标：粗框 + 标签；temp_lost 时保留最后位置并用橙色区分。
  if (locked_armor != nullptr && !targets.empty()) {
    const auto_aim::Target & target = targets.front();
    const bool temp_lost = info.tracker_state == "temp_lost" || !target.updated();
    const cv::Scalar color = temp_lost ? kTempLostColor : kLockedColor;
    const cv::Rect box = armor_box(*locked_armor, 12);

    if (!locked_armor->points.empty()) {
      tools::draw_points(img, locked_armor->points, color, 3);
    }
    cv::rectangle(img, box, color, 3);

    const std::string type = target.type() == auto_aim::ArmorType::big ? "BIG" : "SMALL";
    std::string head = temp_lost ? "TEMP LOST" : "LOCKED";
    if (multi && selected_track != nullptr) {
      head += tools::format(" #{} {}", selected_track->id, track_class_label(*selected_track));
    }
    const std::string label = temp_lost
                                ? tools::format("{}  {:.2f} m", head, target.distance())
                                : tools::format("{} {}  {:.2f} m", head, type, target.distance());
    // 标签默认在框上方；太靠上时放到框下方，避免被 HUD 遮住。
    cv::Point anchor(box.x, box.y - 44);
    if (anchor.y < 92) anchor.y = box.y + box.height + 10;
    draw_tag(img, label, anchor, color, kPanelColor, 0.72, 2);
  }

  // 4) 顶部 HUD；放在最后，保证压在任何框/标签之上。
  draw_hud(
    img, info, command, info.tracker_state, static_cast<int>(active_tracks.size()),
    selected_tag);
}

void draw(
  cv::Mat & img, const std::list<auto_aim::Armor> & armors,
  const auto_aim::Armor * locked_armor, const std::list<auto_aim::Target> & targets,
  const io::Command & command, const Info & info)
{
  static const std::vector<auto_aim::TrackInfo> no_tracks;
  draw(img, armors, locked_armor, targets, command, info, no_tracks);
}

bool show(cv::Mat & img, const std::string & window_name)
{
  if (img.empty()) return true;

  // 首次创建窗口时把 1440x1080 缩到约 1200x900，避免在 1080p 屏幕上超出桌面。
  static std::string initialized_name;
  if (initialized_name != window_name) {
    try {
      // WINDOW_GUI_NORMAL：关闭 Qt 工具栏，只保留纯画面窗口；可用鼠标拖拽缩放。
      cv::namedWindow(window_name, cv::WINDOW_NORMAL | cv::WINDOW_GUI_NORMAL);
      const double scale =
        std::min({1.0, 1280.0 / static_cast<double>(img.cols),
                  900.0 / static_cast<double>(img.rows)});
      cv::resizeWindow(
        window_name, std::max(1, static_cast<int>(img.cols * scale)),
        std::max(1, static_cast<int>(img.rows * scale)));
      initialized_name = window_name;
    } catch (const cv::Exception &) {
      return false;
    }
  }

  try {
    static bool moved = false;
    cv::imshow(window_name, img);
    if (!moved) {
      // 窗口已经映射后再移动，WSLg 的窗口管理器才会接受；尽量放到可见区域左上角。
      cv::moveWindow(window_name, 40, 40);
      moved = true;
    }
    const int key = cv::waitKey(1);
    if (key == 'q' || key == 'Q' || key == 27) return false;
    // 用户点窗口关闭按钮时 WND_PROP_VISIBLE 会变成 0；返回 -1 表示驱动不支持该属性。
    const double visible = cv::getWindowProperty(window_name, cv::WND_PROP_VISIBLE);
    if (visible == 0.0) return false;
  } catch (const cv::Exception &) {
    return false;
  }
  return true;
}
}  // namespace aim_view
