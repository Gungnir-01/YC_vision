#include "src/aim_view.hpp"
#include "src/aim_overlay.hpp"

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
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
const cv::Scalar kVehicleBoxColor(255, 200, 255); // 11D 整车细框：淡紫（选中/活动）
const cv::Scalar kVehicleBoxDim(150, 120, 150);   // 11D 整车细框：暗紫（其余目标）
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

// M2 整车细框：投影 11D 整车状态的环/车体采样点 → 像素外接框；只读可视化。
// 车体余量：环半径外扩 0.12 m、高度 ±0.20 m，保证框住整车而不只框住灯条。
bool project_vehicle_box(
  const auto_aim::TrackInfo & track, const auto_aim::Projection & projection, cv::Rect & box_out)
{
  if (!track.vehicle || track.armor_centers.empty()) return false;
  const double radius = std::max(0.08, track.vehicle_radius > 0.05 ? track.vehicle_radius : 0.18);
  constexpr double kMarginXY = 0.06;  // 车体半宽相对旋转环半径的余量（m）
  constexpr double kHalfHeight = 0.17; // 车体半高（m）；覆盖底盘到装甲板上沿
  constexpr int kRingSamples = 16;
  constexpr int kPixelMargin = 4;

  const cv::Vec3d center = track.vehicle_center;
  const double ring_r = radius + kMarginXY;
  double min_x = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  double min_y = std::numeric_limits<double>::infinity();
  double max_y = -std::numeric_limits<double>::infinity();
  int valid = 0;

  const auto add_point = [&](const cv::Vec3d & w) {
    const auto p = projection.project_world(w);
    if (!p.in_front || !std::isfinite(p.px.x) || !std::isfinite(p.px.y)) return;
    min_x = std::min(min_x, static_cast<double>(p.px.x));
    max_x = std::max(max_x, static_cast<double>(p.px.x));
    min_y = std::min(min_y, static_cast<double>(p.px.y));
    max_y = std::max(max_y, static_cast<double>(p.px.y));
    ++valid;
  };

  // 环的上下两圈：上沿/下沿都投影，避免只投影板中心导致框偏矮。
  for (double z : {center[2] - kHalfHeight, center[2] + kHalfHeight}) {
    for (int k = 0; k < kRingSamples; ++k) {
      const double theta = 2.0 * CV_PI * static_cast<double>(k) / kRingSamples;
      add_point(
        cv::Vec3d(center[0] + ring_r * std::cos(theta),
                  center[1] + ring_r * std::sin(theta), z));
    }
  }
  // 预测板中心也纳入，防止 vehicle_radius 在异常/初始化阶段偏小。
  for (const auto & p : track.armor_centers) add_point(p);
  if (valid < 4) return false;

  const cv::Size size = projection.image_size();
  if (size.width <= 0 || size.height <= 0) return false;
  const int x1 = std::clamp(
    static_cast<int>(std::floor(min_x)) - kPixelMargin, 0, std::max(0, size.width - 1));
  const int y1 = std::clamp(
    static_cast<int>(std::floor(min_y)) - kPixelMargin, 0, std::max(0, size.height - 1));
  const int x2 = std::clamp(
    static_cast<int>(std::ceil(max_x)) + kPixelMargin, 0, std::max(0, size.width - 1));
  const int y2 = std::clamp(
    static_cast<int>(std::ceil(max_y)) + kPixelMargin, 0, std::max(0, size.height - 1));
  if (x2 - x1 < 6 || y2 - y1 < 6) return false;
  box_out = cv::Rect(x1, y1, x2 - x1, y2 - y1);
  return true;
}

void draw_vehicle_boxes(
  cv::Mat & img, const std::vector<const auto_aim::TrackInfo *> & tracks,
  const auto_aim::TrackInfo * selected_track, const auto_aim::Projection & projection)
{
  for (const auto * track : tracks) {
    if (track == nullptr || !track->vehicle) continue;
    cv::Rect box;
    if (!project_vehicle_box(*track, projection, box)) continue;
    const bool is_selected = track == selected_track;
    const bool temp_lost = track->state == "temp_lost";
    const cv::Scalar color =
      is_selected ? (temp_lost ? kTempLostColor : kVehicleBoxColor) : kVehicleBoxDim;
    // 细框：1 px；不填充、不遮挡检测/锁定框。
    cv::rectangle(img, box, color, 1, cv::LINE_AA);

    const std::string label = temp_lost
                                ? tools::format("VEH #{} LOST", track->id)
                                : tools::format("VEH #{}", track->id);
    cv::Point anchor(box.x, box.y - 24);
    if (anchor.y < 100) anchor.y = box.y + 5;
    if (img.cols >= 1100 && anchor.x + 96 > img.cols - 480) {
      anchor.x = std::max(0, img.cols - 480 - 100);
    }
    draw_tag(img, label, anchor, color, kPanelColor, 0.48, 1);
  }
}

void draw_vehicle_radar(
  cv::Mat & img, const std::vector<const auto_aim::TrackInfo *> & active_tracks,
  const auto_aim::TrackInfo * selected_track)
{
  bool any_vehicle = false;
  for (const auto * track : active_tracks) {
    if (track->vehicle && !track->armor_centers.empty()) {
      any_vehicle = true;
      break;
    }
  }
  if (!any_vehicle || img.empty()) return;

  const int size = std::min(320, std::min(img.cols, img.rows) / 2);
  const int pad = 16;
  const cv::Rect rect(img.cols - size - pad, img.rows - size - pad, size, size);
  if (rect.x < 0 || rect.y < 0) return;
  cv::Mat panel = img(rect);
  cv::Mat tint(panel.size(), panel.type(), kPanelColor);
  cv::addWeighted(panel, 0.3, tint, 0.7, 0, panel);
  cv::rectangle(img, rect, cv::Scalar(70, 70, 70), 1);

  double range = 2.5;
  for (const auto * track : active_tracks) {
    if (!track->vehicle) continue;
    range = std::max(range, cv::norm(track->vehicle_center) + track->vehicle_radius + 0.5);
  }
  const double scale = (size * 0.5 - 18.0) / range;
  const cv::Point origin(rect.x + size / 2, rect.y + size / 2);
  const auto to_map = [&](double wx, double wy) {
    // 俯视图：世界 +x（前方）朝上，+y（左）朝左；与画面左右直观一致。
    return cv::Point(
      origin.x - static_cast<int>(std::lround(wy * scale)),
      origin.y - static_cast<int>(std::lround(wx * scale)));
  };

  cv::drawMarker(img, origin, cv::Scalar(180, 180, 180), cv::MARKER_CROSS, 10, 1);
  cv::putText(
    img, "TOP VIEW  x:up  y:left", cv::Point(rect.x + 8, rect.y + 18),
    cv::FONT_HERSHEY_SIMPLEX, 0.42, kHudText, 1, cv::LINE_AA);

  for (const auto * track : active_tracks) {
    if (!track->vehicle || track->armor_centers.empty()) continue;
    const bool is_selected = track == selected_track;
    const cv::Scalar color =
      is_selected ? kLockedColor
                  : (track->state == "temp_lost" ? kTempLostColor : kOtherTrackColor);
    const cv::Point center = to_map(track->vehicle_center[0], track->vehicle_center[1]);
    const int radius_px = std::max(2, static_cast<int>(std::lround(track->vehicle_radius * scale)));
    if (is_selected) {
      cv::circle(img, center, radius_px, color, 2, cv::LINE_AA);
    } else {
      cv::circle(img, center, radius_px, color, 1, cv::LINE_AA);
    }
    cv::drawMarker(img, center, color, cv::MARKER_CROSS, 7, 1);
    cv::line(img, origin, center, cv::Scalar(80, 80, 80), 1, cv::LINE_AA);
    cv::putText(
      img, tools::format("#{}", track->id), center + cv::Point(6, -6),
      cv::FONT_HERSHEY_SIMPLEX, 0.42, color, 1, cv::LINE_AA);

    for (int k = 0; k < static_cast<int>(track->armor_centers.size()); ++k) {
      const auto & p = track->armor_centers[static_cast<std::size_t>(k)];
      const cv::Point q = to_map(p[0], p[1]);
      const bool selected_plate = is_selected && k == track->selected_armor;
      cv::circle(
        img, q, selected_plate ? 5 : 3,
        selected_plate ? kLockedColor : (is_selected ? kOtherTrackColor : color),
        selected_plate ? cv::FILLED : 1, cv::LINE_AA);
      if (is_selected) {
        cv::putText(
          img, tools::format("{}", k), q + cv::Point(5, 4), cv::FONT_HERSHEY_SIMPLEX, 0.36,
          selected_plate ? kLockedColor : kHudText, 1, cv::LINE_AA);
      }
    }
    if (is_selected) {
      const auto & sp = track->armor_centers[static_cast<std::size_t>(
        std::clamp(track->selected_armor, 0, static_cast<int>(track->armor_centers.size()) - 1))];
      cv::line(
        img, center, to_map(sp[0], sp[1]), cv::Scalar(120, 120, 120), 1, cv::LINE_AA);
    }
  }
}

void draw_hud(
  cv::Mat & img, const Info & info, const io::Command & command, const std::string & state,
  int tracks_count, const std::string & selected_tag, const std::string & vehicle_line)
{
  const int pad = 16;
  const int line_h = 34;
  const bool has_vehicle_line = !vehicle_line.empty();
  const int panel_h = std::min(img.rows, pad * 2 + line_h * (has_vehicle_line ? 3 : 2));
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
  std::string line2 =
    auto_aim
      ? tools::format(
          "TARGET: {}  |  dist: {:.2f} m  |  yaw: {:.1f} deg  pitch: {:.1f} deg  |  fire: {}",
          target_text, info.distance_m, tools::rad2deg(command.yaw),
          tools::rad2deg(command.pitch), command.fire ? "ON" : "OFF")
      : "!! MANUAL/IDLE: VRA RIGHT = BURST FIRE; keep VRA LEFT / SWA UP; SWB != stop !!";
  if (auto_aim && !info.fire_mode.empty()) line2 += tools::format(" [{}]", info.fire_mode);
  if (auto_aim && !info.send_enabled) line2 += "  send: OFF";

  const int y1 = pad + 22;
  const int y2 = y1 + line_h;
  cv::putText(
    img, line1, cv::Point(pad, y1), cv::FONT_HERSHEY_SIMPLEX, 0.68, kHudText, 2,
    cv::LINE_AA);
  cv::putText(
    img, line2, cv::Point(pad, y2), cv::FONT_HERSHEY_SIMPLEX, 0.68,
    auto_aim ? state_color(state) : cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
  if (has_vehicle_line) {
    cv::putText(
      img, vehicle_line, cv::Point(pad, y2 + line_h), cv::FONT_HERSHEY_SIMPLEX, 0.58,
      cv::Scalar(200, 230, 255), 1, cv::LINE_AA);
  }

  // 左下角按键提示
  draw_tag(
    img, "q / ESC: quit", cv::Point(10, img.rows - 42), kHudText, kPanelColor, 0.55, 1);
}
}  // namespace

bool vehicle_box_px(
  const auto_aim::TrackInfo & track, const auto_aim::Projection & projection,
  cv::Rect & box_out)
{
  return project_vehicle_box(track, projection, box_out);
}

void draw(
  cv::Mat & img, const std::list<auto_aim::Armor> & armors,
  const auto_aim::Armor * locked_armor, const std::list<auto_aim::Target> & targets,
  const io::Command & command, const Info & info,
  const std::vector<auto_aim::TrackInfo> & tracks, const DebugOverlay * overlay)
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
  std::string vehicle_line;
  if (selected_track != nullptr && selected_track->vehicle &&
      selected_track->target.initialized()) {
    vehicle_line = tools::format(
      "VEH #{}: c=({:.2f},{:.2f},{:.2f})  a={:.1f} deg  w={:+.2f} rad/s  r={:.3f} m  "
      "plate {}/{}  nis={:.1f}",
      selected_track->id, selected_track->vehicle_center[0], selected_track->vehicle_center[1],
      selected_track->vehicle_center[2], tools::rad2deg(selected_track->vehicle_yaw),
      selected_track->vehicle_yaw_rate, selected_track->vehicle_radius,
      selected_track->selected_armor + 1, selected_track->armor_count,
      selected_track->target.last_nis());
  }

  // 0) EKF 提前量/未来轨迹/弹道底层；画在检测框与锁定框之下。
  if (overlay != nullptr) detail::draw_paths(img, *overlay);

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
    if (overlay != nullptr && img.cols >= 1100) {
      int baseline = 0;
      const auto size =
        cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.72, 2, &baseline);
      const int right_x = std::max(0, img.cols - 480);
      if (anchor.x + size.width + 20 > right_x) {
        anchor.x = std::max(0, right_x - size.width - 24);
      }
    }
    draw_tag(img, label, anchor, color, kPanelColor, 0.72, 2);
  }

  // 3.5) M2 整车细框：用 11D 轨迹状态 + Projection 投影整车环/车体（淡紫细线）。
  // 仅可视化；M1 灯条聚类不在此路径。tentative 不画，temp_lost 保留最后状态。
  if (overlay != nullptr && overlay->projection != nullptr) {
    draw_vehicle_boxes(img, active_tracks, selected_track, *overlay->projection);
  }

  // 4) 俯视雷达：显示整车中心/轨迹环/预测装甲板/选中板（不依赖相机投影）。
  draw_vehicle_radar(img, active_tracks, selected_track);

  // 4.5) EKF 当前点/速度/提前向量/命中点前景标记（在框和雷达之上、HUD 之下）。
  if (overlay != nullptr) detail::draw_markers(img, *overlay, info);

  // 5) 顶部 HUD；放在最后，保证压在任何框/标签之上。
  draw_hud(
    img, info, command, info.tracker_state, static_cast<int>(active_tracks.size()),
    selected_tag, vehicle_line);

  // 6) 右侧 EKF/提前弹道/开火/链路面板与 mini-plot（最上层；位于雷达上方）。
  if (overlay != nullptr) detail::draw_panels(img, *overlay, info);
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
