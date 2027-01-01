#include "src/aim_overlay.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "tools/format.hpp"
#include "tools/math_tools.hpp"

namespace aim_view::detail
{
using namespace auto_aim;

namespace
{
const cv::Scalar kPanel(15, 15, 15);
const cv::Scalar kText(240, 240, 240);
const cv::Scalar kMuted(170, 170, 170);
const cv::Scalar kCyan(255, 255, 0);
const cv::Scalar kPink(255, 120, 255);
const cv::Scalar kGold(0, 215, 255);
const cv::Scalar kRed(0, 0, 255);
const cv::Scalar kGreen(0, 230, 140);
const cv::Scalar kWhite(235, 235, 235);
const cv::Scalar kOrange(0, 165, 255);
const cv::Scalar kYellow(0, 220, 255);
const cv::Scalar kLavender(255, 190, 255);

std::string fmt_vec(const cv::Vec3d & v)
{
  return tools::format("({:.2f},{:.2f},{:.2f})", v[0], v[1], v[2]);
}

const char * fire_mode_label(int mode)
{
  switch (mode) {
    case 0: return "NO_FIRE";
    case 1: return "AUTO_FIRE";
    case 2: return "AUTO_AIM";
    default: return "--";
  }
}

const char * target_state_label(int state)
{
  switch (state) {
    case 0: return "NO_TARGET";
    case 1: return "CONVERGING";
    case 2: return "READY";
    default: return "--";
  }
}

bool intersects(const cv::Rect & a, const cv::Rect & b)
{
  return (a & b).area() > 0;
}

void draw_panel(cv::Mat & img, const cv::Rect & rect, double alpha = 0.72)
{
  if (img.empty()) return;
  const cv::Rect clipped = rect & cv::Rect(0, 0, img.cols, img.rows);
  if (clipped.width <= 0 || clipped.height <= 0) return;
  cv::Mat region = img(clipped);
  cv::Mat tint(region.size(), region.type(), kPanel);
  cv::addWeighted(region, 1.0 - alpha, tint, alpha, 0, region);
  cv::rectangle(img, clipped, cv::Scalar(70, 70, 70), 1);
}

void put_text(
  cv::Mat & img, const std::string & text, cv::Point org, const cv::Scalar & color,
  double scale = 0.46, int thickness = 1)
{
  cv::putText(
    img, text, org, cv::FONT_HERSHEY_SIMPLEX, scale, color, thickness, cv::LINE_AA);
}

// 画一块小标签；若与 HUD/右列/左下角提示冲突则返回 false。
bool draw_marker_tag(
  cv::Mat & img, const std::string & text, cv::Point anchor, const cv::Scalar & fg,
  const Layout & layout)
{
  int baseline = 0;
  const double scale = 0.54;
  const cv::Size size = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, scale, 1, &baseline);
  const int pad = 5;
  cv::Rect box(anchor.x, anchor.y, size.width + 2 * pad, size.height + baseline + 2 * pad);
  cv::Rect reserved_top(0, 0, img.cols, 136);
  const int right_bottom = layout.mini_plots ? (layout.legend_y + layout.legend_h)
                                              : (layout.fire_y + layout.fire_h);
  cv::Rect reserved_right(
    layout.x, layout.y, layout.w,
    layout.right_panel ? (right_bottom - layout.y) : 0);
  cv::Rect reserved_bottom_left(0, img.rows - 56, 180, 56);
  if (
    layout.right_panel && (intersects(box, reserved_top) || intersects(box, reserved_right) ||
                           intersects(box, reserved_bottom_left))) {
    return false;
  }
  if (!layout.right_panel && (intersects(box, reserved_top) || intersects(box, reserved_bottom_left))) {
    return false;
  }
  box.x = std::clamp(box.x, 0, std::max(0, img.cols - box.width));
  box.y = std::clamp(box.y, 0, std::max(0, img.rows - box.height));
  cv::rectangle(img, box, kPanel, cv::FILLED);
  put_text(
    img, text, cv::Point(box.x + pad, box.y + pad + size.height), fg, scale, 1);
  return true;
}

}  // namespace

Layout layout_for(cv::Size size)
{
  Layout l;
  l.right_panel = size.width >= 1100 && size.height >= 800;
  l.mini_plots = size.width >= 1300 && size.height >= 960;
  l.x = std::max(0, size.width - 480);
  l.y = 140;
  l.w = 464;
  if (l.mini_plots) {
    l.metrics_h = 200;
    l.mini_y = 350;
    l.mini_h = 170;
    l.mini_w = 224;
    l.side_x = l.x + 240;
    l.fire_y = 530;
    l.fire_h = 130;
    l.legend_y = 668;
    l.legend_h = 62;
  } else {
    l.metrics_h = 190;
    l.mini_y = 0;
    l.mini_h = 0;
    l.mini_w = 0;
    l.side_x = 0;
    l.fire_y = l.y + l.metrics_h + 10;
    l.fire_h = 140;
    l.legend_y = 0;
    l.legend_h = 0;
  }
  return l;
}

// ============================================================================
// 底层：目标未来轨迹 / 弹道弧 / 协方差椭圆
// ============================================================================
void draw_paths(cv::Mat & img, const DebugOverlay & overlay)
{
  if (img.empty() || overlay.aim == nullptr || overlay.projection == nullptr) return;
  const AimDebug & aim = *overlay.aim;
  const Projection & proj = *overlay.projection;
  const bool temp_lost = aim.target_updated == false || aim.status != AimStatus::Ok;
  const cv::Scalar path_color = temp_lost ? kOrange : kPink;

  if (!aim.target_path_world.empty()) {
    bool truncated = false;
    const auto segments = proj.project_polyline(aim.target_path_world, &truncated);
    for (const auto & seg : segments) {
      if (seg.size() < 2) continue;
      std::vector<cv::Point> pts;
      pts.reserve(seg.size());
      for (const auto & p : seg) {
        pts.emplace_back(static_cast<int>(std::lround(p.x)), static_cast<int>(std::lround(p.y)));
      }
      cv::polylines(img, pts, false, path_color, 2, cv::LINE_AA);
      for (std::size_t i = 0; i < seg.size(); i += 3) {
        cv::circle(img, pts[i], 3, path_color, cv::FILLED, cv::LINE_AA);
      }
    }
  }

  if (aim.status == AimStatus::Ok && !aim.ballistic_world.empty()) {
    bool truncated = false;
    const auto segments = proj.project_polyline(aim.ballistic_world, &truncated);
    for (const auto & seg : segments) {
      if (seg.size() < 2) continue;
      std::vector<cv::Point> pts;
      pts.reserve(seg.size());
      for (const auto & p : seg) {
        pts.emplace_back(static_cast<int>(std::lround(p.x)), static_cast<int>(std::lround(p.y)));
      }
      cv::polylines(img, pts, false, kGreen, 2, cv::LINE_AA);
    }
  }

  if (aim.status == AimStatus::Ok && aim.vehicle_mode == false) {
    // cv6：EKF 当前位置/命中点 2σ；vehicle 的协方差与旋转环由雷达与 mini-plot 展示。
    cv::RotatedRect ell;
    bool clamped = false;
    if (proj.project_covariance(aim.ekf_now_xyz, aim.cov_now, ell, &clamped)) {
      cv::ellipse(img, ell, kWhite, 2, cv::LINE_AA);
    }
    if (proj.project_covariance(aim.aim_point_world, aim.cov_aim, ell, &clamped)) {
      cv::ellipse(img, ell, kMuted, 1, cv::LINE_AA);
    }
  } else if (aim.status == AimStatus::Ok) {
    // vehicle：在图像上只画命中点 2σ，避免 4 个板椭圆过密；完整俯视在右列图。
    cv::RotatedRect ell;
    bool clamped = false;
    if (proj.project_covariance(aim.aim_point_world, aim.cov_aim, ell, &clamped)) {
      cv::ellipse(img, ell, kWhite, 2, cv::LINE_AA);
    }
  }
}

// ============================================================================
// 前景：EKF 当前点 / 速度 / 提前向量 / 命中点
// ============================================================================
void draw_markers(cv::Mat & img, const DebugOverlay & overlay, const Info & info)
{
  (void)info;
  if (img.empty() || overlay.aim == nullptr || overlay.projection == nullptr) return;
  const AimDebug & aim = *overlay.aim;
  if (aim.status == AimStatus::NoTarget || aim.status == AimStatus::TargetNotInitialized) {
    return;
  }
  const Projection & proj = *overlay.projection;
  const Layout layout = layout_for(img.size());
  const bool temp_lost = !aim.target_updated || aim.status != AimStatus::Ok;
  const cv::Scalar ekf_color = temp_lost ? kOrange : kCyan;
  const cv::Scalar lead_color = temp_lost ? kOrange : kGold;
  const cv::Scalar aim_color = temp_lost ? kOrange : kRed;

  const ProjectedPoint ekf = proj.project_world(aim.ekf_now_xyz);
  if (ekf.in_front && ekf.in_image) {
    const cv::Point c(static_cast<int>(std::lround(ekf.px.x)), static_cast<int>(std::lround(ekf.px.y)));
    cv::drawMarker(img, c, ekf_color, cv::MARKER_CROSS, 14, 2);
    cv::circle(img, c, 9, ekf_color, 2, cv::LINE_AA);
  }

  if (aim.lead_enabled && !temp_lost && ekf.in_front && ekf.in_image) {
    const cv::Vec3d tip_world = aim.ekf_now_xyz + aim.ekf_velocity * 0.2;
    const ProjectedPoint tip = proj.project_world(tip_world);
    if (tip.in_front && tip.in_image) {
      const cv::Point a(static_cast<int>(std::lround(ekf.px.x)), static_cast<int>(std::lround(ekf.px.y)));
      const cv::Point b(static_cast<int>(std::lround(tip.px.x)), static_cast<int>(std::lround(tip.px.y)));
      if (cv::norm(b - a) > 4.0) {
        cv::arrowedLine(img, a, b, kCyan, 2, cv::LINE_AA, 0, 0.25);
      }
    }
  }

  const bool has_solution = aim.status == AimStatus::Ok;
  const ProjectedPoint aim_px = proj.project_world(aim.aim_point_world);
  if (has_solution && ekf.in_front && ekf.in_image && aim_px.in_front && aim_px.in_image) {
    const cv::Point a(static_cast<int>(std::lround(ekf.px.x)), static_cast<int>(std::lround(ekf.px.y)));
    const cv::Point b(
      static_cast<int>(std::lround(aim_px.px.x)), static_cast<int>(std::lround(aim_px.px.y)));
    if (cv::norm(b - a) > 3.0) {
      cv::arrowedLine(img, a, b, lead_color, 3, cv::LINE_AA, 0, 0.22);
    }
  }

  if (has_solution && aim_px.in_front && aim_px.in_image) {
    const cv::Point c(
      static_cast<int>(std::lround(aim_px.px.x)), static_cast<int>(std::lround(aim_px.px.y)));
    cv::circle(img, c, 11, aim_color, 2, cv::LINE_AA);
    cv::drawMarker(img, c, aim_color, cv::MARKER_CROSS, 16, 2);
    const std::string label = tools::format(
      "AIM t={:.0f}ms{}", aim.lead_time_s * 1000.0, aim.lead_clamped ? " CLAMP" : "");
    draw_marker_tag(img, label, cv::Point(c.x + 14, c.y + 16), aim_color, layout);
  }
}

// ============================================================================
// 右列面板
// ============================================================================
namespace
{
void draw_metrics(
  cv::Mat & img, const cv::Rect & rect, const DebugOverlay & overlay, const AimDebug * aim)
{
  draw_panel(img, rect, 0.74);
  const int x = rect.x + 10;
  int y = rect.y + 19;
  const double scale = 0.44;
  const int lh = 19;

  const auto line = [&](const std::string & text, const cv::Scalar & color = kText) {
    put_text(img, text, cv::Point(x, y), color, scale, 1);
    y += lh;
  };

  if (aim == nullptr || aim->status == AimStatus::NoTarget) {
    line("EKF PREDICTION", kYellow);
    line("EKF: NO TARGET", kMuted);
    if (overlay.fire != nullptr) {
      line(tools::format("FIRE: {} [{}]", overlay.fire->fire ? "ON" : "OFF",
                         fire_reason_name(overlay.fire->reason)),
           overlay.fire->fire ? kGreen : kMuted);
    }
    return;
  }

  const bool vehicle = aim->vehicle_mode;
  line(
    tools::format(
      "EKF PREDICTION  {}  track=#{}  upd={}", vehicle ? "11D" : "6D", aim->track_id,
      aim->target_updated ? "ON" : "OFF"),
    kYellow);
  line(
    tools::format(
      "EKF p={} |v|={:.2f}m/s age={:.0f}ms", fmt_vec(aim->ekf_now_xyz),
      cv::norm(aim->ekf_velocity), aim->target_age_s * 1000.0),
    kCyan);
  line(tools::format("    v={} m/s", fmt_vec(aim->ekf_velocity)), kCyan);
  if (vehicle) {
    line(
      tools::format(
        "VEH c={} w={:+.2f} r={:.3f} nis={:.1f}", fmt_vec(aim->vehicle_center),
        aim->vehicle_yaw_rate, aim->vehicle_radius, aim->last_nis),
      kCyan);
  } else {
    line(tools::format("AIM plate {}/{}  dist={:.2f}m", aim->aim_plate + 1, aim->armor_num,
                       aim->target_distance_m),
         kMuted);
  }
  if (aim->status == AimStatus::Ok) {
    line(
      tools::format(
        "PRED t={:.0f}ms aim={} lead={:.2f}m{}", aim->lead_time_s * 1000.0,
        fmt_vec(aim->aim_point_world), aim->lead_clamped_m, aim->lead_clamped ? " CLAMP" : ""),
      kPink);
    line(
      tools::format(
        "LEAD raw={:.2f} max={:.2f} fly={:.0f}ms delay={:.0f}ms", aim->lead_raw_m,
        aim->max_lead_m, aim->fly_time_s * 1000.0, aim->aim_delay_s * 1000.0),
      kGold);
    line(
      tools::format(
        "BALL v0={:.1f} k={:.3f} pitch={:.2f}deg", aim->bullet_speed_mps,
        aim->air_resistance_k, tools::rad2deg(aim->launch_pitch_rad)),
      kGreen);
    line(
      tools::format(
        "CMD yaw={:.2f} pitch={:.2f}deg err=({:.2f},{:.2f}) tol={:.1f}deg",
        tools::rad2deg(aim->command_yaw_rad), tools::rad2deg(aim->command_pitch_rad),
        tools::rad2deg(aim->yaw_error_rad), tools::rad2deg(aim->pitch_error_rad),
        tools::rad2deg(aim->tolerance_rad)),
      (std::abs(aim->yaw_error_rad) < aim->tolerance_rad &&
       std::abs(aim->pitch_error_rad) < aim->tolerance_rad)
        ? kText
        : kOrange);
  } else {
    line("PRED: NO SOLUTION (trajectory unsolvable)", kOrange);
    line(tools::format("BALL v0={:.1f} k={:.3f}", aim->bullet_speed_mps, aim->air_resistance_k),
         kMuted);
  }
  line(
    tools::format(
      "COV sigma={:.3f}m  lead_enabled={}  temp_lead={}",
      std::sqrt(std::max(0.0, aim->cov_now(0, 0) + aim->cov_now(1, 1) + aim->cov_now(2, 2))),
      aim->lead_enabled ? 1 : 0, aim->temp_lost_lead ? 1 : 0),
    kMuted);
}

// 世界俯视图：x 前朝上、y 左朝左（与现有 VEH 雷达一致）。
void draw_topdown(cv::Mat & img, const cv::Rect & rect, const AimDebug * aim)
{
  draw_panel(img, rect, 0.72);
  put_text(img, "TOP x-y (m)", cv::Point(rect.x + 8, rect.y + 16), kText, 0.42, 1);
  if (aim == nullptr || aim->status == AimStatus::NoTarget) {
    put_text(img, "NO DATA", cv::Point(rect.x + 8, rect.y + 36), kMuted, 0.42, 1);
    return;
  }
  double range = 1.0;
  const auto consider = [&](const cv::Vec3d & p) {
    range = std::max(range, std::max(std::abs(p[0]), std::abs(p[1])) + 0.5);
  };
  consider(aim->ekf_now_xyz);
  consider(aim->aim_point_world);
  for (const auto & p : aim->target_path_world) consider(p);
  if (aim->vehicle_mode) consider(aim->vehicle_center);
  range = std::min(range, 12.0);
  const int title_h = 22;
  const int plot_x = rect.x + 8;
  const int plot_y = rect.y + title_h;
  const int plot_w = rect.width - 16;
  const int plot_h = rect.height - title_h - 6;
  const cv::Point origin(plot_x + plot_w / 2, plot_y + plot_h - 8);
  const double sx = (plot_w * 0.5 - 10.0) / range;
  const double sy = (plot_h - 16.0) / range;
  const auto to_map = [&](const cv::Vec3d & p) {
    return cv::Point(
      origin.x - static_cast<int>(std::lround(p[1] * sx)),
      origin.y - static_cast<int>(std::lround(p[0] * sy)));
  };

  cv::line(img, cv::Point(plot_x, origin.y), cv::Point(plot_x + plot_w - 1, origin.y),
           cv::Scalar(60, 60, 60), 1, cv::LINE_AA);
  cv::line(img, cv::Point(origin.x, plot_y), cv::Point(origin.x, plot_y + plot_h - 1),
           cv::Scalar(60, 60, 60), 1, cv::LINE_AA);
  cv::drawMarker(img, origin, kMuted, cv::MARKER_CROSS, 8, 1);
  put_text(img, "x", cv::Point(origin.x + 4, plot_y + 10), kMuted, 0.36, 1);
  put_text(img, "y", cv::Point(plot_x + 2, origin.y - 4), kMuted, 0.36, 1);

  if (aim->vehicle_mode) {
    const cv::Point c = to_map(aim->vehicle_center);
    const int rpx = std::max(2, static_cast<int>(std::lround(aim->vehicle_radius * sx)));
    cv::circle(img, c, rpx, cv::Scalar(120, 180, 120), 1, cv::LINE_AA);
    cv::drawMarker(img, c, cv::Scalar(160, 160, 160), cv::MARKER_CROSS, 6, 1);
    const int n = std::max(2, aim->armor_num);
    for (int k = 0; k < n; ++k) {
      const double theta = aim->vehicle_yaw + 2.0 * CV_PI * k / n;
      const double r = aim->vehicle_radius +
                       ((k % 2) ? aim->vehicle_secondary_radius : 0.0);
      const double z = aim->vehicle_center[2] + ((k % 2) ? aim->vehicle_height_offset : 0.0);
      const cv::Vec3d p(
        aim->vehicle_center[0] + r * std::cos(theta),
        aim->vehicle_center[1] + r * std::sin(theta), z);
      cv::circle(img, to_map(p), k == aim->aim_plate ? 5 : 3,
                 k == aim->aim_plate ? kRed : kCyan,
                 k == aim->aim_plate ? cv::FILLED : 1, cv::LINE_AA);
    }
  }

  if (!aim->target_path_world.empty()) {
    std::vector<cv::Point> pts;
    pts.reserve(aim->target_path_world.size());
    for (const auto & p : aim->target_path_world) pts.push_back(to_map(p));
    cv::polylines(img, pts, false, aim->target_updated ? kPink : kOrange, 2, cv::LINE_AA);
  }
  const cv::Point ekf_pt = to_map(aim->ekf_now_xyz);
  cv::drawMarker(img, ekf_pt, kCyan, cv::MARKER_CROSS, 9, 2);
  if (aim->status == AimStatus::Ok) {
    const cv::Point aim_pt = to_map(aim->aim_point_world);
    cv::arrowedLine(img, ekf_pt, aim_pt, kGold, 2, cv::LINE_AA, 0, 0.22);
    cv::circle(img, aim_pt, 5, kRed, 2, cv::LINE_AA);
    cv::drawMarker(img, aim_pt, kRed, cv::MARKER_CROSS, 10, 2);
    // 俯视 2σ（XY 平面）
    cv::RotatedRect ell;
    const double a = aim->cov_now(1, 1) * sx * sx;
    const double b = aim->cov_now(0, 1) * sy * sx;
    const double c = aim->cov_now(0, 0) * sy * sy;
    const double trace = a + c;
    const double det = a * c - b * b;
    const double disc = std::sqrt(std::max(0.0, trace * trace * 0.25 - det));
    const double l1 = trace * 0.5 + disc;
    const double l2 = trace * 0.5 - disc;
    if (std::isfinite(l1) && std::isfinite(l2) && l1 >= 0.0 && l2 >= 0.0) {
      const double h1 = std::min(2.0 * std::sqrt(l1), 80.0);
      const double h2 = std::min(2.0 * std::sqrt(l2), 80.0);
      cv::ellipse(
        img, cv::RotatedRect(ekf_pt,
                             cv::Size2f(static_cast<float>(2.0 * h1), static_cast<float>(2.0 * h2)),
                             static_cast<float>(0.5 * std::atan2(2.0 * b, a - c) * 180.0 / CV_PI)),
        kWhite, 1, cv::LINE_AA);
    }
  }
}

// 侧视 d-z：水平距离–高度，显示弹道弧与目标预测点。
void draw_side(cv::Mat & img, const cv::Rect & rect, const AimDebug * aim)
{
  draw_panel(img, rect, 0.72);
  put_text(img, "SIDE d-z (m)", cv::Point(rect.x + 8, rect.y + 16), kText, 0.42, 1);
  if (aim == nullptr || aim->status == AimStatus::NoTarget) {
    put_text(img, "NO DATA", cv::Point(rect.x + 8, rect.y + 36), kMuted, 0.42, 1);
    return;
  }
  double dmax = 1.0;
  double zmin = 0.0;
  double zmax = 0.4;
  const auto consider = [&](const cv::Vec3d & p) {
    const double d = std::hypot(p[0], p[1]);
    dmax = std::max(dmax, d + 0.3);
    zmin = std::min(zmin, p[2] - 0.1);
    zmax = std::max(zmax, p[2] + 0.1);
  };
  consider(aim->ekf_now_xyz);
  consider(aim->aim_point_world);
  for (const auto & p : aim->target_path_world) consider(p);
  for (const auto & s : aim->ballistic_world) {
    dmax = std::max(dmax, s[0] + 0.2);
    zmin = std::min(zmin, s[2] - 0.05);
    zmax = std::max(zmax, s[2] + 0.05);
  }
  dmax = std::min(dmax, 12.0);
  zmin = std::max(zmin, -1.0);
  zmax = std::min(zmax, 3.0);
  if (zmax - zmin < 0.3) zmax = zmin + 0.3;

  const int title_h = 22;
  const int plot_x = rect.x + 10;
  const int plot_y = rect.y + title_h;
  const int plot_w = rect.width - 20;
  const int plot_h = rect.height - title_h - 8;
  const auto to_map = [&](const cv::Vec3d & p) {
    const double d = std::hypot(p[0], p[1]);
    return cv::Point(
      plot_x + static_cast<int>(std::lround(std::clamp(d / dmax, 0.0, 1.0) * (plot_w - 1))),
      plot_y + plot_h - 1 -
        static_cast<int>(std::lround(std::clamp((p[2] - zmin) / (zmax - zmin), 0.0, 1.0) *
                                     (plot_h - 1))));
  };
  const auto to_map_dz = [&](double d, double z) {
    return cv::Point(
      plot_x + static_cast<int>(std::lround(std::clamp(d / dmax, 0.0, 1.0) * (plot_w - 1))),
      plot_y + plot_h - 1 -
        static_cast<int>(std::lround(std::clamp((z - zmin) / (zmax - zmin), 0.0, 1.0) *
                                     (plot_h - 1))));
  };

  cv::line(img, cv::Point(plot_x, to_map_dz(0.0, 0.0).y),
           cv::Point(plot_x + plot_w - 1, to_map_dz(0.0, 0.0).y), cv::Scalar(60, 60, 60), 1,
           cv::LINE_AA);
  if (!aim->ballistic_world.empty()) {
    std::vector<cv::Point> pts;
    pts.reserve(aim->ballistic_world.size());
    for (const auto & p : aim->ballistic_world) pts.push_back(to_map(p));
    if (pts.size() >= 2) cv::polylines(img, pts, false, kGreen, 2, cv::LINE_AA);
  }
  if (!aim->target_path_world.empty()) {
    std::vector<cv::Point> pts;
    pts.reserve(aim->target_path_world.size());
    for (const auto & p : aim->target_path_world) pts.push_back(to_map(p));
    cv::polylines(img, pts, false, aim->target_updated ? kPink : kOrange, 2, cv::LINE_AA);
  }
  cv::drawMarker(img, to_map(aim->ekf_now_xyz), kCyan, cv::MARKER_CROSS, 8, 2);
  if (aim->status == AimStatus::Ok) {
    const cv::Point hit = to_map(aim->aim_point_world);
    cv::circle(img, hit, 5, kRed, 2, cv::LINE_AA);
    cv::drawMarker(img, hit, kRed, cv::MARKER_CROSS, 9, 2);
  }
  put_text(img, "d", cv::Point(plot_x + plot_w - 10, plot_y + plot_h - 3), kMuted, 0.36, 1);
  put_text(img, "z", cv::Point(plot_x + 2, plot_y + 10), kMuted, 0.36, 1);
}

void draw_fire_panel(
  cv::Mat & img, const cv::Rect & rect, const DebugOverlay & overlay, const AimDebug * aim)
{
  draw_panel(img, rect, 0.76);
  int y = rect.y + 19;
  const int lh = 19;
  const int x = rect.x + 10;
  const double scale = 0.44;
  const auto line = [&](const std::string & text, const cv::Scalar & color = kText) {
    put_text(img, text, cv::Point(x, y), color, scale, 1);
    y += lh;
  };

  const FireStatus * fire = overlay.fire;
  if (fire != nullptr) {
    const std::string dec = fire->fire
                              ? tools::format("DECISION: ON [{}]  held={:.0f}ms",
                                              fire_reason_name(fire->reason), fire->held_ms)
                              : tools::format("DECISION: OFF [{}]",
                                              fire_reason_name(fire->reason));
    line(dec, fire->fire ? kGreen : kMuted);
    line(
      tools::format(
        "GATES req={} elig={} auto={} err=({:.1f},{:.1f})deg",
        (aim != nullptr && aim->fire_request) ? 1 : 0, fire->eligible ? 1 : 0,
        fire->auto_fire ? 1 : 0, fire->yaw_error_deg, fire->pitch_error_deg),
      kMuted);
  } else {
    line("DECISION: -- (no FireStatus)", kMuted);
    line("GATES --", kMuted);
  }

  const std::string send_text =
    overlay.manual_mode
      ? std::string("TX: STOPPED (manual/IDLE; upper sends nothing)")
      : overlay.tx_enabled
          ? tools::format("TX: send=ON age={:.0f}ms mode={} target={}", overlay.tx_age_ms,
                          fire_mode_label(overlay.tx_fire_mode),
                          target_state_label(overlay.tx_target_state))
          : std::string("TX: send=OFF (read-only preview / no frames)");
  line(send_text, overlay.tx_enabled ? kCyan : kOrange);
  line(
    tools::format(
      "TX: hz={:.0f} keep_friction={} hb={}{}", overlay.tx_hz,
      overlay.fire != nullptr ? (overlay.fire->keep_friction ? "ON" : "OFF") : "--",
      overlay.heartbeat_enabled ? "ON" : "OFF", overlay.heartbeat_active ? "(ACTIVE)" : ""),
    kMuted);
  if (overlay.manual_mode) {
    // 手动模式：下位机不接收上位机控制；VRA 右区可直接连发，SWB 上拨不是停火！
    line("LOWER: MANUAL - VRA/SWD controls fire!", kRed);
    line("!! VRA RIGHT=BURST; VRA LEFT/SWA UP; SWB!=stop !!", kRed);
  } else if (overlay.safe_tracking) {
    line("LOWER: SAFE TRACKING (NO_FIRE): friction=OFF feed=STOP", kGreen);
    line("     gimbal tracks; NO_FIRE only (no AUTO_AIM/AUTO_FIRE)", kGreen);
  } else {
    std::string lower;
    if (!overlay.tx_enabled) {
      lower = "LOWER: TX STOPPED (no frames; watchdog stops feed)";
    } else {
      lower = "LOWER: no feedback (n/a); expected ";
      if (!overlay.live_fire_armed) {
        lower += "AUTO_FIRE BLOCKED (no --allow-fire); ";
      }
      if (overlay.tx_fire_mode == 1) {
        lower += "friction=ON feed=ON";
      } else if (overlay.tx_fire_mode == 2) {
        lower += "friction=ON feed=STOP";
      } else {
        lower += "friction=OFF feed=STOP";
      }
    }
    line(lower, overlay.tx_enabled ? kMuted : kOrange);
  }
  if (!overlay.manual_mode && aim != nullptr && aim->status == AimStatus::Ok) {
    line(
      tools::format(
        "LEAD raw={:.2f} -> {:.2f}m{}  fire_req={}", aim->lead_raw_m, aim->lead_clamped_m,
        aim->lead_clamped ? " CLAMP" : "", aim->fire_request ? 1 : 0),
      kGold);
  }
}

void draw_legend(cv::Mat & img, const cv::Rect & rect)
{
  draw_panel(img, rect, 0.72);
  put_text(
    img, "CYAN EKF/VEL  PINK FUTURE  GOLD LEAD  RED AIM  GREEN BALLISTIC",
    cv::Point(rect.x + 8, rect.y + 18), kText, 0.40, 1);
  put_text(
    img, "WHITE 2sigma  ORANGE TEMP_LOST/CLAMP  GRAY aim 2sigma",
    cv::Point(rect.x + 8, rect.y + 37), kMuted, 0.40, 1);
  put_text(
    img, "LAVENDER THIN = VEHICLE BOX (M2 11D projection)",
    cv::Point(rect.x + 8, rect.y + 55), kLavender, 0.38, 1);
}
}  // namespace

void draw_panels(cv::Mat & img, const DebugOverlay & overlay, const Info & info)
{
  (void)info;
  if (img.empty()) return;
  const Layout layout = layout_for(img.size());
  if (!layout.right_panel) return;

  const cv::Rect metrics_rect(layout.x, layout.y, layout.w, layout.metrics_h);
  draw_metrics(img, metrics_rect, overlay, overlay.aim);

  if (layout.mini_plots) {
    const cv::Rect top_rect(layout.x, layout.mini_y, layout.mini_w, layout.mini_h);
    const cv::Rect side_rect(layout.side_x, layout.mini_y, layout.mini_w, layout.mini_h);
    draw_topdown(img, top_rect, overlay.aim);
    draw_side(img, side_rect, overlay.aim);
    draw_fire_panel(img, cv::Rect(layout.x, layout.fire_y, layout.w, layout.fire_h), overlay,
                    overlay.aim);
    draw_legend(img, cv::Rect(layout.x, layout.legend_y, layout.w, layout.legend_h));
  } else {
    draw_fire_panel(img, cv::Rect(layout.x, layout.fire_y, layout.w, layout.fire_h), overlay,
                    overlay.aim);
  }
}
}  // namespace aim_view::detail
