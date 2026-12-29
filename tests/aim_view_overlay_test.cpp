// tests/aim_view_overlay_test.cpp — 无头验证 EKF/弹道/开火叠加层与右列布局（不依赖显示器）
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <list>
#include <string>
#include <vector>

#include "io/command.hpp"
#include "src/aim_view.hpp"
#include "tasks/auto_aim/aim_debug.hpp"
#include "tasks/auto_aim/fire_controller.hpp"
#include "tasks/auto_aim/projection.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/transform.hpp"
#include "tools/math_tools.hpp"

namespace
{
int failures = 0;
int checks = 0;

#define CHECK(condition)                                                       \
  do {                                                                         \
    ++checks;                                                                  \
    if (!(condition)) {                                                        \
      ++failures;                                                              \
      std::printf("[FAIL] %s:%d: %s\n", __FILE__, __LINE__, #condition);       \
    }                                                                          \
  } while (0)

int changed_pixels(const cv::Mat & a, const cv::Mat & b)
{
  cv::Mat diff;
  cv::absdiff(a, b, diff);
  cv::Mat gray;
  cv::cvtColor(diff, gray, cv::COLOR_BGR2GRAY);
  return cv::countNonZero(gray > 3);
}

int changed_in_rect(const cv::Mat & a, const cv::Mat & b, const cv::Rect & rect)
{
  return changed_pixels(a(rect), b(rect));
}

auto_aim::AimDebug make_debug(bool vehicle)
{
  auto_aim::AimDebug d;
  d.status = auto_aim::AimStatus::Ok;
  d.control = true;
  d.fire_request = true;
  d.auto_fire = true;
  d.target_updated = true;
  d.trajectory_ok = true;
  d.yaw_ok = true;
  d.pitch_ok = true;
  d.relative_angles = true;
  d.lead_enabled = true;
  d.aim_delay_s = 0.02;
  d.fly_time_s = 0.09;
  d.lead_from_now_s = 0.11;
  d.target_age_s = 0.005;
  d.lead_time_s = 0.115;
  d.bullet_speed_mps = 25.0;
  d.air_resistance_k = 0.016;
  d.max_lead_m = 0.8;
  d.lead_raw_m = 0.13;
  d.lead_clamped_m = 0.12;
  d.track_id = 7;
  d.ekf_xyz = cv::Vec3d(2.0, 0.20, 0.14);
  d.ekf_now_xyz = cv::Vec3d(2.0, 0.21, 0.14);
  d.ekf_velocity = cv::Vec3d(0.2, 0.8, 0.05);
  d.aim_point_world = cv::Vec3d(2.0, 0.33, 0.15);
  d.lead_world = d.aim_point_world - d.ekf_now_xyz;
  d.target_distance_m = 2.02;
  d.launch_pitch_rad = 0.06;
  d.gimbal_yaw_rad = 0.0;
  d.gimbal_pitch_rad = 0.0;
  d.command_yaw_rad = 0.11;
  d.command_pitch_rad = -0.06;
  d.yaw_error_rad = 0.10;
  d.pitch_error_rad = 0.05;
  d.tolerance_rad = tools::deg2rad(3.0);
  d.cov_now = cv::Matx33d::eye() * 0.0004;
  d.cov_aim = cv::Matx33d::eye() * 0.0009;
  d.vehicle_mode = vehicle;
  if (vehicle) {
    d.armor_num = 4;
    d.selected_armor = 0;
    d.aim_plate = 0;
    d.vehicle_center = cv::Vec3d(1.85, 0.21, 0.14);
    d.vehicle_velocity = cv::Vec3d(0.1, 0.2, 0.0);
    d.vehicle_yaw = 0.5;
    d.vehicle_yaw_rate = 2.5;
    d.vehicle_radius = 0.22;
    d.last_nis = 3.2;
  }
  for (int i = 0; i < 21; ++i) {
    const double t = 0.4 * i / 20.0;
    d.target_path_world.push_back(
      cv::Vec3d(2.0 + 0.2 * t, 0.21 + 0.8 * t, 0.14));
  }
  d.ballistic_world.push_back(cv::Vec3d(0.0, 0.0, 0.0));
  for (int i = 1; i < 25; ++i) {
    const double a = static_cast<double>(i) / 24.0;
    d.ballistic_world.push_back(
      cv::Vec3d(d.aim_point_world[0] * a, d.aim_point_world[1] * a,
                d.aim_point_world[2] * a + 0.05 * std::sin(CV_PI * a)));
  }
  d.ballistic_world.back() = d.aim_point_world;
  return d;
}

void run_case(
  const std::string & name, const auto_aim::AimDebug & debug, bool vehicle,
  bool expect_panels = true, bool expect_image_overlay = true)
{
  (void)vehicle;
  auto_aim::Transform transform("configs/sentry_hik.yaml");
  transform.set_gimbal_angles(0.0, 0.0);
  auto_aim::Solver solver("configs/sentry_hik.yaml", transform);
  auto_aim::Projection projection(
    solver.camera_matrix(), solver.distort_coeffs(), transform, cv::Size(1440, 1080));

  cv::Mat img(1080, 1440, CV_8UC3, cv::Scalar(24, 24, 24));
  const cv::Mat original = img.clone();

  aim_view::Info info;
  info.robot = "SENTRY";
  info.gimbal_mode = "AUTO_AIM";
  info.tracker_state = debug.status == auto_aim::AimStatus::Ok ? "tracking" : "lost";
  info.armors = 1;
  info.fps = 40.0;
  info.latency_ms = 12.0;
  info.distance_m = debug.target_distance_m;
  info.send_enabled = true;
  info.fire_mode = "AUTO_FIRE";

  auto_aim::FireStatus fire;
  fire.fire = debug.fire_request;
  fire.eligible = debug.fire_request;
  fire.auto_fire = debug.auto_fire;
  fire.reason = debug.fire_request ? auto_aim::FireReason::Firing : auto_aim::FireReason::Idle;
  fire.yaw_error_deg = tools::rad2deg(debug.yaw_error_rad);
  fire.pitch_error_deg = tools::rad2deg(debug.pitch_error_rad);
  fire.keep_friction = true;

  aim_view::DebugOverlay overlay;
  overlay.aim = &debug;
  overlay.projection = &projection;
  overlay.fire = &fire;
  overlay.tx_enabled = true;
  overlay.tx_age_ms = 5.0;
  overlay.tx_fire_mode = 1;
  overlay.tx_target_state = 2;
  overlay.heartbeat_enabled = true;

  const std::list<auto_aim::Armor> armors;
  const std::list<auto_aim::Target> targets;
  io::Command command;
  command.control = debug.control;
  command.fire = debug.fire_request;
  const std::vector<auto_aim::TrackInfo> tracks;
  aim_view::draw(img, armors, nullptr, targets, command, info, tracks, &overlay);

  const int changed = changed_pixels(original, img);
  CHECK(changed > 1000);
  // 顶部 HUD 必须绘制。
  CHECK(changed_in_rect(original, img, cv::Rect(0, 0, 900, 60)) > 200);
  // 右键面板区域必须绘制。
  CHECK(changed_in_rect(original, img, cv::Rect(960, 140, 464, 200)) > 500);
  if (expect_panels) {
    CHECK(changed_in_rect(original, img, cv::Rect(960, 350, 464, 170)) > 300);
    CHECK(changed_in_rect(original, img, cv::Rect(960, 530, 464, 130)) > 300);
    CHECK(changed_in_rect(original, img, cv::Rect(960, 668, 464, 46)) > 100);
  }
  // 目标在图像中时，预测图元附近应有 EKF/LEAD/AIM 绘制。
  if (expect_image_overlay) {
    CHECK(changed_in_rect(original, img, cv::Rect(250, 250, 500, 350)) > 50);
  }

  const std::string path = "/tmp/aim_view_overlay_" + name + ".jpg";
  cv::imwrite(path, img);
  std::printf("[visual] %s -> %s (changed=%d)\n", name.c_str(), path.c_str(), changed);
}

void test_old_api_compiles_and_no_target()
{
  cv::Mat img(1080, 1440, CV_8UC3, cv::Scalar(10, 10, 10));
  aim_view::Info info;
  info.tracker_state = "idle";
  info.gimbal_mode = "IDLE";
  std::list<auto_aim::Armor> armors;
  std::list<auto_aim::Target> targets;
  aim_view::draw(img, armors, nullptr, targets, io::Command{}, info);
  CHECK(cv::countNonZero(img.reshape(1) > 10) > 500);
}

void test_states()
{
  auto ok = make_debug(false);
  run_case("cv6_ok", ok, false);

  auto vehicle = make_debug(true);
  run_case("vehicle_ok", vehicle, true);

  auto temp = make_debug(false);
  temp.target_updated = false;
  temp.fire_request = false;
  temp.lead_enabled = false;
  temp.fire_request = false;
  temp.aim_point_world = temp.ekf_now_xyz;
  temp.lead_world = cv::Vec3d{};
  temp.ballistic_world.clear();
  run_case("temp_lost", temp, false, false);

  auto unsolvable = make_debug(false);
  unsolvable.status = auto_aim::AimStatus::UnsolvableTrajectory;
  unsolvable.control = false;
  unsolvable.trajectory_ok = false;
  unsolvable.fire_request = false;
  unsolvable.ballistic_world.clear();
  run_case("unsolvable", unsolvable, false);

  auto no_target = make_debug(false);
  no_target.status = auto_aim::AimStatus::NoTarget;
  no_target.control = false;
  no_target.target_updated = false;
  no_target.fire_request = false;
  no_target.target_path_world.clear();
  no_target.ballistic_world.clear();
  run_case("no_target", no_target, false, false, false);

  auto behind = make_debug(false);
  behind.ekf_now_xyz = cv::Vec3d(-2.0, 0.1, 0.1);
  behind.aim_point_world = cv::Vec3d(-2.0, 0.2, 0.1);
  behind.target_path_world = {behind.ekf_now_xyz, behind.aim_point_world};
  run_case("behind", behind, false, false, false);
}

void test_small_image_degrades()
{
  auto_aim::Transform transform("configs/sentry_hik.yaml");
  transform.set_gimbal_angles(0.0, 0.0);
  auto_aim::Solver solver("configs/sentry_hik.yaml", transform);
  auto_aim::Projection projection(
    solver.camera_matrix(), solver.distort_coeffs(), transform, cv::Size(800, 600));
  auto debug = make_debug(false);
  cv::Mat img(600, 800, CV_8UC3, cv::Scalar(20, 20, 20));
  aim_view::Info info;
  info.gimbal_mode = "AUTO_AIM";
  info.tracker_state = "tracking";
  aim_view::DebugOverlay overlay;
  overlay.aim = &debug;
  overlay.projection = &projection;
  const std::list<auto_aim::Armor> armors;
  const std::list<auto_aim::Target> targets;
  const std::vector<auto_aim::TrackInfo> tracks;
  aim_view::draw(img, armors, nullptr, targets, io::Command{}, info, tracks, &overlay);
  CHECK(cv::countNonZero(img.reshape(1) > 20) > 100);
}
void test_vehicle_box()
{
  auto_aim::Transform transform("configs/sentry_hik.yaml");
  transform.set_gimbal_angles(0.0, 0.0);
  auto_aim::Solver solver("configs/sentry_hik.yaml", transform);
  auto_aim::Projection projection(
    solver.camera_matrix(), solver.distort_coeffs(), transform, cv::Size(1440, 1080));

  auto_aim::TrackInfo track;
  track.id = 3;
  track.state = "tracking";
  track.selected = true;
  track.vehicle = true;
  track.vehicle_center = cv::Vec3d(1.85, 0.21, 0.14);
  track.vehicle_radius = 0.22;
  track.armor_count = 4;
  for (int k = 0; k < 4; ++k) {
    const double theta = 2.0 * CV_PI * static_cast<double>(k) / 4.0;
    track.armor_centers.push_back(
      cv::Vec3d(1.85 + 0.22 * std::cos(theta), 0.21 + 0.22 * std::sin(theta), 0.14));
  }

  cv::Rect box;
  CHECK(aim_view::vehicle_box_px(track, projection, box));
  CHECK(box.width > 80);
  CHECK(box.height > 80);
  CHECK(box.x >= 0 && box.y >= 0);
  CHECK(box.x + box.width <= 1440 && box.y + box.height <= 1080);

  // 整车框必须包含投影后的车体中心和预测装甲板中心。
  const auto center_px = projection.project_world(track.vehicle_center);
  CHECK(center_px.in_front);
  const auto in_box = [&](const cv::Point2f & p) {
    return p.x >= static_cast<float>(box.x - 1) && p.x <= static_cast<float>(box.x + box.width + 1) &&
           p.y >= static_cast<float>(box.y - 1) && p.y <= static_cast<float>(box.y + box.height + 1);
  };
  CHECK(in_box(center_px.px));
  for (const auto & armor_center : track.armor_centers) {
    const auto p = projection.project_world(armor_center);
    CHECK(p.in_front);
    CHECK(in_box(p.px));
  }

  // 非整车轨迹 / 相机后方的车体：不应生成框。
  {
    auto_aim::TrackInfo not_vehicle = track;
    not_vehicle.vehicle = false;
    cv::Rect unused;
    CHECK(!aim_view::vehicle_box_px(not_vehicle, projection, unused));

    auto_aim::TrackInfo behind = track;
    behind.vehicle_center = cv::Vec3d(-2.0, 0.0, 0.1);
    behind.armor_centers = {cv::Vec3d(-2.0, 0.0, 0.1), cv::Vec3d(-2.1, 0.0, 0.1),
                            cv::Vec3d(-1.9, 0.0, 0.1), cv::Vec3d(-2.0, 0.1, 0.1)};
    CHECK(!aim_view::vehicle_box_px(behind, projection, unused));
  }

  // 实际绘制：细框 + 标签应在车体区域留下像素变化，且不能被 HUD/面板完全遮住。
  auto debug = make_debug(true);
  aim_view::DebugOverlay overlay;
  overlay.aim = &debug;
  overlay.projection = &projection;
  aim_view::Info info;
  info.robot = "SENTRY";
  info.gimbal_mode = "AUTO_AIM";
  info.tracker_state = "tracking";
  info.armors = 1;
  info.fps = 120.0;
  info.latency_ms = 5.0;
  info.distance_m = 2.0;
  info.send_enabled = true;
  const std::list<auto_aim::Armor> armors;
  const std::list<auto_aim::Target> targets;
  const std::vector<auto_aim::TrackInfo> tracks{track};
  cv::Mat img(1080, 1440, CV_8UC3, cv::Scalar(24, 24, 24));
  const cv::Mat original = img.clone();
  aim_view::draw(img, armors, nullptr, targets, io::Command{}, info, tracks, &overlay);
  CHECK(changed_in_rect(original, img, box) > 20);
  cv::imwrite("/tmp/aim_view_overlay_vehicle_box.jpg", img);
  std::printf("[visual] vehicle_box -> /tmp/aim_view_overlay_vehicle_box.jpg (box=%d,%d %dx%d)\n",
              box.x, box.y, box.width, box.height);
}
}  // namespace

int main()
{
  test_old_api_compiles_and_no_target();
  test_states();
  test_small_image_degrades();
  test_vehicle_box();
  std::printf("=== aim_view_overlay_test: %d checks, %d failures ===\n", checks, failures);
  return failures == 0 ? 0 : 1;
}
