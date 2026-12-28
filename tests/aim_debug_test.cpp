// tests/aim_debug_test.cpp — EKF 提前量/弹道/投影/AimDebug 单元测试（无相机/串口）
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <unistd.h>

#include "io/command.hpp"
#include "tasks/auto_aim/aim_debug.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/projection.hpp"
#include "tasks/auto_aim/target.hpp"
#include "tasks/auto_aim/transform.hpp"
#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"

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

#define CHECK_NEAR(actual, expected, tolerance)                                \
  do {                                                                         \
    ++checks;                                                                  \
    const double a_ = (actual);                                                \
    const double e_ = (expected);                                              \
    if (!(std::abs(a_ - e_) <= (tolerance))) {                                 \
      ++failures;                                                              \
      std::printf(                                                             \
        "[FAIL] %s:%d: %s=%.9f expected %.9f (+/- %.3g)\n", __FILE__, __LINE__, \
        #actual, a_, e_, (tolerance));                                         \
    }                                                                          \
  } while (0)

using Clock = std::chrono::steady_clock;

struct TempConfig
{
  std::string path;
  explicit TempConfig(const std::string & name, const std::string & content)
  {
    path = "/tmp/yc_aim_debug_" + name + "_" + std::to_string(::getpid()) + ".yaml";
    std::ofstream out(path);
    out << content;
  }
  ~TempConfig()
  {
    if (!path.empty()) std::remove(path.c_str());
  }
};

std::string aimer_yaml(bool auto_fire, bool temp_lost_lead = false)
{
  return std::string(
           "aimer:\n"
           "  yaw_offset: 0.0\n"
           "  pitch_offset: 0.0\n"
           "  aim_delay: 0.02\n"
           "  temp_lost_lead: ") +
         (temp_lost_lead ? "true" : "false") +
         "\n"
         "  max_lead_m: 0.8\n"
         "  auto_fire: " +
         (auto_fire ? "true" : "false") +
         "\n"
         "  first_tolerance: 3.0\n"
         "  second_tolerance: 2.0\n"
         "  judge_distance: 2.0\n"
         "  air_resistance_k: 0.0\n"
         "gimbal:\n"
         "  angle_mode: relative\n";
}

auto_aim::Armor make_armor(const cv::Vec3d & xyz)
{
  auto_aim::Armor armor;
  armor.color = auto_aim::blue;
  armor.type = auto_aim::small;
  armor.xyz_in_world = xyz;
  armor.distance = cv::norm(xyz);
  return armor;
}

// 2 m 处、横向约 0.5 m/s 的 CV 目标；返回 EKF 已收敛的 Target。
auto_aim::Target make_moving_target(Clock::time_point & t0, Clock::time_point & t1)
{
  t0 = Clock::now() - std::chrono::milliseconds(200);
  t1 = t0 + std::chrono::milliseconds(100);
  auto_aim::TargetParams params;
  params.accel_noise = 0.1;
  params.measurement_noise = 0.001;
  auto_aim::Target target(params);
  target.init(make_armor(cv::Vec3d(2.0, -0.025, 0.0)), t0);
  target.update(make_armor(cv::Vec3d(2.0, 0.025, 0.0)), t1);
  return target;
}

void test_ballistic_sampling()
{
  const double g = 9.7833;
  {
    tools::Trajectory traj(25.0, 4.0, 0.2, 0.0);
    CHECK(!traj.unsolvable);
    const auto samples = tools::sample_ballistic(25.0, traj.pitch, 0.0, traj.fly_time, 25);
    CHECK(samples.size() == 25);
    CHECK_NEAR(samples.front().horizontal, 0.0, 1e-12);
    CHECK_NEAR(samples.front().height, 0.0, 1e-12);
    CHECK_NEAR(samples.back().horizontal, 4.0, 1e-6);
    CHECK_NEAR(samples.back().height, 0.2, 1e-6);
    // 真空：z(t) = v0 sinθ t - 0.5 g t²。
    const double t = 0.05;
    const auto dense = tools::sample_ballistic(25.0, traj.pitch, 0.0, traj.fly_time, 101);
    const auto mid = *std::min_element(
      dense.begin(), dense.end(), [&](const auto & a, const auto & b) {
        return std::abs(a.time - t) < std::abs(b.time - t);
      });
    CHECK_NEAR(mid.time, t, traj.fly_time / 100.0 + 1e-9);
    const double tm = mid.time;
    CHECK_NEAR(mid.horizontal, 25.0 * std::cos(traj.pitch) * tm, 1e-6);
    CHECK_NEAR(
      mid.height, 25.0 * std::sin(traj.pitch) * tm - 0.5 * g * tm * tm, 1e-6);
  }
  {
    tools::Trajectory traj(25.0, 2.0, 0.1, 0.016);
    CHECK(!traj.unsolvable);
    const auto samples = tools::sample_ballistic(25.0, traj.pitch, 0.016, traj.fly_time, 25);
    CHECK(samples.size() == 25);
    CHECK_NEAR(samples.back().horizontal, 2.0, 1e-6);
    CHECK_NEAR(samples.back().height, 0.1, 1e-6);
    for (const auto & s : samples) {
      CHECK(std::isfinite(s.horizontal) && std::isfinite(s.height));
    }
  }
  {
    // 小 k 用级数；应与真空几乎一致，且不能出现数值抵消。
    tools::Trajectory vacuum(25.0, 2.0, 0.1, 0.0);
    tools::Trajectory small_k(25.0, 2.0, 0.1, 1e-7);
    CHECK(!vacuum.unsolvable && !small_k.unsolvable);
    const auto a = tools::sample_ballistic(25.0, vacuum.pitch, 0.0, vacuum.fly_time, 11);
    const auto b = tools::sample_ballistic(25.0, small_k.pitch, 1e-7, small_k.fly_time, 11);
    CHECK_NEAR(a.back().horizontal, b.back().horizontal, 1e-4);
    CHECK_NEAR(a.back().height, b.back().height, 1e-4);
  }
  CHECK(tools::sample_ballistic(25.0, 0.0, 0.0, 0.0, 25).empty());
  CHECK(tools::sample_ballistic(25.0, 0.0, 0.0, 0.2, 1).empty());
}

void test_target_covariance_and_vehicle()
{
  Clock::time_point t0, t1;
  auto target = make_moving_target(t0, t1);
  CHECK(target.aim_plate_index(t1) == 0);
  const cv::Matx33d cov_now = target.aim_position_covariance(t1);
  const cv::Matx33d cov_later = target.aim_position_covariance(t1 + std::chrono::milliseconds(200));
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      CHECK(std::isfinite(cov_now(r, c)));
      CHECK(std::isfinite(cov_later(r, c)));
    }
  }
  CHECK(cov_now(0, 0) > 0.0 && cov_now(1, 1) > 0.0 && cov_now(2, 2) > 0.0);
  CHECK(cov_later(1, 1) > cov_now(1, 1));  // 外推越远，速度不确定度带来的位置方差越大
  CHECK_NEAR(cov_now(0, 1), cov_now(1, 0), 1e-9);

  auto_aim::VehicleParams vp;
  vp.armor_num = 4;
  auto_aim::Target vehicle(vp);
  auto_aim::VehicleMeasurement m;
  m.xyz_in_world = cv::Vec3d(2.0, 0.2, 0.1);
  m.normal_yaw_in_world = 0.0;
  m.normal_yaw_valid = true;
  m.type = auto_aim::small;
  CHECK(vehicle.init_vehicle(m, t1, 0));
  CHECK(vehicle.vehicle_mode());
  CHECK(vehicle.aim_plate_index(t1) == 0);
  const cv::Matx33d vcov = vehicle.aim_position_covariance(t1 + std::chrono::milliseconds(100));
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) CHECK(std::isfinite(vcov(r, c)));
  }
  CHECK(vcov(0, 0) + vcov(1, 1) + vcov(2, 2) > 0.0);
  CHECK(std::isfinite(cv::norm(vehicle.predicted_aim_xyz(t1))));
}

void test_projection()
{
  const std::string config_path = "configs/sentry_hik.yaml";
  auto_aim::Transform transform(config_path);
  transform.set_gimbal_angles(0.0, 0.0);
  const cv::Mat K = (cv::Mat_<double>(3, 3) << 1829.3433007053247, 0.0, 756.68098171218298, 0.0,
                     1814.4614656512711, 481.71788011864578, 0.0, 0.0, 1.0);
  const cv::Mat D = (cv::Mat_<double>(1, 5) << -0.05336895472989342, 0.15314047353023477,
                     -0.0053057015177704848, -0.0012042742870273305, 0.0);
  auto_aim::Projection proj(K, D, transform, cv::Size(1440, 1080));

  const cv::Vec3d p_world(2.0, 0.5, 0.2);
  const auto projected = proj.project_world(p_world);
  CHECK(projected.in_front);
  CHECK(projected.in_image);
  const cv::Vec3d p_cam = transform.world2camera(p_world);
  std::vector<cv::Point3d> object_points{cv::Point3d(p_cam[0], p_cam[1], p_cam[2])};
  std::vector<cv::Point2d> image_points;
  cv::projectPoints(object_points, cv::Vec3d(0.0, 0.0, 0.0), cv::Vec3d(0.0, 0.0, 0.0), K, D, image_points);
  CHECK_NEAR(projected.px.x, image_points[0].x, 0.05);
  CHECK_NEAR(projected.px.y, image_points[0].y, 0.05);
  CHECK_NEAR(projected.depth_m, p_cam[2], 1e-9);

  const auto behind = proj.project_world(cv::Vec3d(-1.0, 0.0, 0.0));
  CHECK(!behind.in_front);
  CHECK(!behind.in_image);

  // 折线在后方点处切段。
  bool truncated = false;
  const auto segments = proj.project_polyline(
    {cv::Vec3d(2.0, 0.2, 0.1), cv::Vec3d(3.0, 0.2, 0.1), cv::Vec3d(-1.0, 0.0, 0.0),
     cv::Vec3d(2.0, 0.1, 0.0)},
    &truncated);
  CHECK(truncated);
  CHECK(segments.size() == 2);
  if (segments.size() == 2) {
    CHECK(segments[0].size() == 2);
    CHECK(segments[1].size() == 1);
  }

  cv::RotatedRect ellipse;
  bool clamped = false;
  const cv::Matx33d small_cov = cv::Matx33d::eye() * 0.0001;
  CHECK(proj.project_covariance(p_world, small_cov, ellipse, &clamped));
  CHECK(!clamped);
  CHECK(ellipse.size.width > 0.0f && ellipse.size.height > 0.0f);
  CHECK(std::isfinite(ellipse.center.x) && std::isfinite(ellipse.center.y));

  const cv::Matx33d huge_cov = cv::Matx33d::eye() * 100.0;
  CHECK(proj.project_covariance(p_world, huge_cov, ellipse, &clamped));
  CHECK(clamped);
  CHECK(ellipse.size.width <= 240.0f + 1e-3f);
  CHECK(!proj.project_covariance(cv::Vec3d(-1.0, 0.0, 0.0), small_cov, ellipse, &clamped));
}

void test_aimer_debug()
{
  auto_aim::Transform transform("configs/sentry_hik.yaml");
  transform.set_gimbal_angles(0.0, 0.0);
  io::GimbalState state;
  state.mode = io::GimbalMode::AUTO_AIM;
  state.bullet_speed = 25.0;

  Clock::time_point t0, t1;
  auto target = make_moving_target(t0, t1);
  const auto now = t1;

  TempConfig auto_fire_cfg("auto_fire", aimer_yaml(true));
  auto_aim::Aimer aimer(auto_fire_cfg.path);
  std::list<auto_aim::Target> targets{target};

  auto_aim::AimDebug debug;
  io::Command cmd = aimer.aim(targets, state, transform, &debug, now);
  CHECK(cmd.control);
  CHECK(debug.status == auto_aim::AimStatus::Ok);
  CHECK(debug.target_updated);
  CHECK(debug.trajectory_ok);
  CHECK(debug.control == cmd.control);
  CHECK(debug.fire_request == cmd.fire);
  CHECK(debug.lead_enabled);
  CHECK(debug.lead_clamped_m > 0.02);
  CHECK_NEAR(debug.lead_raw_m, debug.lead_clamped_m, 1e-9);
  CHECK(debug.fly_time_s > 0.0);
  CHECK(debug.lead_from_now_s > debug.aim_delay_s);
  CHECK_NEAR(debug.lead_time_s, debug.target_age_s + debug.lead_from_now_s, 1e-9);
  CHECK(debug.ekf_now_xyz[0] > 1.8 && debug.ekf_now_xyz[0] < 2.2);
  CHECK(debug.aim_point_world[1] > debug.ekf_now_xyz[1]);
  CHECK_NEAR(debug.lead_world[1], debug.aim_point_world[1] - debug.ekf_now_xyz[1], 1e-9);
  CHECK(debug.target_path_world.size() == 21);
  CHECK(debug.ballistic_world.size() == 25);
  if (!debug.ballistic_world.empty()) {
    CHECK_NEAR(cv::norm(debug.ballistic_world.front()), 0.0, 1e-9);
    CHECK_NEAR(cv::norm(debug.ballistic_world.back() - debug.aim_point_world), 0.0, 1e-3);
  }
  CHECK(debug.cov_now(0, 0) > 0.0);
  CHECK(debug.cov_aim(1, 1) > 0.0);
  CHECK(debug.tolerance_rad > 0.0);
  CHECK(std::isfinite(debug.yaw_error_rad) && std::isfinite(debug.pitch_error_rad));
  CHECK(std::abs(debug.yaw_error_rad) <= debug.tolerance_rad);
  CHECK(std::abs(debug.pitch_error_rad) <= debug.tolerance_rad);

  // temp_lost：默认不做过期外推，只控制不开火。
  target.clear_updated();
  targets = {target};
  auto_aim::AimDebug lost_debug;
  const io::Command lost_cmd = aimer.aim(targets, state, transform, &lost_debug, now);
  CHECK(lost_cmd.control);
  CHECK(!lost_cmd.fire);
  CHECK(lost_debug.status == auto_aim::AimStatus::Ok);
  CHECK(!lost_debug.target_updated);
  CHECK(!lost_debug.lead_enabled);
  CHECK(!lost_debug.fire_request);
  CHECK(lost_debug.lead_clamped_m < 0.01);

  // 重新拿到有效量测，验证 auto_fire=false：只控制，不开火。
  const auto t2 = t1 + std::chrono::milliseconds(10);
  target.update(make_armor(cv::Vec3d(2.0, 0.025, 0.0)), t2);
  targets = {target};
  TempConfig no_fire_cfg("no_fire", aimer_yaml(false));
  auto_aim::Aimer no_fire_aimer(no_fire_cfg.path);
  auto_aim::AimDebug no_fire_debug;
  const io::Command no_fire_cmd =
    no_fire_aimer.aim(targets, state, transform, &no_fire_debug, t2);
  CHECK(no_fire_cmd.control);
  CHECK(!no_fire_cmd.fire);
  CHECK(!no_fire_debug.fire_request);
  CHECK(no_fire_debug.auto_fire == false);
  CHECK(no_fire_debug.target_updated);

  // 无目标。
  auto_aim::AimDebug empty_debug;
  const std::list<auto_aim::Target> empty_targets;
  const io::Command empty_cmd =
    aimer.aim(empty_targets, state, transform, &empty_debug, now);
  CHECK(!empty_cmd.control);
  CHECK(empty_debug.status == auto_aim::AimStatus::NoTarget);
  CHECK(empty_debug.target_path_world.empty());

  // 弹道无解：目标很高，无法解出弹道。
  auto_aim::TargetParams params;
  params.accel_noise = 0.1;
  params.measurement_noise = 0.001;
  auto_aim::Target high(params);
  high.init(make_armor(cv::Vec3d(2.0, 0.0, 50.0)), t1);
  std::list<auto_aim::Target> high_targets{high};
  auto_aim::AimDebug unsolvable_debug;
  const io::Command unsolvable_cmd =
    aimer.aim(high_targets, state, transform, &unsolvable_debug, now);
  CHECK(!unsolvable_cmd.control);
  CHECK(unsolvable_debug.status == auto_aim::AimStatus::UnsolvableTrajectory);
  CHECK(!unsolvable_debug.trajectory_ok);
  CHECK(!unsolvable_debug.target_path_world.empty());
  CHECK(unsolvable_debug.ballistic_world.empty());
}
}  // namespace

int main()
{
  test_ballistic_sampling();
  test_target_covariance_and_vehicle();
  test_projection();
  test_aimer_debug();
  std::printf("=== aim_debug_test: %d checks, %d failures ===\n", checks, failures);
  return failures == 0 ? 0 : 1;
}
