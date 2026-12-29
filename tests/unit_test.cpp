// tests/unit_test.cpp — 数学/YAML/CRC/EKF/弹道/坐标变换/多目标跟踪单元测试
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <list>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>

#include "io/command.hpp"
#include "io/gimbal.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/target.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/traditional_detector.hpp"
#include "tasks/auto_aim/transform.hpp"
#include "tools/atmosphere.hpp"
#include "tools/camera_orientation.hpp"
#include "tools/crc.hpp"
#include "tools/extended_kalman_filter.hpp"
#include "tools/format.hpp"
#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"
#include "tools/version.hpp"
#include "tools/yaml.hpp"

#ifndef YC_SOURCE_DIR
#define YC_SOURCE_DIR "."
#endif

namespace
{
int failures = 0;

#define CHECK(condition)                                                       \
  do {                                                                         \
    if (!(condition)) {                                                        \
      std::printf("  [FAIL] %s:%d: %s\n", __FILE__, __LINE__, #condition);     \
      ++failures;                                                              \
    }                                                                          \
  } while (false)

#define CHECK_NEAR(actual, expected, tolerance)                                \
  do {                                                                         \
    const double check_actual = static_cast<double>(actual);                   \
    const double check_expected = static_cast<double>(expected);               \
    if (std::abs(check_actual - check_expected) > (tolerance)) {               \
      std::printf(                                                             \
        "  [FAIL] %s:%d: %s = %.6f, expected %.6f +/- %.6f\n", __FILE__,       \
        __LINE__, #actual, check_actual, check_expected,                       \
        static_cast<double>(tolerance));                                       \
      ++failures;                                                              \
    }                                                                          \
  } while (false)

void test_format()
{
  CHECK(tools::format("hello") == "hello");
  CHECK(tools::format("{} + {} = {}", 1, 2, 3) == "1 + 2 = 3");
  CHECK(tools::format("{:.2f}", 3.1415926) == "3.14");
  CHECK(tools::format("{{}}") == "{}");
  CHECK(tools::format("{}", true) == "true");
  CHECK(tools::format("{}", std::string("ok")) == "ok");
  CHECK(tools::format("{}", 42) == "42");
}

void test_yaml()
{
  const std::string text = R"(
# top comment
enemy_color: blue
camera:
  width: 1440
  fps: 120.5
  flag: true
  list: [1, 2.5, 3]
  empty:
  names: [red, blue]
items:
  - 1
  - 2
)";
  const auto yaml = tools::Yaml::parse(text, "unit-test");
  CHECK(yaml["enemy_color"].as<std::string>() == "blue");
  CHECK(yaml["camera"]["width"].as<int>() == 1440);
  CHECK_NEAR(yaml["camera"]["fps"].as<double>(), 120.5, 1e-9);
  CHECK(yaml["camera"]["flag"].as<bool>());
  const auto list = yaml["camera"]["list"].as<std::vector<double>>();
  CHECK(list.size() == 3);
  CHECK_NEAR(list[1], 2.5, 1e-9);
  CHECK(yaml["camera"]["empty"].is_null());
  const auto names = yaml["camera"]["names"].as<std::vector<std::string>>();
  CHECK(names.size() == 2 && names[0] == "red" && names[1] == "blue");
  const auto items = yaml["items"].as<std::vector<int>>();
  CHECK(items.size() == 2 && items[0] == 1 && items[1] == 2);
  CHECK(yaml.has("camera"));
  CHECK(!yaml.has("missing"));

  bool threw = false;
  try {
    tools::Yaml::parse("a: 1\na: 2");
  } catch (const tools::YamlError &) {
    threw = true;
  }
  CHECK(threw);
}

void test_configs()
{
  const std::string base = std::string(YC_SOURCE_DIR);
  for (const auto & name : {std::string("infantry.yaml"), std::string("sentry.yaml")}) {
    const auto yaml = tools::load(base + "/configs/" + name);
    CHECK(yaml.has("camera"));
    CHECK(yaml.has("transform"));
    CHECK(yaml.has("detector"));
    CHECK(yaml.has("solver"));
    CHECK(yaml.has("tracker"));
    CHECK(yaml.has("aimer"));
    CHECK(yaml.has("gimbal"));
    const auto camera_matrix =
      yaml["transform"]["camera_matrix"].as<std::vector<double>>();
    CHECK(camera_matrix.size() == 9);
    CHECK(camera_matrix[0] > 100.0);
    CHECK(yaml["detector"]["threshold"].as<double>() > 0.0);
    CHECK(yaml["aimer"].has("air_resistance_k"));
    CHECK(yaml["aimer"]["air_resistance_k"].as<double>() >= 0.0);
    CHECK(yaml["aimer"].has("air_temperature_c"));
    CHECK(yaml["aimer"].has("air_pressure_kpa"));
    CHECK(yaml["aimer"].has("air_reference_temperature_c"));
    CHECK(yaml["aimer"].has("air_reference_pressure_kpa"));
  }

  const auto infantry = tools::load(base + "/configs/infantry.yaml");
  CHECK(infantry["gimbal"]["protocol"].as<std::string>() == "sp");
  CHECK(infantry["tracker"]["battle_mode"].as<std::string>() == "1v1");
  // 1v1 仍走 legacy cv6，避免把整车模型误用于单目标/步兵。
  CHECK(tools::read<std::string>(infantry["tracker"], "model", "cv6") == "cv6");

  // 3v3 哨兵实车配置默认启用 11 维整车模型与位姿候选（可回退 cv6）。
  for (const auto & name :
       {std::string("sentry_hik.yaml"), std::string("sentry_hik_yolo.yaml"),
        std::string("sentry_hik_yolo_pretrain.yaml")}) {
    const auto sentry = tools::load(base + "/configs/" + name);
    CHECK(tools::read<std::string>(sentry["tracker"], "model", "cv6") == "vehicle");
    const auto vehicle = sentry["tracker"]["vehicle"];
    CHECK(tools::read<int>(vehicle, "armor_num", 0) == 4);
    CHECK(tools::read<std::string>(vehicle, "type_prior", "auto") == "small");
    CHECK(tools::read<double>(vehicle, "measurement_xy_noise", 0.0) > 0.0);
    CHECK(tools::read<double>(vehicle, "max_nis", 0.0) > 9.0);
    CHECK(tools::read<double>(vehicle, "lost_timeout_s", 0.0) >= 0.6);
    CHECK(tools::read<double>(vehicle, "new_track_exclusion_dist", 0.0) > 0.0);
    CHECK(tools::read<double>(vehicle, "max_observation_ratio", 0.0) >= 3.4);
    CHECK(tools::read<double>(vehicle, "recovery_max_reprojection_error_px", 0.0) > 0.0);
    CHECK(tools::read<bool>(sentry["solver"], "pose_variants", false));
    CHECK(!tools::read<bool>(sentry["aimer"], "temp_lost_lead", true));
    CHECK(tools::read<double>(sentry["aimer"], "max_lead_m", 0.0) > 0.0);
    CHECK(!tools::read<bool>(sentry["aimer"], "auto_fire", true));
  }

  for (const auto & name : {std::string("sentry.yaml"), std::string("sentry_hik.yaml")}) {
    const auto sentry = tools::load(base + "/configs/" + name);
    CHECK(sentry["gimbal"]["protocol"].as<std::string>() == "seasky");
    // 哨兵只参加 3v3，配置必须开启多目标模式。
    CHECK(sentry["tracker"]["battle_mode"].as<std::string>() == "3v3");
    CHECK(sentry["gimbal"]["angle_mode"].as<std::string>() == "relative");
    CHECK(sentry["gimbal"]["link_timeout_ms"].as<int>() == 500);
    CHECK(sentry["imu"]["name"].as<std::string>() == "seasky");
    // Mock 配置保持 legacy cv6；实车 sentry_hik.yaml 才启用 vehicle。
    if (name == "sentry.yaml") {
      CHECK(tools::read<std::string>(sentry["tracker"], "model", "cv6") == "cv6");
    }
    const auto R_gi = sentry["transform"]["R_gimbal2imubody"].as<std::vector<double>>();
    CHECK(R_gi.size() == 9);
    if (R_gi.size() == 9) {
      for (int i = 0; i < 9; ++i) {
        CHECK_NEAR(R_gi[static_cast<std::size_t>(i)], (i % 4 == 0) ? 1.0 : 0.0, 1e-12);
      }
    }
  }

  // YOLO 配置：即使还没放模型文件，也要求配置结构、类别和当前强光起点一致。
  const auto yolo = tools::load(base + "/configs/sentry_hik_yolo.yaml");
  CHECK(yolo["detector"]["backend"].as<std::string>() == "yolo");
  CHECK(yolo["detector"]["yolo"]["input_size"].as<std::vector<int>>() ==
        std::vector<int>({768, 768}));
  const auto classes =
    yolo["detector"]["yolo"]["classes"].as<std::vector<std::string>>();
  CHECK(classes.size() == 4);
  CHECK(classes[0] == "blue_small");
  CHECK(classes[3] == "red_big");
  CHECK(yolo["runtime"]["opencv_threads"].as<int>() == 2);
  CHECK(yolo["detector"]["yolo"]["threads"].as<int>() == 4);
  CHECK(yolo["camera"]["hikrobot"]["fps"].as<double>() == 40.0);
  CHECK(yolo["camera"]["hikrobot"]["exposure_us"].as<double>() == 5000.0);
  CHECK(yolo["camera"]["hikrobot"]["gain_db"].as<double>() == 10.0);
  CHECK(!yolo["aimer"]["auto_fire"].as<bool>());

  // 相机倒置安装：哨兵 Hik 配置必须开启 rotate_180，且内参/畸变对应旋转后的正立画面。
  // 2026-12-27 新相机 DB3862068 在倒置 + rotate_180 的正立画面下直接标定（9x7 ChArUco，
  // 50/60 张有效，固定 k3=0，RMS 0.2982 px）；不是从旧相机 DB0159599 的标定换算而来。
  // 重标后需同步 4 份哨兵配置与这里的新 K/D（见 docs/相机内参标定.md 第 5 节）。
  std::vector<std::string> sentry_hik_configs = {
    "sentry_hik.yaml", "sentry_hik_yolo.yaml"};
  // pretrain 配置是本地 Bootstrap 试验配置，可能不在 clean clone 里；存在时同样校验。
  if (std::filesystem::exists(base + "/configs/sentry_hik_yolo_pretrain.yaml")) {
    sentry_hik_configs.push_back("sentry_hik_yolo_pretrain.yaml");
  }
  for (const auto & name : sentry_hik_configs) {
    const auto cfg = tools::load(base + "/configs/" + name);
    CHECK(cfg["camera"]["rotate_180"].as<bool>());
    CHECK(cfg["camera"]["hikrobot"]["serial_number"].as<std::string>() == "DB3862068");
    const int width = cfg["camera"]["hikrobot"]["width"].as<int>();
    const int height = cfg["camera"]["hikrobot"]["height"].as<int>();
    CHECK(width == 1440);
    CHECK(height == 1080);
    const auto camera_matrix = cfg["transform"]["camera_matrix"].as<std::vector<double>>();
    const auto distort_coeffs = cfg["transform"]["distort_coeffs"].as<std::vector<double>>();
    CHECK(camera_matrix.size() == 9);
    CHECK(distort_coeffs.size() == 5);
    if (camera_matrix.size() == 9) {
      CHECK_NEAR(camera_matrix[0], 1829.3433007053247, 1e-9);
      CHECK_NEAR(camera_matrix[4], 1814.4614656512711, 1e-9);
      CHECK_NEAR(camera_matrix[2], 756.68098171218298, 1e-9);
      CHECK_NEAR(camera_matrix[5], 481.71788011864578, 1e-9);
    }
    if (distort_coeffs.size() == 5) {
      CHECK_NEAR(distort_coeffs[0], -0.05336895472989342, 1e-15);
      CHECK_NEAR(distort_coeffs[1], 0.15314047353023477, 1e-15);
      CHECK_NEAR(distort_coeffs[2], -0.0053057015177704848, 1e-15);
      CHECK_NEAR(distort_coeffs[3], -0.0012042742870273305, 1e-15);
      CHECK_NEAR(distort_coeffs[4], 0.0, 1e-15);
    }
  }
  // Mock / 步兵配置不应悄悄开启 rotate_180。
  CHECK(!infantry["camera"].has("rotate_180") || !infantry["camera"]["rotate_180"].as<bool>());
  const auto infantry_hik = tools::load(base + "/configs/infantry_hik.yaml");
  CHECK(!infantry_hik["camera"].has("rotate_180") ||
        !infantry_hik["camera"]["rotate_180"].as<bool>());
  const auto sentry_mock = tools::load(base + "/configs/sentry.yaml");
  CHECK(!sentry_mock["camera"].has("rotate_180") ||
        !sentry_mock["camera"]["rotate_180"].as<bool>());
}

void test_camera_orientation()
{
  // 1) 图像像素级 180° 翻转：像素 (r,c) -> (H-1-r, W-1-c)。
  cv::Mat img = (cv::Mat_<int>(2, 3) << 1, 2, 3, 4, 5, 6);
  tools::rotate_image_180(img);
  CHECK(img.rows == 2);
  CHECK(img.cols == 3);
  CHECK(img.at<int>(0, 0) == 6);
  CHECK(img.at<int>(0, 1) == 5);
  CHECK(img.at<int>(0, 2) == 4);
  CHECK(img.at<int>(1, 0) == 3);
  CHECK(img.at<int>(1, 1) == 2);
  CHECK(img.at<int>(1, 2) == 1);

  // 2) 内参/畸变换算：用旧哨兵相机 2026-12-22 正装标定值验证 180° 公式（与当前配置无关；
  //    当前新相机 DB3862068 的配置已直接在旋转后正立画面下标定，不再走此换算）。
  constexpr int W = 1440;
  constexpr int H = 1080;
  const cv::Matx33d K_raw(
    1834.5107594044639, 0.0, 705.29865812694379, 0.0, 1825.8185891643327,
    525.69944855731342, 0.0, 0.0, 1.0);
  const std::vector<double> D_raw = {
    -0.055722787391971861, 0.17751988301496954, -0.0080450937361245655,
    -0.0011566229723299155, 0.0};
  const cv::Matx33d K_rot = tools::rotated_180_camera_matrix(K_raw, W, H);
  const std::vector<double> D_rot = tools::rotated_180_distort_coeffs(D_raw);
  CHECK_NEAR(K_rot(0, 0), K_raw(0, 0), 1e-12);
  CHECK_NEAR(K_rot(1, 1), K_raw(1, 1), 1e-12);
  CHECK_NEAR(K_rot(0, 1), 0.0, 1e-12);
  CHECK_NEAR(K_rot(1, 0), 0.0, 1e-12);
  CHECK_NEAR(K_rot(0, 2), (W - 1) - K_raw(0, 2), 1e-12);
  CHECK_NEAR(K_rot(1, 2), (H - 1) - K_raw(1, 2), 1e-12);
  CHECK_NEAR(K_rot(0, 2), 733.7013418730562, 1e-9);
  CHECK_NEAR(K_rot(1, 2), 553.3005514426866, 1e-9);
  CHECK(D_rot.size() == 5);
  CHECK_NEAR(D_rot[0], D_raw[0], 1e-15);
  CHECK_NEAR(D_rot[1], D_raw[1], 1e-15);
  CHECK_NEAR(D_rot[2], -D_raw[2], 1e-15);
  CHECK_NEAR(D_rot[3], -D_raw[3], 1e-15);
  CHECK_NEAR(D_rot[4], D_raw[4], 1e-15);

  // 换算两次回到原值（切换正装/倒置配置时可逆）。
  const cv::Matx33d K_back = tools::rotated_180_camera_matrix(K_rot, W, H);
  const std::vector<double> D_back = tools::rotated_180_distort_coeffs(D_rot);
  CHECK_NEAR(K_back(0, 2), K_raw(0, 2), 1e-12);
  CHECK_NEAR(K_back(1, 2), K_raw(1, 2), 1e-12);
  CHECK_NEAR(D_back[2], D_raw[2], 1e-15);
  CHECK_NEAR(D_back[3], D_raw[3], 1e-15);

  // 奇数尺寸/非居中主点也按 (W-1)-cx 精确镜像。
  const cv::Matx33d K_odd(500.0, 0.0, 2.0, 0.0, 480.0, 3.0, 0.0, 0.0, 1.0);
  const cv::Matx33d K_odd_rot = tools::rotated_180_camera_matrix(K_odd, 5, 7);
  CHECK_NEAR(K_odd_rot(0, 2), 2.0, 1e-12);  // (5-1)-2 = 2
  CHECK_NEAR(K_odd_rot(1, 2), 3.0, 1e-12);  // (7-1)-3 = 3
  // 畸变不足 4 个时（没有切向项）保持原样。
  const std::vector<double> D_short = {0.1, -0.2};
  CHECK(tools::rotated_180_distort_coeffs(D_short) == D_short);
  // 12/14 系数（tilt/thin-prism）不在本函数支持范围，必须显式报错而非静默算错。
  bool rejected_unsupported = false;
  try {
    (void)tools::rotated_180_distort_coeffs(std::vector<double>(12, 0.0));
  } catch (const std::invalid_argument &) {
    rejected_unsupported = true;
  }
  CHECK(rejected_unsupported);

  // 3) 数值投影等价性：
  //    原始相机系点 p 用 K/D 投影得到像素 u；把 u 翻转 180° 后，应等于把点
  //    旋转到相机系 p'=(-x,-y,z) 后，用 K'/D' 投影得到的像素。
  cv::Mat K_raw_mat(3, 3, CV_64F);
  cv::Mat K_rot_mat(3, 3, CV_64F);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      K_raw_mat.at<double>(r, c) = K_raw(r, c);
      K_rot_mat.at<double>(r, c) = K_rot(r, c);
    }
  }
  cv::Mat D_raw_mat(1, 5, CV_64F);
  cv::Mat D_rot_mat(1, 5, CV_64F);
  for (int i = 0; i < 5; ++i) {
    D_raw_mat.at<double>(0, i) = D_raw[static_cast<std::size_t>(i)];
    D_rot_mat.at<double>(0, i) = D_rot[static_cast<std::size_t>(i)];
  }
  const cv::Vec3d zero(0.0, 0.0, 0.0);
  const std::vector<cv::Vec3d> points = {
    {0.12, -0.08, 2.0}, {-0.35, 0.22, 1.3}, {0.6, 0.35, 4.5}, {-0.05, 0.01, 0.8}};
  for (const auto & p : points) {
    std::vector<cv::Point3f> object_raw = {cv::Point3f(
      static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2]))};
    std::vector<cv::Point3f> object_rot = {cv::Point3f(
      static_cast<float>(-p[0]), static_cast<float>(-p[1]), static_cast<float>(p[2]))};
    std::vector<cv::Point2f> proj_raw;
    std::vector<cv::Point2f> proj_rot;
    cv::projectPoints(object_raw, zero, zero, K_raw_mat, D_raw_mat, proj_raw);
    cv::projectPoints(object_rot, zero, zero, K_rot_mat, D_rot_mat, proj_rot);
    CHECK(proj_raw.size() == 1 && proj_rot.size() == 1);
    if (proj_raw.size() == 1 && proj_rot.size() == 1) {
      // projectPoints 用 float 对象点参与畸变计算，误差在 1e-4 px 量级；1e-3 px 足够
      // 判定 180° 换算与像素翻转严格等价。
      CHECK_NEAR(proj_rot[0].x, (W - 1) - proj_raw[0].x, 1e-3);
      CHECK_NEAR(proj_rot[0].y, (H - 1) - proj_raw[0].y, 1e-3);
    }
  }
}

void test_math()
{
  CHECK_NEAR(tools::limit_rad(3.0 * CV_PI / 2.0), -CV_PI / 2.0, 1e-9);
  CHECK_NEAR(tools::limit_rad(-3.0 * CV_PI / 2.0), CV_PI / 2.0, 1e-9);

  const cv::Vec3d ypr(0.3, -0.2, 0.1);
  const cv::Matx33d R = tools::rotation_matrix(ypr);
  const cv::Vec3d recovered = tools::eulers(R);
  CHECK_NEAR(tools::limit_rad(recovered[0] - ypr[0]), 0.0, 1e-9);
  CHECK_NEAR(recovered[1], ypr[1], 1e-9);
  CHECK_NEAR(tools::limit_rad(recovered[2] - ypr[2]), 0.0, 1e-9);

  const tools::Quaterniond q = tools::Quaterniond::from_rotation_matrix(R);
  const cv::Matx33d R2 = q.to_rotation_matrix();
  double max_diff = 0.0;
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      max_diff = std::max(max_diff, std::abs(R(row, col) - R2(row, col)));
    }
  }
  CHECK_NEAR(max_diff, 0.0, 1e-9);

  const cv::Vec3d xyz(2.0, -1.0, 0.5);
  const cv::Vec3d ypd = tools::xyz2ypd(xyz);
  const cv::Vec3d xyz2 = tools::ypd2xyz(ypd);
  CHECK_NEAR(xyz[0], xyz2[0], 1e-9);
  CHECK_NEAR(xyz[1], xyz2[1], 1e-9);
  CHECK_NEAR(xyz[2], xyz2[2], 1e-9);

  const tools::Quaterniond identity{};
  const tools::Quaterniond mid = tools::Quaterniond::slerp(
    identity, tools::Quaterniond(0.0, 0.0, 0.0, 1.0), 0.5);
  CHECK_NEAR(mid.normalized().w, std::cos(CV_PI / 4.0), 1e-9);
  CHECK_NEAR(mid.normalized().z, std::sin(CV_PI / 4.0), 1e-9);
}

void test_trajectory()
{
  const double v0 = 25.0;
  const double d = 5.0;
  const double h = 0.0;
  const tools::Trajectory trajectory(v0, d, h);
  CHECK(!trajectory.unsolvable);
  CHECK(trajectory.fly_time > 0.0);
  const double g = 9.7833;
  const double lhs = d * std::tan(trajectory.pitch) -
                     g * d * d / (2.0 * v0 * v0 * std::cos(trajectory.pitch) *
                                  std::cos(trajectory.pitch));
  CHECK_NEAR(lhs, h, 1e-6);

  const tools::Trajectory impossible(1.0, 10.0, 0.0);
  CHECK(impossible.unsolvable);
}

// 用 RK4 独立积分线性阻力 ODE，验证 Trajectory 解出的 (pitch, fly_time)
// 确实能落到 (d, h)。这是对解析解/根求解的独立物理校验。
struct FlightState
{
  double x = 0.0;
  double z = 0.0;
  double vx = 0.0;
  double vz = 0.0;
};

FlightState flight_derivative(const FlightState & s, double k)
{
  return {s.vx, s.vz, -k * s.vx, -9.7833 - k * s.vz};
}

FlightState rk4_step(const FlightState & s, double dt, double k)
{
  const FlightState k1 = flight_derivative(s, k);
  FlightState s2 = s;
  s2.x += 0.5 * dt * k1.x;
  s2.z += 0.5 * dt * k1.z;
  s2.vx += 0.5 * dt * k1.vx;
  s2.vz += 0.5 * dt * k1.vz;
  const FlightState k2 = flight_derivative(s2, k);

  FlightState s3 = s;
  s3.x += 0.5 * dt * k2.x;
  s3.z += 0.5 * dt * k2.z;
  s3.vx += 0.5 * dt * k2.vx;
  s3.vz += 0.5 * dt * k2.vz;
  const FlightState k3 = flight_derivative(s3, k);

  FlightState s4 = s;
  s4.x += dt * k3.x;
  s4.z += dt * k3.z;
  s4.vx += dt * k3.vx;
  s4.vz += dt * k3.vz;
  const FlightState k4 = flight_derivative(s4, k);

  FlightState out = s;
  out.x += dt / 6.0 * (k1.x + 2.0 * k2.x + 2.0 * k3.x + k4.x);
  out.z += dt / 6.0 * (k1.z + 2.0 * k2.z + 2.0 * k3.z + k4.z);
  out.vx += dt / 6.0 * (k1.vx + 2.0 * k2.vx + 2.0 * k3.vx + k4.vx);
  out.vz += dt / 6.0 * (k1.vz + 2.0 * k2.vz + 2.0 * k3.vz + k4.vz);
  return out;
}

FlightState simulate_flight(double v0, double pitch, double fly_time, double k)
{
  FlightState state;
  state.vx = v0 * std::cos(pitch);
  state.vz = v0 * std::sin(pitch);
  constexpr int STEPS = 20000;
  const double dt = fly_time / STEPS;
  for (int i = 0; i < STEPS; ++i) state = rk4_step(state, dt, k);
  return state;
}

void test_trajectory_drag()
{
  const double v0 = 25.0;
  const double d = 5.0;
  const double h = 0.5;
  const double k = 0.016;

  const tools::Trajectory vacuum(v0, d, h, 0.0);
  const tools::Trajectory drag(v0, d, h, k);
  CHECK(!vacuum.unsolvable);
  CHECK(!drag.unsolvable);
  CHECK(drag.pitch > vacuum.pitch);
  CHECK(drag.fly_time > vacuum.fly_time);

  const FlightState impact = simulate_flight(v0, drag.pitch, drag.fly_time, k);
  CHECK_NEAR(impact.x, d, 1e-3);
  CHECK_NEAR(impact.z, h, 1e-3);

  // 低伸弹道：h=0、5 m 时不应选到高抛解。
  const tools::Trajectory low(v0, d, 0.0, k);
  CHECK(!low.unsolvable);
  CHECK(low.pitch < CV_PI / 4.0);

  // k 负值按 0 处理；极小 k 应接近真空解。
  const tools::Trajectory negative_k(v0, d, h, -1.0);
  CHECK(!negative_k.unsolvable);
  CHECK_NEAR(negative_k.pitch, vacuum.pitch, 1e-9);
  const tools::Trajectory tiny_k(v0, d, h, 1e-7);
  CHECK(!tiny_k.unsolvable);
  CHECK_NEAR(tiny_k.pitch, vacuum.pitch, 2e-3);

  // 阻力过大：±60° 内无法覆盖水平距离，必须返回 unsolvable。
  const tools::Trajectory impossible_drag(v0, 10.0, 0.0, 1.5);
  CHECK(impossible_drag.unsolvable);

  // 目标低于枪口时也要能解，并用 ODE 验证。
  const tools::Trajectory below(v0, d, -1.0, k);
  CHECK(!below.unsolvable);
  const FlightState below_impact = simulate_flight(v0, below.pitch, below.fly_time, k);
  CHECK_NEAR(below_impact.x, d, 1e-3);
  CHECK_NEAR(below_impact.z, -1.0, 1e-3);

  // 远距离 + 较大系数：仍然是低伸解。
  const tools::Trajectory far(v0, 8.0, 0.0, 0.022928514188);
  CHECK(!far.unsolvable);
  const FlightState far_impact = simulate_flight(v0, far.pitch, far.fly_time, 0.022928514188);
  CHECK_NEAR(far_impact.x, 8.0, 1e-3);
  CHECK_NEAR(far_impact.z, 0.0, 1e-3);
}

void test_atmosphere()
{
  const double rho_standard = tools::air_density(20.0, 101.325);
  CHECK_NEAR(rho_standard, 1.2041, 0.002);

  const double rho_hot = tools::air_density(35.0, 101.325);
  const double rho_cold = tools::air_density(0.0, 101.325);
  const double rho_low_pressure = tools::air_density(20.0, 95.0);
  CHECK(rho_hot < rho_standard);
  CHECK(rho_cold > rho_standard);
  CHECK(rho_low_pressure < rho_standard);

  CHECK(std::isnan(tools::air_density(20.0, 0.0)));
  CHECK(std::isnan(tools::air_density(-300.0, 101.325)));

  const double k_ref = 0.016;
  const double k_standard =
    tools::correct_air_resistance_k(k_ref, 20.0, 101.325, 20.0, 101.325);
  CHECK_NEAR(k_standard, k_ref, 1e-12);
  const double k_hot = tools::correct_air_resistance_k(k_ref, 35.0, 101.325, 20.0, 101.325);
  const double k_low_pressure =
    tools::correct_air_resistance_k(k_ref, 20.0, 95.0, 20.0, 101.325);
  CHECK(k_hot < k_ref);
  CHECK(k_low_pressure < k_ref);

  // 非法环境退回 k_ref，由调用方告警。
  CHECK_NEAR(
    tools::correct_air_resistance_k(k_ref, 20.0, 0.0, 20.0, 101.325), k_ref, 1e-12);
}

void test_crc()
{
  const std::string data = "123456789";
  const auto crc = tools::get_crc16(reinterpret_cast<const std::uint8_t *>(data.data()), 9);
  CHECK(crc == 0x6F91);

  std::uint8_t buffer[16] = {0};
  for (int i = 0; i < 9; ++i) buffer[i] = static_cast<std::uint8_t>(data[i]);
  buffer[9] = static_cast<std::uint8_t>(crc & 0xFF);
  buffer[10] = static_cast<std::uint8_t>((crc >> 8) & 0xFF);
  CHECK(tools::check_crc16(buffer, 11));
  buffer[9] ^= 0xFF;
  CHECK(!tools::check_crc16(buffer, 11));

  // WDU 下位机 Seasky：帧头 CRC8(SHT75) 与整包 CRC16(Modbus)。
  // 帧头 A5 0A 00 -> 2D 来自下位机 get_protocol_send_data(0x0001) 的实机输出。
  const std::uint8_t seasky_header[3] = {0xA5, 0x0A, 0x00};
  CHECK(tools::get_crc8(seasky_header, 3) == 0x2D);
  CHECK(tools::get_crc16_modbus(reinterpret_cast<const std::uint8_t *>(data.data()), 9) ==
        0x4B37);

  // 下位机实际生成的 0x0001 帧（flags=0x0009, pitch=1.5, yaw=-2.25）的整包校验。
  const std::uint8_t seasky_aim[] = {
    0xA5, 0x0A, 0x00, 0x2D, 0x01, 0x00, 0x09, 0x00, 0x00,
    0x00, 0xC0, 0x3F, 0x00, 0x00, 0x10, 0xC0, 0xC6, 0x88};
  CHECK(tools::get_crc16_modbus(seasky_aim, sizeof(seasky_aim) - 2) == 0x88C6);
}

void test_ekf()
{
  cv::Mat x0 = cv::Mat::zeros(6, 1, CV_64F);
  x0.at<double>(3, 0) = 1.0;
  cv::Mat P0 = cv::Mat::eye(6, 6, CV_64F) * 0.1;
  P0.at<double>(3, 3) = 1.0;

  tools::ExtendedKalmanFilter ekf(x0, P0);
  const double dt = 0.01;
  cv::Mat F = cv::Mat::eye(6, 6, CV_64F);
  F.at<double>(0, 3) = dt;
  const cv::Mat Q = cv::Mat::zeros(6, 6, CV_64F);
  cv::Mat H = cv::Mat::zeros(3, 6, CV_64F);
  H.at<double>(0, 0) = 1.0;
  H.at<double>(1, 1) = 1.0;
  H.at<double>(2, 2) = 1.0;
  const cv::Mat R = cv::Mat::eye(3, 3, CV_64F) * 1e-4;

  for (int i = 1; i <= 100; ++i) {
    ekf.predict(F, Q);
    cv::Mat z(3, 1, CV_64F);
    z.at<double>(0, 0) = i * dt;
    z.at<double>(1, 0) = 0.0;
    z.at<double>(2, 0) = 0.0;
    ekf.update(z, H, R);
  }
  CHECK_NEAR(ekf.x.at<double>(0, 0), 1.0, 0.02);
  CHECK_NEAR(ekf.x.at<double>(3, 0), 1.0, 0.05);
}

void test_transform()
{
  const std::string config_path = std::string(YC_SOURCE_DIR) + "/configs/infantry.yaml";

  auto_aim::Transform transform(config_path);
  transform.set_R_gimbal2world(tools::Quaterniond{});
  CHECK_NEAR(transform.R_gimbal2world()(0, 0), 1.0, 1e-9);

  transform.set_gimbal_angles(0.2, 0.1);
  const cv::Vec3d current = transform.ypr();
  CHECK_NEAR(current[0], 0.2, 1e-9);
  CHECK_NEAR(current[1], 0.1, 1e-9);

  const cv::Vec3d xyz_in_gimbal(2.0, 0.3, 0.1);
  const cv::Vec3d xyz_in_world = transform.gimbal2world(xyz_in_gimbal);
  const cv::Vec3d back_to_gimbal = transform.world2gimbal(xyz_in_world);
  CHECK_NEAR(back_to_gimbal[0], xyz_in_gimbal[0], 1e-9);
  CHECK_NEAR(back_to_gimbal[1], xyz_in_gimbal[1], 1e-9);
  CHECK_NEAR(back_to_gimbal[2], xyz_in_gimbal[2], 1e-9);

  const cv::Vec3d xyz_in_camera =
    transform.world2camera(transform.gimbal2world(xyz_in_gimbal));
  const cv::Vec3d back = transform.camera2gimbal(xyz_in_camera);
  CHECK_NEAR(back[0], xyz_in_gimbal[0], 1e-9);
  CHECK_NEAR(back[1], xyz_in_gimbal[1], 1e-9);
  CHECK_NEAR(back[2], xyz_in_gimbal[2], 1e-9);
}

void test_version()
{
  CHECK(std::string(tools::version_string()).size() > 0);
  const std::string info = tools::build_info();
  CHECK(info.find(CV_VERSION) != std::string::npos);
  CHECK(info.find("c++") != std::string::npos);
}

// ============================================================================
// Tracker 单元测试：3v3 多目标跟踪/选目标 + 1v1 单目标兼容
//
// 直接构造“已 solved”的合成 Armor 喂给 Tracker（不经过相机/Detector/Solver）：
//   - color 固定为敌方蓝（与 configs/*.yaml 的 enemy_color 一致）；
//   - xyz_in_world 用于世界系数据关联与 EKF 量测；
//   - center 用于触发原 score() 的中心权重（离图像中心越近，score 越小）。
//
// 测试用临时 yaml 显式给出 tracker 参数和 target_priority 映射（见 kDefaultPriorityYaml），
// 这样后续按用户确认修改 configs/ 或代码默认映射时，行为测试不受影响；
// 仅 test_tracker_3v3_default_priority_assumptions 固定校验代码内置的默认假设。
// 真实 configs/sentry.yaml、infantry.yaml 的端到端行为由 sentry_mock/infantry_mock/pipeline_test 覆盖。
// ============================================================================
using SteadyClock = std::chrono::steady_clock;

const cv::Size kTrackerImageSize(1440, 1080);
const std::chrono::microseconds kTrackerFrameDt(8333);  // ~120 fps

const char * const kDefaultPriorityYaml =
  "  target_priority:\n"
  "    infantry: [two, three, four, five]\n"
  "    sentry: [sentry]\n"
  "    heavy: [one]\n";

// 生成仅供测试的 Tracker yaml（Tracker 只读 enemy_color 与 tracker.*，不需要完整配置）。
std::string tracker_test_yaml(
  const std::string & battle_mode, int min_detect_count, int max_temp_lost_count,
  const std::string & priority_yaml = "", double max_speed = 20.0)
{
  std::string text;
  text += "enemy_color: blue\n";
  text += "tracker:\n";
  text += "  battle_mode: " + battle_mode + "\n";
  text += "  min_detect_count: " + std::to_string(min_detect_count) + "\n";
  text += "  max_temp_lost_count: " + std::to_string(max_temp_lost_count) + "\n";
  text += "  association_radius: 1.0\n";
  text += "  association_max_margin: 1.0\n";
  text += "  accel_noise: 5.0\n";
  text += "  measurement_noise: 0.05\n";
  text += "  max_speed: " + std::to_string(max_speed) + "\n";
  if (!priority_yaml.empty()) text += priority_yaml;
  return text;
}

// 临时配置文件 RAII：构造时写入，析构时删除。路径在系统临时目录，不污染仓库。
struct TempTrackerConfig
{
  std::filesystem::path path;
  bool ok = false;

  TempTrackerConfig(const std::string & name, const std::string & yaml)
  {
    path = std::filesystem::temp_directory_path() / ("yc_vision_" + name + ".yaml");
    std::ofstream out(path);
    ok = static_cast<bool>(out);
    if (ok) {
      out << yaml;
      out.flush();
      ok = static_cast<bool>(out);
    }
  }

  ~TempTrackerConfig()
  {
    std::error_code ec;
    std::filesystem::remove(path, ec);
  }

  TempTrackerConfig(const TempTrackerConfig &) = delete;
  TempTrackerConfig & operator=(const TempTrackerConfig &) = delete;
};

auto_aim::Armor tracker_armor(
  auto_aim::ArmorName name, auto_aim::ArmorType type, const cv::Vec3d & xyz,
  const cv::Point2f & center)
{
  auto_aim::Armor armor;
  armor.solved = true;
  armor.color = auto_aim::blue;
  armor.type = type;
  armor.name = name;
  armor.xyz_in_world = xyz;
  armor.xyz_in_gimbal = xyz;
  armor.distance = cv::norm(xyz);
  armor.center = center;
  return armor;
}

const auto_aim::TrackInfo * track_info_by_id(
  const std::vector<auto_aim::TrackInfo> & infos, int id)
{
  for (const auto & info : infos) {
    if (info.id == id) return &info;
  }
  return nullptr;
}

const auto_aim::TrackInfo * track_info_by_name(
  const std::vector<auto_aim::TrackInfo> & infos, const std::string & name)
{
  for (const auto & info : infos) {
    if (info.name == name) return &info;
  }
  return nullptr;
}

// ---- vehicle 11 维整车模型测试辅助 ----
std::string tracker_vehicle_test_yaml(
  int min_detect_count = 3, int max_temp_lost_count = 15, double lost_timeout_s = 0.35,
  double yaw_accel_noise = 3.0, double measurement_yaw_noise_deg = 12.0)
{
  std::string text;
  text += "enemy_color: blue\n";
  text += "tracker:\n";
  text += "  battle_mode: 3v3\n";
  text += "  model: vehicle\n";
  text += "  min_detect_count: " + std::to_string(min_detect_count) + "\n";
  text += "  max_temp_lost_count: " + std::to_string(max_temp_lost_count) + "\n";
  text += "  association_radius: 1.0\n";
  text += "  association_max_margin: 1.0\n";
  text += "  accel_noise: 5.0\n";
  text += "  measurement_noise: 0.05\n";
  text += "  max_speed: 20.0\n";
  text += "  target_priority:\n";
  text += "    infantry: [two, three, four, five]\n";
  text += "    sentry: [sentry]\n";
  text += "    heavy: [one]\n";
  text += "  vehicle:\n";
  text += "    armor_num: 4\n";
  text += "    radius_prior: 0.18\n";
  text += "    radius_min: 0.06\n";
  text += "    radius_max: 0.45\n";
  text += "    secondary_radius_max: 0.12\n";
  text += "    height_offset_max: 0.10\n";
  text += "    center_accel_noise: 3.0\n";
  text += "    yaw_accel_noise: " + std::to_string(yaw_accel_noise) + "\n";
  text += "    radius_walk: 0.002\n";
  text += "    measurement_xy_noise: 0.03\n";
  text += "    measurement_z_noise: 0.03\n";
  text += "    measurement_yaw_noise_deg: " + std::to_string(measurement_yaw_noise_deg) + "\n";
  text += "    max_association_dist: 0.45\n";
  text += "    max_plate_yaw_error_deg: 60.0\n";
  text += "    max_nis: 9.0\n";
  text += "    estimate_secondary_geometry: false\n";
  text += "    aim_plate_mode: tracked\n";
  text += "    type_consistency: true\n";
  text += "    type_prior: small\n";
  text += "    type_lock_hits: 5\n";
  text += "    allow_type_switch: false\n";
  text += "    lost_timeout_s: " + std::to_string(lost_timeout_s) + "\n";
  text += "    new_track_exclusion_dist: 0.50\n";
  text += "    max_observation_ratio: 3.40\n";
  text += "    recovery_max_reprojection_error_px: 2.50\n";
  text += "    min_plate_z_m: -0.30\n";
  return text;
}

// 生成 4 板旋转环上第 k 块板（k=0..3）的合成观测。
// reported_type 可模拟 detector 的 big/small 误判；include_variants 模拟 Solver
// 提供的 small/big 候选（主解 + 镜像/另一尺寸解）；big 候选按 230/135 尺度放大。
auto_aim::Armor ring_armor(
  const cv::Vec3d & center, double radius, double phase, int k,
  auto_aim::ArmorType reported_type = auto_aim::small, bool include_variants = false)
{
  const double yaw = tools::limit_rad(phase + k * CV_PI / 2.0);
  const cv::Vec3d p(
    center[0] + radius * std::cos(yaw), center[1] + radius * std::sin(yaw), center[2]);
  constexpr double kBigScale = 0.230 / 0.135;
  const cv::Vec3d p_big = p * kBigScale;

  auto make_pose = [&](auto_aim::ArmorType type, const cv::Vec3d & xyz) {
    auto_aim::ArmorPose pose;
    pose.type = type;
    pose.valid = true;
    pose.reprojection_error = 0.5;
    pose.xyz_in_world = xyz;
    pose.xyz_in_gimbal = xyz;
    pose.ypr_in_world = {tools::limit_rad(yaw - CV_PI), 0.0, 0.0};
    pose.ypr_in_gimbal = pose.ypr_in_world;
    pose.normal_yaw_in_world = yaw;
    pose.distance = cv::norm(xyz);
    return pose;
  };

  auto_aim::Armor armor;
  armor.solved = true;
  armor.color = auto_aim::blue;
  armor.center = {720.0f, 540.0f};
  armor.normal_yaw_in_world = yaw;
  armor.normal_yaw_valid = true;
  armor.ypr_in_world = {tools::limit_rad(yaw - CV_PI), 0.0, 0.0};
  armor.ypr_in_gimbal = armor.ypr_in_world;
  if (reported_type == auto_aim::big) {
    armor.type = auto_aim::big;
    armor.xyz_in_world = p_big;
    armor.xyz_in_gimbal = p_big;
  } else {
    armor.type = auto_aim::small;
    armor.xyz_in_world = p;
    armor.xyz_in_gimbal = p;
  }
  armor.distance = cv::norm(armor.xyz_in_gimbal);
  if (include_variants) {
    auto small_pose = make_pose(auto_aim::small, p);
    small_pose.is_primary = reported_type == auto_aim::small;
    auto big_pose = make_pose(auto_aim::big, p_big);
    big_pose.is_primary = reported_type == auto_aim::big;
    armor.pose_variants.push_back(small_pose);
    armor.pose_variants.push_back(big_pose);
  }
  return armor;
}

// 目标旋转环上某板的可见性（外法向朝云台原点为正）。
double ring_visibility(const cv::Vec3d & center, double radius, double yaw)
{
  const cv::Vec3d p(center[0] + radius * std::cos(yaw), center[1] + radius * std::sin(yaw), center[2]);
  const double vx = -p[0], vy = -p[1];
  const double norm = std::hypot(vx, vy);
  if (norm < 1e-6) return 0.0;
  return (std::cos(yaw) * vx + std::sin(yaw) * vy) / norm;
}

// 代码内置默认映射（yaml 未写 tracker.target_priority 时生效）：
//   步兵={two,three,four,five} > 哨兵={sentry} > 重装={one}；not_armor/未列出 -> unknown。
// 注意：当前最终装甲数字/图标映射尚未确认；若后续按用户确认修改了代码默认值，
// 需同步更新本测试（改 configs/ 里 target_priority 则不影响本测试）。
void test_tracker_3v3_default_priority_assumptions()
{
  tools::logger()->set_level(tools::LogLevel::warn);
  struct Expectation
  {
    auto_aim::ArmorName armor_name;
    const char * text;
    int priority;
    const char * group;
  };
  const Expectation cases[] = {
    {auto_aim::one, "one", 1, "heavy"},
    {auto_aim::two, "two", 3, "infantry"},
    {auto_aim::three, "three", 3, "infantry"},
    {auto_aim::four, "four", 3, "infantry"},
    {auto_aim::five, "five", 3, "infantry"},
    {auto_aim::sentry, "sentry", 2, "sentry"},
    {auto_aim::not_armor, "not_armor", 0, "unknown"},
  };

  for (const auto & expectation : cases) {
    // 临时 yaml 故意不写 target_priority，走代码内置默认映射。
    TempTrackerConfig config(
      std::string("3v3_default_") + expectation.text, tracker_test_yaml("3v3", 3, 15));
    CHECK(config.ok);
    auto_aim::Tracker tracker(config.path.string());
    const auto armor = tracker_armor(
      expectation.armor_name, auto_aim::small, {3.0, 0.0, 0.2}, {720.0f, 540.0f});
    auto t = SteadyClock::now();
    std::list<auto_aim::Target> targets;
    for (int f = 0; f < 3; ++f) {
      targets = tracker.track({armor}, t, kTrackerImageSize);
      t += kTrackerFrameDt;
    }
    CHECK(targets.size() == 1);
    const auto infos = tracker.tracks();
    CHECK(infos.size() == 1);
    if (infos.size() == 1) {
      CHECK(infos[0].name == expectation.text);
      CHECK(infos[0].priority == expectation.priority);
      CHECK(infos[0].priority_group == expectation.group);
    }
  }
}

// 双目标同时跟踪 + 优先级排序：步兵 > 哨兵（即使哨兵 score 更好）。
void test_tracker_3v3_dual_targets()
{
  tools::logger()->set_level(tools::LogLevel::warn);
  TempTrackerConfig config(
    "3v3_dual_targets", tracker_test_yaml("3v3", 3, 15, kDefaultPriorityYaml));
  CHECK(config.ok);
  auto_aim::Tracker tracker(config.path.string());
  CHECK(tracker.multi_target());

  // 哨兵离图像中心更近（score 更好），步兵偏离中心（score 更差），但步兵优先级更高。
  const auto_aim::Armor sentry_armor = tracker_armor(
    auto_aim::sentry, auto_aim::small, {3.0, -0.7, 0.2}, {720.0f, 540.0f});
  const auto_aim::Armor infantry_armor = tracker_armor(
    auto_aim::two, auto_aim::small, {3.0, 0.7, 0.2}, {1100.0f, 540.0f});
  const std::list<auto_aim::Armor> both = {sentry_armor, infantry_armor};

  auto t = SteadyClock::now();
  auto step = [&](const std::list<auto_aim::Armor> & armors) {
    auto targets = tracker.track(armors, t, kTrackerImageSize);
    t += kTrackerFrameDt;
    return targets;
  };

  // 前两帧：两条 tentative，不选目标、不返回 Target、不暴露 tracked_armor。
  auto targets = step(both);
  CHECK(targets.empty());
  CHECK(tracker.track_count() == 2);
  CHECK(tracker.selected_track_id() == -1);
  CHECK(tracker.state() == "lost");
  CHECK(tracker.tracked_armor() == nullptr);
  {
    const auto infos = tracker.tracks();
    CHECK(infos.size() == 2);
    for (const auto & info : infos) {
      CHECK(info.state == "tentative");
      CHECK(!info.selected);
      CHECK(info.updated);  // 本帧已关联到量测，但 tentative 不参与选目标/不开火
      CHECK(info.hits == 1);
    }
  }

  targets = step(both);
  CHECK(targets.empty());
  CHECK(tracker.track_count() == 2);
  CHECK(tracker.selected_track_id() == -1);

  // 第 3 帧：两条同时确认 tracking；选中步兵（优先级 3 > 2），尽管哨兵 score 更小。
  targets = step(both);
  CHECK(targets.size() == 2);
  CHECK(tracker.track_count() == 2);
  CHECK(tracker.state() == "tracking");

  const auto infos = tracker.tracks();
  CHECK(infos.size() == 2);
  const auto * sentry_info = track_info_by_name(infos, "sentry");
  const auto * infantry_info = track_info_by_name(infos, "two");
  CHECK(sentry_info != nullptr);
  CHECK(infantry_info != nullptr);
  CHECK(!infos.empty() && infos.front().selected);
  if (!infos.empty() && sentry_info != nullptr && infantry_info != nullptr) {
    CHECK(infos.front().id == infantry_info->id);
    CHECK(infantry_info->state == "tracking");
    CHECK(sentry_info->state == "tracking");
    CHECK(infantry_info->priority == 3);
    CHECK(infantry_info->priority_group == "infantry");
    CHECK(sentry_info->priority == 2);
    CHECK(sentry_info->priority_group == "sentry");
    CHECK(infantry_info->score > sentry_info->score);  // 优先级压过 score
  }
  const int selected_id = tracker.selected_track_id();
  CHECK(selected_id >= 0);
  const auto * selected_info = track_info_by_id(infos, selected_id);
  CHECK(selected_info != nullptr);
  if (selected_info != nullptr) {
    CHECK(selected_info->name == "two");
    CHECK(selected_info->selected);
  }
  CHECK(tracker.tracked_armor() != nullptr);
  if (tracker.tracked_armor() != nullptr) {
    CHECK(tracker.tracked_armor()->name == auto_aim::two);
  }

  // front() = 选中目标（步兵），第二个是哨兵。
  CHECK_NEAR(targets.front().xyz()[0], 3.0, 1e-6);
  CHECK_NEAR(targets.front().xyz()[1], 0.7, 1e-6);
  CHECK_NEAR(targets.front().xyz()[2], 0.2, 1e-6);
  CHECK_NEAR(targets.back().xyz()[0], 3.0, 1e-6);
  CHECK_NEAR(targets.back().xyz()[1], -0.7, 1e-6);

  // 再跑 8 帧：关联稳定、轨迹 id 不跳变、选中不来回切。
  for (int f = 0; f < 8; ++f) {
    targets = step(both);
    CHECK(targets.size() == 2);
    CHECK(tracker.track_count() == 2);
    CHECK(tracker.selected_track_id() == selected_id);
  }
  {
    const auto stable = tracker.tracks();
    CHECK(stable.size() == 2);
    if (stable.size() == 2) {
      CHECK(stable[0].id == selected_id);
      CHECK(stable[0].name == "two");
      CHECK(stable[1].name == "sentry");
      CHECK(stable[0].hits == 11);
      CHECK(stable[1].hits == 11);
    }
  }
}

// 高优先级确认后切换：重装 -> 哨兵 -> 步兵；tentative 阶段不切换，返回列表按优先级排序。
void test_tracker_3v3_priority_switch()
{
  tools::logger()->set_level(tools::LogLevel::warn);
  TempTrackerConfig config(
    "3v3_priority_switch", tracker_test_yaml("3v3", 3, 15, kDefaultPriorityYaml));
  CHECK(config.ok);
  auto_aim::Tracker tracker(config.path.string());

  // 重装 one 大装甲板在图像中心附近（score 最好）；哨兵/步兵依次更差。
  const auto_aim::Armor heavy = tracker_armor(
    auto_aim::one, auto_aim::big, {3.5, -1.2, 0.2}, {720.0f, 540.0f});
  const auto_aim::Armor sentry_armor = tracker_armor(
    auto_aim::sentry, auto_aim::small, {3.5, 0.0, 0.2}, {900.0f, 540.0f});
  const auto_aim::Armor infantry_armor = tracker_armor(
    auto_aim::two, auto_aim::small, {3.5, 1.2, 0.2}, {1000.0f, 540.0f});

  auto t = SteadyClock::now();
  auto step = [&](const std::list<auto_aim::Armor> & armors) {
    auto targets = tracker.track(armors, t, kTrackerImageSize);
    t += kTrackerFrameDt;
    return targets;
  };

  // 0..5：只有重装 -> 确认并选中。
  auto targets = step({heavy});
  CHECK(targets.empty());
  targets = step({heavy});
  CHECK(targets.empty());
  targets = step({heavy});
  CHECK(targets.size() == 1);
  CHECK(tracker.state() == "tracking");
  const int heavy_id = tracker.selected_track_id();
  CHECK(heavy_id >= 0);
  for (int f = 0; f < 3; ++f) {
    targets = step({heavy});
    CHECK(targets.size() == 1);
    CHECK(tracker.selected_track_id() == heavy_id);
  }

  // 6..7：哨兵出现但仍是 tentative，保持重装。
  targets = step({heavy, sentry_armor});
  CHECK(targets.size() == 1);
  CHECK(tracker.selected_track_id() == heavy_id);
  CHECK(tracker.track_count() == 2);
  targets = step({heavy, sentry_armor});
  CHECK(targets.size() == 1);
  CHECK(tracker.selected_track_id() == heavy_id);

  // 8：哨兵确认 tracking -> 切到哨兵（优先级 2 > 1）。
  targets = step({heavy, sentry_armor});
  CHECK(targets.size() == 2);
  const int sentry_id = tracker.selected_track_id();
  CHECK(sentry_id >= 0);
  CHECK(sentry_id != heavy_id);
  CHECK(tracker.state() == "tracking");
  {
    const auto infos = tracker.tracks();
    const auto * sentry_info = track_info_by_id(infos, sentry_id);
    CHECK(sentry_info != nullptr);
    if (sentry_info != nullptr) {
      CHECK(sentry_info->name == "sentry");
      CHECK(sentry_info->priority == 2);
      CHECK(sentry_info->selected);
    }
    CHECK(track_info_by_id(infos, heavy_id) != nullptr);
  }

  // 9..10：保持哨兵。
  targets = step({heavy, sentry_armor});
  CHECK(targets.size() == 2);
  CHECK(tracker.selected_track_id() == sentry_id);
  targets = step({heavy, sentry_armor});
  CHECK(tracker.selected_track_id() == sentry_id);

  // 11..12：步兵出现但未确认（tentative），保持哨兵，且不返回 tentative。
  targets = step({heavy, sentry_armor, infantry_armor});
  CHECK(targets.size() == 2);
  CHECK(tracker.selected_track_id() == sentry_id);
  CHECK(tracker.track_count() == 3);
  targets = step({heavy, sentry_armor, infantry_armor});
  CHECK(targets.size() == 2);
  CHECK(tracker.selected_track_id() == sentry_id);

  // 13：步兵确认 -> 切到步兵；返回 3 个，选中在前，其余按优先级（哨兵 > 重装）排序。
  targets = step({heavy, sentry_armor, infantry_armor});
  CHECK(targets.size() == 3);
  const int infantry_id = tracker.selected_track_id();
  CHECK(infantry_id >= 0);
  CHECK(infantry_id != sentry_id);
  CHECK(infantry_id != heavy_id);
  CHECK(tracker.state() == "tracking");
  {
    const auto infos = tracker.tracks();
    CHECK(infos.size() == 3);
    if (infos.size() == 3) {
      CHECK(infos[0].id == infantry_id);
      CHECK(infos[0].name == "two");
      CHECK(infos[0].selected);
      CHECK(infos[1].name == "sentry");
      CHECK(!infos[1].selected);
      CHECK(infos[2].name == "one");
      CHECK(!infos[2].selected);
    }
  }
  auto it = targets.begin();
  CHECK_NEAR(it->xyz()[1], 1.2, 1e-6);
  ++it;
  CHECK_NEAR(it->xyz()[1], 0.0, 1e-6);
  ++it;
  CHECK_NEAR(it->xyz()[1], -1.2, 1e-6);

  // 14..15：保持步兵，不来回切。
  targets = step({heavy, sentry_armor, infantry_armor});
  CHECK(targets.size() == 3);
  CHECK(tracker.selected_track_id() == infantry_id);
  targets = step({heavy, sentry_armor, infantry_armor});
  CHECK(tracker.selected_track_id() == infantry_id);
}

// 同优先级滞回：后出现的同优先级目标 score 更好，也不抢当前锁定。
void test_tracker_3v3_same_priority_hysteresis()
{
  tools::logger()->set_level(tools::LogLevel::warn);
  TempTrackerConfig config(
    "3v3_hysteresis", tracker_test_yaml("3v3", 3, 15, kDefaultPriorityYaml));
  CHECK(config.ok);
  auto_aim::Tracker tracker(config.path.string());

  // 两个都是步兵（two / three 都映射到 infantry）。
  // first 先出现但 score 明显更差；second 后出现且 score 更好。
  const auto_aim::Armor first = tracker_armor(
    auto_aim::two, auto_aim::small, {3.2, -0.7, 0.2}, {1120.0f, 540.0f});
  const auto_aim::Armor second = tracker_armor(
    auto_aim::three, auto_aim::small, {3.0, 0.7, 0.2}, {740.0f, 540.0f});

  auto t = SteadyClock::now();
  auto step = [&](const std::list<auto_aim::Armor> & armors) {
    auto targets = tracker.track(armors, t, kTrackerImageSize);
    t += kTrackerFrameDt;
    return targets;
  };

  // 0..4：只有 first -> 确认并选中 first。
  auto targets = step({first});
  CHECK(targets.empty());
  targets = step({first});
  CHECK(targets.empty());
  targets = step({first});
  CHECK(targets.size() == 1);
  const int first_id = tracker.selected_track_id();
  CHECK(first_id >= 0);
  CHECK_NEAR(targets.front().xyz()[1], -0.7, 1e-6);
  targets = step({first});
  targets = step({first});
  CHECK(tracker.selected_track_id() == first_id);

  // 5..7：second 出现，tentative 阶段保持 first。
  int second_id = -1;
  for (int f = 0; f < 3; ++f) {
    targets = step({first, second});
    CHECK(tracker.selected_track_id() == first_id);
    if (f < 2) {
      CHECK(targets.size() == 1);
    }
  }
  // 7：second 已确认 tracking；同优先级不切，继续锁定 first。
  CHECK(targets.size() == 2);
  {
    const auto infos = tracker.tracks();
    CHECK(infos.size() == 2);
    const auto * second_info = track_info_by_name(infos, "three");
    CHECK(second_info != nullptr);
    if (second_info != nullptr) {
      second_id = second_info->id;
      CHECK(second_info->state == "tracking");
      CHECK(second_info->priority == 3);
      CHECK(!second_info->selected);
    }
  }
  CHECK(second_id >= 0);
  CHECK(second_id != first_id);

  // 8..12：second 的 score 更好，但同优先级保持 first（滞回），不来回切。
  for (int f = 0; f < 5; ++f) {
    targets = step({first, second});
    CHECK(targets.size() == 2);
    CHECK(tracker.selected_track_id() == first_id);
    CHECK_NEAR(targets.front().xyz()[1], -0.7, 1e-6);
    CHECK_NEAR(targets.back().xyz()[1], 0.7, 1e-6);
  }
  {
    const auto infos = tracker.tracks();
    const auto * first_info = track_info_by_id(infos, first_id);
    const auto * second_info = track_info_by_id(infos, second_id);
    CHECK(first_info != nullptr);
    CHECK(second_info != nullptr);
    if (first_info != nullptr && second_info != nullptr) {
      CHECK(first_info->selected);
      CHECK(!second_info->selected);
      CHECK(second_info->score < first_info->score);  // 若不是滞回，second 本该胜出
      CHECK(second_info->state == "tracking");
      CHECK(first_info->state == "tracking");
      CHECK(first_info->hits == 13);   // f=0..12
      CHECK(second_info->hits == 8);   // f=5..12
    }
  }
}

// 交叉场景：两个同类型、同优先级目标相向运动并交叉，EKF 预测 + 全局贪心关联
// 应保持各自轨迹 id 不互换、不产生重复轨迹；交叉后仍各自跟踪原目标。
void test_tracker_3v3_crossing()
{
  tools::logger()->set_level(tools::LogLevel::warn);
  TempTrackerConfig config(
    "3v3_crossing", tracker_test_yaml("3v3", 3, 15, kDefaultPriorityYaml));
  CHECK(config.ok);
  auto_aim::Tracker tracker(config.path.string());

  const double frame_s = 1.0 / 120.0;
  auto t = SteadyClock::now();
  auto step = [&](const std::list<auto_aim::Armor> & armors) {
    auto targets = tracker.track(armors, t, kTrackerImageSize);
    t += kTrackerFrameDt;
    return targets;
  };

  // A 沿 +y、B 沿 -y 相向运动（各 1.0 m/s），x 方向错开 0.2 m 便于交叉时区分；
  // f=0 时 y=∓0.8，约 f=96 时交叉。A 的 center 更靠近图像中心，初始 score 更好。
  auto make_a = [&](int frame) {
    return tracker_armor(
      auto_aim::two, auto_aim::small, {3.0, -0.8 + 1.0 * frame * frame_s, 0.2},
      {720.0f, 540.0f});
  };
  auto make_b = [&](int frame) {
    return tracker_armor(
      auto_aim::two, auto_aim::small, {3.2, 0.8 - 1.0 * frame * frame_s, 0.2},
      {1000.0f, 540.0f});
  };

  constexpr int kCrossFrames = 120;
  int a_id = -1;
  int b_id = -1;
  for (int f = 0; f < kCrossFrames; ++f) {
    const auto targets = step({make_a(f), make_b(f)});
    if (f < 2) {
      CHECK(targets.empty());
      continue;
    }
    CHECK(targets.size() == 2);
    CHECK(tracker.track_count() == 2);
    CHECK(tracker.state() == "tracking");
    if (f == 2) {
      for (const auto & info : tracker.tracks()) {
        // 初始时 A 的 x=3.0、B 的 x=3.2；按 x 区分两条轨迹的 id。
        if (info.armor.xyz_in_world[0] < 3.1) {
          a_id = info.id;
        } else {
          b_id = info.id;
        }
      }
      CHECK(a_id >= 0);
      CHECK(b_id >= 0);
      CHECK(a_id != b_id);
    }
    // 同优先级滞回：A 初始 score 更好并被选中，交叉后仍保持 A。
    CHECK(tracker.selected_track_id() == a_id);
  }
  CHECK(tracker.track_count() == 2);
  CHECK(tracker.selected_track_id() == a_id);

  // 交叉后（f=119，t≈0.992 s）：A 应到 y≈+0.192、B 到 y≈-0.192，id 未互换。
  const double expected_a_y = -0.8 + 1.0 * (kCrossFrames - 1) * frame_s;
  const auto infos = tracker.tracks();
  const auto * a_info = track_info_by_id(infos, a_id);
  const auto * b_info = track_info_by_id(infos, b_id);
  CHECK(a_info != nullptr);
  CHECK(b_info != nullptr);
  if (a_info != nullptr && b_info != nullptr) {
    CHECK(a_info->state == "tracking");
    CHECK(b_info->state == "tracking");
    CHECK(a_info->hits == kCrossFrames);
    CHECK(b_info->hits == kCrossFrames);
    CHECK_NEAR(a_info->armor.xyz_in_world[0], 3.0, 1e-6);
    CHECK_NEAR(b_info->armor.xyz_in_world[0], 3.2, 1e-6);
    CHECK_NEAR(a_info->armor.xyz_in_world[1], expected_a_y, 0.02);
    CHECK_NEAR(b_info->armor.xyz_in_world[1], -expected_a_y, 0.02);
    CHECK_NEAR(a_info->target.xyz()[0], 3.0, 0.05);
    CHECK_NEAR(b_info->target.xyz()[0], 3.2, 0.05);
    CHECK_NEAR(a_info->target.xyz()[1], expected_a_y, 0.05);
    CHECK_NEAR(b_info->target.xyz()[1], -expected_a_y, 0.05);
  }
}

// 短时遮挡：选中目标丢失 6 帧（< max_temp_lost_count=15）期间保持选中、
// 继续预测（updated=false），重新出现后同一轨迹 id 恢复 tracking。
void test_tracker_3v3_occlusion_recovery()
{
  tools::logger()->set_level(tools::LogLevel::warn);
  TempTrackerConfig config(
    "3v3_occlusion", tracker_test_yaml("3v3", 3, 15, kDefaultPriorityYaml));
  CHECK(config.ok);
  auto_aim::Tracker tracker(config.path.string());
  const double frame_s = 1.0 / 120.0;
  auto t = SteadyClock::now();
  auto step = [&](const std::list<auto_aim::Armor> & armors) {
    auto targets = tracker.track(armors, t, kTrackerImageSize);
    t += kTrackerFrameDt;
    return targets;
  };

  // 步兵 A 沿 x 以 1.5 m/s 匀速运动；哨兵 B 静止。
  auto make_infantry = [&](int frame) {
    return tracker_armor(
      auto_aim::two, auto_aim::small, {3.0 + 1.5 * frame * frame_s, -0.8, 0.2},
      {720.0f, 540.0f});
  };
  const auto sentry_armor = tracker_armor(
    auto_aim::sentry, auto_aim::small, {3.0, 0.8, 0.2}, {1000.0f, 540.0f});

  std::list<auto_aim::Target> targets;
  for (int f = 0; f < 6; ++f) {
    targets = step({make_infantry(f)});
    if (f < 2) {
      CHECK(targets.empty());
    } else {
      CHECK(targets.size() == 1);
    }
  }
  CHECK(tracker.state() == "tracking");
  const int infantry_id = tracker.selected_track_id();
  CHECK(infantry_id >= 0);

  // 6..12：哨兵 B 出现并确认；A 优先级更高，持续选中 A。
  int sentry_id = -1;
  for (int f = 6; f <= 12; ++f) {
    targets = step({make_infantry(f), sentry_armor});
    CHECK(tracker.selected_track_id() == infantry_id);
    CHECK(tracker.state() == "tracking");
    if (f >= 8) {
      CHECK(targets.size() == 2);
      const auto infos = tracker.tracks();
      const auto * b_info = track_info_by_name(infos, "sentry");
      CHECK(b_info != nullptr);
      if (b_info != nullptr) {
        CHECK(b_info->state == "tracking");
        if (sentry_id < 0) sentry_id = b_info->id;
        CHECK(b_info->id == sentry_id);
      }
    }
  }
  CHECK(sentry_id >= 0);
  CHECK(sentry_id != infantry_id);

  // 13..18：A 被遮挡 6 帧，B 仍可见；A 保持 temp_lost 且继续被选中。
  for (int f = 13; f <= 18; ++f) {
    targets = step({sentry_armor});
    CHECK(targets.size() == 2);
    CHECK(tracker.state() == "temp_lost");
    CHECK(tracker.selected_track_id() == infantry_id);
    CHECK(tracker.track_count() == 2);
    CHECK(tracker.tracked_armor() != nullptr);
    CHECK(!targets.front().updated());
  }
  {
    const auto infos = tracker.tracks();
    const auto * a_info = track_info_by_id(infos, infantry_id);
    const auto * b_info = track_info_by_id(infos, sentry_id);
    CHECK(a_info != nullptr);
    CHECK(b_info != nullptr);
    if (a_info != nullptr) {
      CHECK(a_info->state == "temp_lost");
      CHECK(a_info->selected);
      CHECK(a_info->temp_lost_count == 6);
      CHECK(a_info->detect_count == 0);
      CHECK(!a_info->updated);
      CHECK(a_info->hits == 13);  // f=0..12
    }
    if (b_info != nullptr) {
      CHECK(b_info->state == "tracking");
      CHECK(b_info->updated);
      CHECK(!b_info->selected);
    }
    // 遮挡期间仍按 EKF 速度外推：预测 x 应明显越过初始 3.0 m。
    const double predicted_x = targets.front().xyz()[0];
    CHECK(predicted_x > 3.05);
    CHECK(predicted_x < 3.40);
    CHECK_NEAR(targets.front().xyz()[1], -0.8, 1e-6);
  }

  // 19..22：A 重新出现 -> 同一轨迹 id 恢复 tracking，仍选中 A；B 不受影响。
  for (int f = 19; f <= 22; ++f) {
    const auto current = make_infantry(f);
    targets = step({current, sentry_armor});
    CHECK(targets.size() == 2);
    CHECK(tracker.state() == "tracking");
    CHECK(tracker.selected_track_id() == infantry_id);
    CHECK(tracker.track_count() == 2);
    CHECK(targets.front().updated());
    CHECK(tracker.tracked_armor() != nullptr);
    if (tracker.tracked_armor() != nullptr) {
      CHECK_NEAR(tracker.tracked_armor()->xyz_in_world[0], current.xyz_in_world[0], 1e-9);
    }
    CHECK_NEAR(targets.front().xyz()[0], current.xyz_in_world[0], 0.15);
    CHECK_NEAR(targets.front().xyz()[1], -0.8, 0.05);
  }
  {
    const auto infos = tracker.tracks();
    const auto * a_info = track_info_by_id(infos, infantry_id);
    const auto * b_info = track_info_by_id(infos, sentry_id);
    CHECK(a_info != nullptr);
    CHECK(b_info != nullptr);
    if (a_info != nullptr) {
      CHECK(a_info->state == "tracking");
      CHECK(a_info->temp_lost_count == 0);
      CHECK(a_info->hits == 17);  // 13 + 4
      CHECK(a_info->selected);
    }
    if (b_info != nullptr) {
      CHECK(b_info->state == "tracking");
      CHECK(b_info->id == sentry_id);
    }
  }
}

// 当前目标丢失（超过 max_temp_lost_count 被删除）后重新选目标；
// 更高优先级目标重新出现并确认后切回（新轨迹 id）。
void test_tracker_3v3_reselect_after_loss()
{
  tools::logger()->set_level(tools::LogLevel::warn);
  TempTrackerConfig config(
    "3v3_reselect", tracker_test_yaml("3v3", 3, 15, kDefaultPriorityYaml));
  CHECK(config.ok);
  auto_aim::Tracker tracker(config.path.string());

  const auto_aim::Armor infantry = tracker_armor(
    auto_aim::two, auto_aim::small, {3.0, -0.8, 0.2}, {720.0f, 540.0f});
  const auto_aim::Armor sentry_armor = tracker_armor(
    auto_aim::sentry, auto_aim::small, {3.0, 0.8, 0.2}, {1000.0f, 540.0f});

  auto t = SteadyClock::now();
  auto step = [&](const std::list<auto_aim::Armor> & armors) {
    auto targets = tracker.track(armors, t, kTrackerImageSize);
    t += kTrackerFrameDt;
    return targets;
  };

  // 0..7：步兵与哨兵同时出现并同时确认；按优先级选中步兵，哨兵不被选中。
  std::list<auto_aim::Target> targets;
  for (int f = 0; f < 8; ++f) {
    targets = step({infantry, sentry_armor});
    if (f < 2) CHECK(targets.empty());
  }
  CHECK(targets.size() == 2);
  CHECK(tracker.state() == "tracking");
  const int infantry_id = tracker.selected_track_id();
  CHECK(infantry_id >= 0);
  int sentry_id = -1;
  {
    const auto infos = tracker.tracks();
    const auto * b_info = track_info_by_name(infos, "sentry");
    CHECK(b_info != nullptr);
    if (b_info != nullptr) {
      sentry_id = b_info->id;
      CHECK(b_info->state == "tracking");
      CHECK(!b_info->selected);
    }
  }
  CHECK(sentry_id >= 0);
  CHECK(sentry_id != infantry_id);
  CHECK_NEAR(targets.front().xyz()[1], -0.8, 1e-6);

  // 8..22：步兵消失 15 帧（恰好在 temp_lost 宽限期内），保持选中步兵；哨兵持续 tracking。
  for (int f = 0; f < 15; ++f) {
    targets = step({sentry_armor});
    CHECK(targets.size() == 2);
    CHECK(tracker.state() == "temp_lost");
    CHECK(tracker.selected_track_id() == infantry_id);
    CHECK(tracker.track_count() == 2);
    CHECK_NEAR(targets.front().xyz()[1], -0.8, 1e-6);
    CHECK(!targets.front().updated());
  }

  // 第 16 帧未命中：步兵轨迹删除 -> 重新选目标，选中仍可见的哨兵。
  targets = step({sentry_armor});
  CHECK(targets.size() == 1);
  CHECK(tracker.state() == "tracking");
  CHECK(tracker.selected_track_id() == sentry_id);
  CHECK(tracker.track_count() == 1);
  CHECK(tracker.tracked_armor() != nullptr);
  if (tracker.tracked_armor() != nullptr) {
    CHECK(tracker.tracked_armor()->name == auto_aim::sentry);
  }
  CHECK_NEAR(targets.front().xyz()[1], 0.8, 1e-6);
  {
    const auto infos = tracker.tracks();
    CHECK(infos.size() == 1);
    if (infos.size() == 1) {
      CHECK(infos[0].id == sentry_id);
      CHECK(infos[0].selected);
      CHECK(infos[0].state == "tracking");
    }
  }

  // 23..25：步兵重新出现；tentative 阶段不切换、不返回；确认后（优先级更高）切回新轨迹。
  targets = step({infantry, sentry_armor});
  CHECK(targets.size() == 1);
  CHECK(tracker.selected_track_id() == sentry_id);
  CHECK(tracker.track_count() == 2);
  targets = step({infantry, sentry_armor});
  CHECK(targets.size() == 1);
  CHECK(tracker.selected_track_id() == sentry_id);
  targets = step({infantry, sentry_armor});
  CHECK(targets.size() == 2);
  const int new_infantry_id = tracker.selected_track_id();
  CHECK(new_infantry_id > infantry_id);
  CHECK(new_infantry_id != sentry_id);
  CHECK(tracker.state() == "tracking");
  CHECK_NEAR(targets.front().xyz()[1], -0.8, 1e-6);
  {
    const auto infos = tracker.tracks();
    CHECK(infos.size() == 2);
    CHECK(track_info_by_id(infos, infantry_id) == nullptr);  // 旧轨迹已删除
    const auto * new_info = track_info_by_id(infos, new_infantry_id);
    CHECK(new_info != nullptr);
    if (new_info != nullptr) {
      CHECK(new_info->name == "two");
      CHECK(new_info->priority == 3);
      CHECK(new_info->selected);
      CHECK(new_info->state == "tracking");
    }
  }
}

// 未知/not_armor 回退原 score：两个未知目标按 score 选；
// 已知兵种（即使 score 更差）确认后优先于未知目标。
void test_tracker_3v3_unknown_fallback()
{
  tools::logger()->set_level(tools::LogLevel::warn);
  TempTrackerConfig config(
    "3v3_unknown_fallback", tracker_test_yaml("3v3", 3, 15, kDefaultPriorityYaml));
  CHECK(config.ok);
  auto_aim::Tracker tracker(config.path.string());

  const auto_aim::Armor unknown_far = tracker_armor(
    auto_aim::not_armor, auto_aim::small, {3.0, -0.7, 0.2}, {1120.0f, 540.0f});
  const auto_aim::Armor unknown_near = tracker_armor(
    auto_aim::not_armor, auto_aim::small, {3.0, 0.7, 0.2}, {740.0f, 540.0f});
  // 重装 one：score 比两个未知目标都差，但确认后优先级 1 > 0。
  const auto_aim::Armor heavy = tracker_armor(
    auto_aim::one, auto_aim::big, {3.0, 1.9, 0.2}, {1200.0f, 540.0f});

  auto t = SteadyClock::now();
  auto step = [&](const std::list<auto_aim::Armor> & armors) {
    auto targets = tracker.track(armors, t, kTrackerImageSize);
    t += kTrackerFrameDt;
    return targets;
  };

  std::list<auto_aim::Target> targets;
  for (int f = 0; f < 3; ++f) {
    targets = step({unknown_far, unknown_near});
    if (f < 2) CHECK(targets.empty());
  }
  CHECK(targets.size() == 2);
  CHECK(tracker.state() == "tracking");
  const int near_id = tracker.selected_track_id();
  CHECK(near_id >= 0);
  CHECK_NEAR(targets.front().xyz()[1], 0.7, 1e-6);
  {
    const auto infos = tracker.tracks();
    CHECK(infos.size() == 2);
    if (infos.size() == 2) {
      CHECK(infos[0].selected);
      CHECK(infos[0].name == "not_armor");
      CHECK(infos[0].priority == 0);
      CHECK(infos[0].priority_group == "unknown");
      CHECK(infos[0].score < infos[1].score);  // 未知目标按原 score 选（center 更近者）
      CHECK_NEAR(infos[0].armor.center.x, 740.0, 1e-6);
      CHECK_NEAR(infos[1].armor.center.x, 1120.0, 1e-6);
    }
  }

  // 保持未知目标锁定（无更高优先级出现）。
  for (int f = 0; f < 3; ++f) {
    targets = step({unknown_far, unknown_near});
    CHECK(targets.size() == 2);
    CHECK(tracker.selected_track_id() == near_id);
  }

  // 重装出现：tentative 阶段不切；确认 tracking 后（priority 1 > 0）切到重装。
  targets = step({unknown_far, unknown_near, heavy});
  CHECK(targets.size() == 2);
  CHECK(tracker.selected_track_id() == near_id);
  CHECK(tracker.track_count() == 3);
  targets = step({unknown_far, unknown_near, heavy});
  CHECK(targets.size() == 2);
  CHECK(tracker.selected_track_id() == near_id);
  targets = step({unknown_far, unknown_near, heavy});
  CHECK(targets.size() == 3);
  const int heavy_id = tracker.selected_track_id();
  CHECK(heavy_id >= 0);
  CHECK(heavy_id != near_id);
  CHECK(tracker.state() == "tracking");
  CHECK_NEAR(targets.front().xyz()[1], 1.9, 1e-6);
  {
    const auto infos = tracker.tracks();
    CHECK(infos.size() == 3);
    if (infos.size() == 3) {
      CHECK(infos[0].id == heavy_id);
      CHECK(infos[0].name == "one");
      CHECK(infos[0].priority == 1);
      CHECK(infos[0].selected);
      CHECK(infos[0].score > infos[1].score);  // 已知兵种优先于 score 更好的未知目标
      CHECK(infos[1].priority == 0);
      CHECK(infos[2].priority == 0);
      CHECK(infos[1].score < infos[2].score);
    }
  }
}

// dt 异常（> 0.1 s 或时间戳倒退）重置全部轨迹；新观测重新建 tentative 并拿到更大 id。
void test_tracker_3v3_dt_reset()
{
  tools::logger()->set_level(tools::LogLevel::warn);
  TempTrackerConfig config("3v3_dt_reset", tracker_test_yaml("3v3", 3, 15, kDefaultPriorityYaml));
  CHECK(config.ok);
  auto_aim::Tracker tracker(config.path.string());
  const auto armor = tracker_armor(
    auto_aim::two, auto_aim::small, {3.0, 0.0, 0.2}, {720.0f, 540.0f});
  auto t = SteadyClock::now();

  // 正常 120 fps 捕获并确认。
  std::list<auto_aim::Target> targets;
  for (int f = 0; f < 3; ++f) {
    targets = tracker.track({armor}, t, kTrackerImageSize);
    t += kTrackerFrameDt;
  }
  CHECK(targets.size() == 1);
  const int old_id = tracker.selected_track_id();
  CHECK(old_id >= 0);
  targets = tracker.track({armor}, t, kTrackerImageSize);
  t += kTrackerFrameDt;
  CHECK(tracker.selected_track_id() == old_id);

  // dt = 0.2 s（> 0.1 s）：重置；本帧观测只建成 tentative。
  const auto t_gap = t + std::chrono::milliseconds(200);
  targets = tracker.track({armor}, t_gap, kTrackerImageSize);
  CHECK(targets.empty());
  CHECK(tracker.state() == "lost");
  CHECK(tracker.selected_track_id() == -1);
  CHECK(tracker.track_count() == 1);
  CHECK(tracker.tracked_armor() == nullptr);
  {
    const auto infos = tracker.tracks();
    CHECK(infos.size() == 1);
    if (infos.size() == 1) {
      CHECK(infos[0].state == "tentative");
      CHECK(infos[0].id > old_id);
    }
  }
  t = t_gap + kTrackerFrameDt;
  targets = tracker.track({armor}, t, kTrackerImageSize);
  t += kTrackerFrameDt;
  CHECK(targets.empty());  // tentative 第 2 帧
  targets = tracker.track({armor}, t, kTrackerImageSize);
  t += kTrackerFrameDt;
  CHECK(targets.size() == 1);  // 第 3 帧重新确认
  const int new_id = tracker.selected_track_id();
  CHECK(new_id > old_id);
  CHECK(tracker.state() == "tracking");
  CHECK(tracker.track_count() == 1);

  // 时间戳倒退（dt < 0）：同样全部重置。
  const auto t_back = t - std::chrono::milliseconds(200);
  targets = tracker.track({armor}, t_back, kTrackerImageSize);
  CHECK(targets.empty());
  CHECK(tracker.state() == "lost");
  CHECK(tracker.selected_track_id() == -1);
  CHECK(tracker.track_count() == 1);
  {
    const auto infos = tracker.tracks();
    CHECK(infos.size() == 1);
    if (infos.size() == 1) {
      CHECK(infos[0].state == "tentative");
      CHECK(infos[0].id > new_id);
    }
  }
  t = t_back + kTrackerFrameDt;
  targets = tracker.track({armor}, t, kTrackerImageSize);
  t += kTrackerFrameDt;
  targets = tracker.track({armor}, t, kTrackerImageSize);
  t += kTrackerFrameDt;
  CHECK(targets.size() == 1);
  CHECK(tracker.selected_track_id() > new_id);
  CHECK(tracker.state() == "tracking");
}

// 1v1 不退化：多候选中仍只按 score 选一个、只返回 1 个 Target、不启用兵种优先级；
// temp_lost 保持原行为，丢失后按原逻辑重新捕获。
void test_tracker_1v1_single_target()
{
  tools::logger()->set_level(tools::LogLevel::warn);
  // 显式配置 1v1 + 优先级映射：验证 1v1 虽然加载了映射，但选目标仍只看 score。
  TempTrackerConfig config(
    "1v1_single_target", tracker_test_yaml("1v1", 3, 15, kDefaultPriorityYaml));
  CHECK(config.ok);
  auto_aim::Tracker tracker(config.path.string());
  CHECK(!tracker.multi_target());

  // 1v1 不按兵种优先级：重装 one 离图像中心近（score 更好），步兵 two 偏离中心。
  const auto_aim::Armor heavy = tracker_armor(
    auto_aim::one, auto_aim::big, {3.0, -0.7, 0.2}, {720.0f, 540.0f});
  const auto_aim::Armor infantry = tracker_armor(
    auto_aim::two, auto_aim::small, {3.0, 0.7, 0.2}, {1100.0f, 540.0f});

  auto t = SteadyClock::now();
  auto step = [&](const std::list<auto_aim::Armor> & armors) {
    auto targets = tracker.track(armors, t, kTrackerImageSize);
    t += kTrackerFrameDt;
    return targets;
  };

  // 0..1：候选累计中，无目标。
  auto targets = step({heavy, infantry});
  CHECK(targets.empty());
  CHECK(tracker.state() == "lost");
  CHECK(tracker.track_count() == 0);
  CHECK(tracker.selected_track_id() == -1);
  CHECK(tracker.tracks().empty());
  targets = step({heavy, infantry});
  CHECK(targets.empty());
  CHECK(tracker.track_count() == 0);

  // 2：连续 3 帧后锁定重装（只按 score；步兵优先级更高但不参与 1v1 选择）。
  targets = step({heavy, infantry});
  CHECK(targets.size() == 1);
  CHECK(tracker.state() == "tracking");
  CHECK(tracker.track_count() == 1);
  CHECK(tracker.selected_track_id() == 1);
  {
    const auto infos = tracker.tracks();
    CHECK(infos.size() == 1);
    if (infos.size() == 1) {
      CHECK(infos[0].id == 1);
      CHECK(infos[0].selected);
      CHECK(infos[0].state == "tracking");
      CHECK(infos[0].name == "one");
      CHECK(infos[0].priority == 1);
      CHECK(infos[0].priority_group == "heavy");
      CHECK(infos[0].updated);
    }
  }
  CHECK(tracker.tracked_armor() != nullptr);
  if (tracker.tracked_armor() != nullptr) {
    CHECK(tracker.tracked_armor()->name == auto_aim::one);
  }
  CHECK_NEAR(targets.front().xyz()[1], -0.7, 1e-6);

  // 3..10：第二个目标持续存在，1v1 仍只返回 1 个 Target、只维护 1 条轨迹、不切换。
  for (int f = 0; f < 8; ++f) {
    targets = step({heavy, infantry});
    CHECK(targets.size() == 1);
    CHECK(tracker.track_count() == 1);
    CHECK(tracker.selected_track_id() == 1);
    CHECK(tracker.tracks().size() == 1);
    CHECK_NEAR(targets.front().xyz()[1], -0.7, 1e-6);
  }

  // 11..25：重装消失 15 帧、步兵仍在；1v1 保持重装 temp_lost（只控制不开火），不切到步兵。
  for (int f = 0; f < 15; ++f) {
    targets = step({infantry});
    CHECK(targets.size() == 1);
    CHECK(tracker.state() == "temp_lost");
    CHECK(tracker.track_count() == 1);
    CHECK(tracker.selected_track_id() == 1);
    CHECK_NEAR(targets.front().xyz()[1], -0.7, 1e-6);
    CHECK(!targets.front().updated());
    CHECK(tracker.tracked_armor() != nullptr);
  }

  // 第 16 帧丢失：删除目标，本帧返回空。
  targets = step({infantry});
  CHECK(targets.empty());
  CHECK(tracker.state() == "lost");
  CHECK(tracker.track_count() == 0);
  CHECK(tracker.selected_track_id() == -1);
  CHECK(tracker.tracked_armor() == nullptr);
  CHECK(tracker.tracks().empty());

  // 重新捕获步兵：再连续 3 帧。
  targets = step({infantry});
  CHECK(targets.empty());
  targets = step({infantry});
  CHECK(targets.empty());
  targets = step({infantry});
  CHECK(targets.size() == 1);
  CHECK(tracker.state() == "tracking");
  CHECK(tracker.track_count() == 1);
  CHECK(tracker.selected_track_id() == 1);
  CHECK(tracker.tracked_armor() != nullptr);
  if (tracker.tracked_armor() != nullptr) {
    CHECK(tracker.tracked_armor()->name == auto_aim::two);
  }
  CHECK_NEAR(targets.front().xyz()[1], 0.7, 1e-6);
  CHECK(targets.front().updated());
}

// 配置可调：用临时 yaml 覆盖 target_priority（two 归重装、three 归步兵、five 未映射）、
// min_detect_count/max_temp_lost_count/max_speed；并验证 diverged 轨迹删除。
void test_tracker_priority_config_override()
{
  tools::logger()->set_level(tools::LogLevel::warn);
  // 顺带覆盖数字写法（"2" -> two）与名称写法混用。
  const char * const custom_priority_yaml =
    "  target_priority:\n"
    "    infantry: [three]\n"
    "    sentry: [sentry]\n"
    "    heavy: [one, 2]\n";
  TempTrackerConfig config(
    "3v3_priority_override", tracker_test_yaml("3v3", 2, 3, custom_priority_yaml, 0.5));
  CHECK(config.ok);
  CHECK(std::filesystem::exists(config.path));

  // 覆盖后的映射：two=heavy(1)、three=infantry(3)、five=unknown(0)。
  // 注意 five 与 two 的 score 都比 three 好；若配置未生效（默认映射），
  // two/three/five 都会是步兵，结果会选 score 最好的 two。
  const auto_aim::Armor two_heavy = tracker_armor(
    auto_aim::two, auto_aim::small, {3.0, -0.7, 0.2}, {720.0f, 540.0f});
  const auto_aim::Armor three_infantry = tracker_armor(
    auto_aim::three, auto_aim::small, {3.0, 0.7, 0.2}, {1100.0f, 540.0f});
  const auto_aim::Armor five_unknown = tracker_armor(
    auto_aim::five, auto_aim::small, {3.0, -1.9, 0.2}, {730.0f, 540.0f});

  auto_aim::Tracker tracker(config.path.string());
  CHECK(tracker.multi_target());
  auto t = SteadyClock::now();
  auto step = [&](const std::list<auto_aim::Armor> & armors) {
    auto targets = tracker.track(armors, t, kTrackerImageSize);
    t += kTrackerFrameDt;
    return targets;
  };

  // min_detect_count=2：第 1 帧 tentative，第 2 帧全部确认 tracking。
  auto targets = step({two_heavy, three_infantry, five_unknown});
  CHECK(targets.empty());
  CHECK(tracker.track_count() == 3);
  CHECK(tracker.selected_track_id() == -1);
  targets = step({two_heavy, three_infantry, five_unknown});
  CHECK(targets.size() == 3);
  CHECK(tracker.state() == "tracking");
  const int three_id = tracker.selected_track_id();
  CHECK(three_id >= 0);
  CHECK_NEAR(targets.front().xyz()[1], 0.7, 1e-6);
  {
    const auto infos = tracker.tracks();
    const auto * three_info = track_info_by_name(infos, "three");
    const auto * two_info = track_info_by_name(infos, "two");
    const auto * five_info = track_info_by_name(infos, "five");
    CHECK(three_info != nullptr);
    CHECK(two_info != nullptr);
    CHECK(five_info != nullptr);
    if (three_info != nullptr && two_info != nullptr && five_info != nullptr) {
      CHECK(three_info->selected);
      CHECK(three_info->priority == 3);
      CHECK(three_info->priority_group == "infantry");
      CHECK(two_info->priority == 1);
      CHECK(two_info->priority_group == "heavy");
      CHECK(five_info->priority == 0);
      CHECK(five_info->priority_group == "unknown");
      CHECK(three_info->score > two_info->score);  // 覆盖后的优先级压过 score
      CHECK(three_info->score > five_info->score);
    }
  }
  // 返回顺序：选中 three 在最前，其后按优先级 two(heavy) -> five(unknown)。
  {
    auto it = targets.begin();
    CHECK_NEAR(it->xyz()[1], 0.7, 1e-6);
    ++it;
    CHECK_NEAR(it->xyz()[1], -0.7, 1e-6);
    ++it;
    CHECK_NEAR(it->xyz()[1], -1.9, 1e-6);
  }

  // max_temp_lost_count=3：three 消失 3 帧内保持 temp_lost 选中，第 4 帧删除后重选 two(heavy)。
  for (int f = 0; f < 3; ++f) {
    targets = step({two_heavy, five_unknown});
    CHECK(targets.size() == 3);
    CHECK(tracker.state() == "temp_lost");
    CHECK(tracker.selected_track_id() == three_id);
  }
  targets = step({two_heavy, five_unknown});
  CHECK(targets.size() == 2);
  CHECK(tracker.state() == "tracking");
  const int two_id = tracker.selected_track_id();
  CHECK(two_id >= 0);
  CHECK(two_id != three_id);
  CHECK(tracker.track_count() == 2);
  CHECK_NEAR(targets.front().xyz()[1], -0.7, 1e-6);
  {
    const auto infos = tracker.tracks();
    const auto * two_info = track_info_by_id(infos, two_id);
    CHECK(two_info != nullptr);
    if (two_info != nullptr) {
      CHECK(two_info->name == "two");
      CHECK(two_info->priority == 1);
      CHECK(two_info->selected);
    }
  }

  // diverged 删除：同一配置 max_speed=0.5；目标位置在关联门限内突然跳 0.2 m，
  // EKF 速度估计发散超过 max_speed，轨迹被删除。
  {
    auto_aim::Tracker divergence_tracker(config.path.string());
    const auto base = tracker_armor(
      auto_aim::two, auto_aim::small, {3.0, 0.0, 0.2}, {720.0f, 540.0f});
    const auto jumped = tracker_armor(
      auto_aim::two, auto_aim::small, {3.2, 0.0, 0.2}, {720.0f, 540.0f});
    auto dt = SteadyClock::now();
    auto div_step = [&](const std::list<auto_aim::Armor> & armors) {
      auto out = divergence_tracker.track(armors, dt, kTrackerImageSize);
      dt += kTrackerFrameDt;
      return out;
    };

    targets = div_step({base});  // tentative 1
    CHECK(targets.empty());
    targets = div_step({base});  // tracking 2
    CHECK(targets.size() == 1);
    const int old_id = divergence_tracker.selected_track_id();
    CHECK(old_id >= 0);

    targets = div_step({jumped});  // 跳变 -> diverged -> 删除
    CHECK(targets.empty());
    CHECK(divergence_tracker.state() == "lost");
    CHECK(divergence_tracker.selected_track_id() == -1);
    CHECK(divergence_tracker.track_count() == 0);
    CHECK(divergence_tracker.tracks().empty());

    targets = div_step({jumped});  // 下一帧重新建 tentative
    CHECK(targets.empty());
    CHECK(divergence_tracker.track_count() == 1);
    CHECK(divergence_tracker.selected_track_id() == -1);
    {
      const auto infos = divergence_tracker.tracks();
      CHECK(infos.size() == 1);
      if (infos.size() == 1) {
        CHECK(infos[0].state == "tentative");
        CHECK(infos[0].id > old_id);
      }
    }
    targets = div_step({jumped});  // 第 2 帧确认 tracking
    CHECK(targets.size() == 1);
    CHECK(divergence_tracker.selected_track_id() > old_id);
    CHECK(divergence_tracker.state() == "tracking");
  }
}
// ============================================================================
// Aimer：temp_lost 期间默认不做陈旧速度外推（保持 last_update 瞄准点）；
// 显式打开 temp_lost_lead 时才允许继续预测。用 sentry_hik.yaml 的 Aimer/车辆配置。
// ============================================================================
void test_aimer_temp_lost_hold()
{
  tools::logger()->set_level(tools::LogLevel::warn);
  const std::string config_path = std::string(YC_SOURCE_DIR) + "/configs/sentry_hik.yaml";
  auto_aim::Transform transform(config_path);
  transform.set_gimbal_angles(0.0, 0.0);
  io::GimbalState state;
  state.bullet_speed = 25.0;

  const double radius = 0.18;
  const double w = 2.5;
  const double phase0 = CV_PI;
  const cv::Vec3d center0(4.0, 0.0, 0.2);
  const cv::Vec3d velocity(0.0, 1.5, 0.0);  // 横向平移，制造 >max_lead 的陈旧外推
  auto_aim::VehicleParams vp;
  vp.aim_plate_mode = auto_aim::AimPlateMode::tracked;
  auto_aim::Target target(vp);

  const auto now = SteadyClock::now();
  const auto t0 = now - std::chrono::milliseconds(1800);
  const auto frame_dt = std::chrono::milliseconds(25);
  auto last = t0;
  for (int i = 0; i < 40; ++i) {
    const auto ts = t0 + frame_dt * i;
    const double rel = std::chrono::duration<double>(ts - t0).count();
    const cv::Vec3d center = center0 + velocity * rel;
    const double phase = phase0 + w * rel;
    int best_k = 0;
    double best_vis = -2.0;
    for (int k = 0; k < 4; ++k) {
      const double vis = ring_visibility(center, radius, phase + k * CV_PI / 2.0);
      if (vis > best_vis) {
        best_vis = vis;
        best_k = k;
      }
    }
    const auto armor = ring_armor(center, radius, phase, best_k);
    auto_aim::VehicleMeasurement m;
    m.xyz_in_world = armor.xyz_in_world;
    m.normal_yaw_in_world = armor.normal_yaw_in_world;
    m.normal_yaw_valid = armor.normal_yaw_valid;
    m.type = armor.type;
    if (i == 0) {
      CHECK(target.init_vehicle(m, ts, best_k));
    } else {
      const auto match =
        target.match_plate(m, ts, 0.45, tools::deg2rad(60.0));
      CHECK(match.plate >= 0);
      if (match.plate >= 0) {
        const auto updated = target.update_vehicle(m, ts, match.plate, true);
        CHECK(updated.accepted);
      }
    }
    last = ts;
  }
  CHECK(target.vehicle_mode());
  CHECK(target.vehicle_state().yaw_rate > 1.5);
  CHECK(target.last_update() == last);
  target.clear_updated();
  CHECK(!target.updated());

  const auto held = target.predicted_aim_xyz(target.last_update());
  const double held_yaw = std::atan2(held[1], held[0]);
  const auto extrap = target.predicted_aim_xyz(SteadyClock::now());
  const double extrap_yaw = std::atan2(extrap[1], extrap[0]);
  const double held_vs_extrap = std::abs(tools::limit_rad(extrap_yaw - held_yaw));
  CHECK(held_vs_extrap > 0.10);
  CHECK(cv::norm(extrap - held) > 0.8);

  // 默认 temp_lost_lead=false：命令保持 last_update 瞄准点，不随陈旧 EKF 速度外推。
  auto_aim::Aimer aimer(config_path);
  const io::Command held_cmd = aimer.aim({target}, state, transform);
  CHECK(held_cmd.control);
  CHECK(!held_cmd.fire);
  CHECK(std::abs(tools::limit_rad(held_cmd.yaw - held_yaw)) < 0.08);
  CHECK(std::abs(tools::limit_rad(held_cmd.yaw - extrap_yaw)) > 0.10);

  // 显式打开 temp_lost_lead=true：命令应朝外推方向移动（仍受 max_lead 限幅、禁火）。
  std::ifstream in(config_path);
  std::stringstream buffer;
  buffer << in.rdbuf();
  std::string yaml = buffer.str();
  const std::string key = "temp_lost_lead: false";
  const auto pos = yaml.find(key);
  CHECK(pos != std::string::npos);
  if (pos != std::string::npos) {
    yaml.replace(pos, key.size(), "temp_lost_lead: true");
    TempTrackerConfig temp("aimer_temp_lost_lead", yaml);
    CHECK(temp.ok);
    auto_aim::Aimer lead_aimer(temp.path.string());
    const io::Command lead_cmd = lead_aimer.aim({target}, state, transform);
    CHECK(lead_cmd.control);
    CHECK(!lead_cmd.fire);
    CHECK(std::abs(tools::limit_rad(lead_cmd.yaw - held_yaw)) > 0.08);
  }
}

// ============================================================================
// vehicle 11 维整车模型：旋转环跟踪 / 类型候选 / 多板同帧 / 遮挡恢复
// ============================================================================
void test_tracker_vehicle_ring_convergence()
{
  tools::logger()->set_level(tools::LogLevel::warn);
  const double fps = 40.0;
  const double radius = 0.18;
  const double w = 2.5;
  const double phase0 = CV_PI;  // 近侧板外法向朝 -x（指向相机/云台原点）
  const cv::Vec3d center0(2.0, 0.0, 0.2);
  const cv::Vec3d center_vel(0.5, -0.3, 0.0);
  const auto frame_dt = std::chrono::microseconds(static_cast<int>(1e6 / fps));

  auto run = [&](const cv::Vec3d & velocity, const char * name) {
    TempTrackerConfig config(name, tracker_vehicle_test_yaml());
    CHECK(config.ok);
    auto_aim::Tracker tracker(config.path.string());
    auto t = SteadyClock::now();
    std::list<auto_aim::Target> targets;
    const int frames = static_cast<int>(fps * 4.0);
    for (int i = 0; i < frames; ++i) {
      const double ts = static_cast<double>(i) / fps;
      const cv::Vec3d center = center0 + velocity * ts;
      const double phase = phase0 + w * ts;
      int best_k = 0;
      double best_vis = -2.0;
      for (int k = 0; k < 4; ++k) {
        const double vis = ring_visibility(center, radius, phase + k * CV_PI / 2.0);
        if (vis > best_vis) {
          best_vis = vis;
          best_k = k;
        }
      }
      targets = tracker.track(
        {ring_armor(center, radius, phase, best_k)}, t, kTrackerImageSize);
      t += frame_dt;
    }
    const auto infos = tracker.tracks();
    CHECK(infos.size() == 1);
    if (infos.size() != 1) return;
    const auto & ti = infos.front();
    CHECK(ti.vehicle);
    CHECK(ti.state == "tracking");
    CHECK(ti.armor_count == 4);
    CHECK(ti.armor_centers.size() == 4);
    CHECK(ti.selected_armor >= 0 && ti.selected_armor < 4);
    CHECK_NEAR(ti.vehicle_yaw_rate, w, 0.25);
    CHECK_NEAR(ti.vehicle_radius, radius, 0.02);
    CHECK_NEAR(ti.vehicle_center[0], center0[0] + velocity[0] * 4.0, 0.08);
    CHECK_NEAR(ti.vehicle_center[1], center0[1] + velocity[1] * 4.0, 0.08);
    CHECK_NEAR(ti.vehicle_center[2], center0[2], 0.05);
    if (cv::norm(velocity) > 0.1) {
      CHECK_NEAR(ti.target.vehicle_velocity()[0], velocity[0], 0.2);
      CHECK_NEAR(ti.target.vehicle_velocity()[1], velocity[1], 0.2);
    }
    CHECK(targets.size() == 1);
    if (!targets.empty()) {
      const double dt = 0.1;
      const double future_phase = phase0 + w * 4.0 + w * dt;
      const int k = ti.selected_armor;
      const double yaw = future_phase + k * CV_PI / 2.0;
      const cv::Vec3d c_future = center0 + velocity * (4.0 + dt);
      const cv::Vec3d true_p(
        c_future[0] + radius * std::cos(yaw), c_future[1] + radius * std::sin(yaw),
        c_future[2]);
      const cv::Vec3d pred = targets.front().predicted_xyz(t + std::chrono::milliseconds(100));
      CHECK(cv::norm(pred - true_p) < 0.04);
    }
  };

  run(cv::Vec3d(0.0, 0.0, 0.0), "vehicle_ring_static_center");
  run(center_vel, "vehicle_ring_moving_center");
}

void test_tracker_vehicle_type_candidates()
{
  tools::logger()->set_level(tools::LogLevel::warn);
  const double fps = 40.0;
  const double radius = 0.18;
  const double w = -2.5;  // 反向自转，验证 w 符号
  const double phase0 = CV_PI;
  const cv::Vec3d center(2.0, 0.0, 0.2);
  const auto frame_dt = std::chrono::microseconds(static_cast<int>(1e6 / fps));

  TempTrackerConfig config("vehicle_type_variants", tracker_vehicle_test_yaml());
  CHECK(config.ok);
  auto_aim::Tracker tracker(config.path.string());
  auto t = SteadyClock::now();
  std::list<auto_aim::Target> targets;
  const int frames = static_cast<int>(fps * 3.5);
  for (int i = 0; i < frames; ++i) {
    const double ts = static_cast<double>(i) / fps;
    const double phase = phase0 + w * ts;
    int best_k = 0;
    double best_vis = -2.0;
    for (int k = 0; k < 4; ++k) {
      const double vis = ring_visibility(center, radius, phase + k * CV_PI / 2.0);
      if (vis > best_vis) {
        best_vis = vis;
        best_k = k;
      }
    }
    // 前 20 帧 detector 正常；之后隔帧误报 big（主解尺度也被放大），但 Solver 候选里
    // 同时带正确 small 解，Tracker 应靠类型一致性/候选继续用 small 解，不拆出幽灵轨迹。
    const auto reported = (i < 20 || i % 2 == 0) ? auto_aim::small : auto_aim::big;
    targets = tracker.track(
      {ring_armor(center, radius, phase, best_k, reported, true)}, t, kTrackerImageSize);
    t += frame_dt;
  }
  const auto infos = tracker.tracks();
  CHECK(infos.size() == 1);
  if (infos.size() != 1) return;
  const auto & ti = infos.front();
  CHECK(ti.state == "tracking");
  CHECK(ti.armor_type == auto_aim::small);
  CHECK_NEAR(ti.vehicle_yaw_rate, w, 0.3);
  CHECK_NEAR(ti.vehicle_radius, radius, 0.02);
  CHECK_NEAR(ti.vehicle_center[0], center[0], 0.06);
  CHECK(ti.target.distance() < 2.2);
  CHECK(targets.size() == 1);
}

void test_tracker_vehicle_quality_gates()
{
  tools::logger()->set_level(tools::LogLevel::warn);
  const double fps = 40.0;
  const double radius = 0.18;
  const cv::Vec3d center(2.0, 0.0, 0.2);
  const auto frame_dt = std::chrono::microseconds(static_cast<int>(1e6 / fps));

  TempTrackerConfig config("vehicle_quality_gates", tracker_vehicle_test_yaml());
  CHECK(config.ok);
  auto_aim::Tracker tracker(config.path.string());
  auto t = SteadyClock::now();
  for (int i = 0; i < 40; ++i) {
    tracker.track({ring_armor(center, radius, CV_PI, 0)}, t, kTrackerImageSize);
    t += frame_dt;
  }
  const int track_id = tracker.selected_track_id();
  CHECK(track_id >= 0);
  CHECK(tracker.track_count() == 1);
  CHECK(tracker.state() == "tracking");
  const double base_distance = tracker.tracks().front().target.distance();
  CHECK_NEAR(base_distance, center[0] - radius, 0.05);

  // 1) 跨板误配过滤：一块 ratio 超限（3.9）的“超宽板”靠近镜头（0.9 m 车心，
  //    离主车 >0.8 m 不会被离群抑制），应因 ratio 门限被丢弃，不生成幽灵轨迹。
  auto ghost = ring_armor(cv::Vec3d(0.9, 0.0, 0.2), radius, CV_PI, 0);
  ghost.ratio = 3.9;
  ghost.reprojection_error = 3.5;
  for (auto & pose : ghost.pose_variants) pose.reprojection_error = 3.5;
  const auto good = ring_armor(center, radius, CV_PI, 0);
  tracker.track({good, ghost}, t, kTrackerImageSize);
  t += frame_dt;
  CHECK(tracker.track_count() == 1);
  CHECK(tracker.selected_track_id() == track_id);
  CHECK(tracker.state() == "tracking");
  CHECK_NEAR(tracker.tracks().front().target.distance(), base_distance, 0.08);

  // 1b) 地面反光过滤：同一 x/y、ratio 正常但 z 明显偏低（-0.45 < min_plate_z=-0.30）
  //     的“倒影装甲板”应被丢弃，不建立新轨迹、不拖偏真目标。
  auto reflection = ring_armor(
    cv::Vec3d(center[0], center[1], center[2] - 0.65), radius, CV_PI, 0);
  reflection.ratio = 2.5;
  reflection.reprojection_error = 0.6;
  for (auto & pose : reflection.pose_variants) pose.reprojection_error = 0.6;
  tracker.track({good, reflection}, t, kTrackerImageSize);
  t += frame_dt;
  CHECK(tracker.track_count() == 1);
  CHECK(tracker.selected_track_id() == track_id);
  CHECK(tracker.state() == "tracking");
  CHECK_NEAR(tracker.tracks().front().target.distance(), base_distance, 0.08);

  // 2) temp_lost 恢复质量门：连续丢 3 帧进入 temp_lost 后，一块位置/法向看似
  //    合理但重投影很差（5 px > 2.5 px）的观测不能把状态拖走；随后好观测应
  //    在同一 track 上恢复 tracking。
  for (int i = 0; i < 3; ++i) {
    tracker.track({}, t, kTrackerImageSize);
    t += frame_dt;
  }
  CHECK(tracker.state() == "temp_lost");
  CHECK(tracker.selected_track_id() == track_id);

  auto bad = ring_armor(center, radius, CV_PI, 0);
  bad.ratio = 2.8;
  bad.reprojection_error = 5.0;
  for (auto & pose : bad.pose_variants) pose.reprojection_error = 5.0;
  const auto bad_targets = tracker.track({bad}, t, kTrackerImageSize);
  t += frame_dt;
  CHECK(tracker.state() == "temp_lost");
  CHECK(tracker.selected_track_id() == track_id);
  CHECK(!bad_targets.empty());
  if (!bad_targets.empty()) CHECK(!bad_targets.front().updated());
  CHECK_NEAR(tracker.tracks().front().target.distance(), base_distance, 0.08);

  tracker.track({ring_armor(center, radius, CV_PI, 0)}, t, kTrackerImageSize);
  t += frame_dt;
  CHECK(tracker.state() == "tracking");
  CHECK(tracker.selected_track_id() == track_id);
  CHECK(tracker.track_count() == 1);
}

void test_tracker_vehicle_multiplate_and_occlusion()
{
  tools::logger()->set_level(tools::LogLevel::warn);
  const double fps = 40.0;
  const double radius = 0.18;
  const double w = 2.5;
  const double phase0 = CV_PI;
  const cv::Vec3d center(2.0, 0.0, 0.2);
  const auto frame_dt = std::chrono::microseconds(static_cast<int>(1e6 / fps));

  TempTrackerConfig config("vehicle_occlusion", tracker_vehicle_test_yaml(3, 15, 0.35));
  CHECK(config.ok);
  auto_aim::Tracker tracker(config.path.string());
  auto t = SteadyClock::now();

  auto visible_armors = [&](double ts, int count) {
    const double phase = phase0 + w * ts;
    std::vector<std::pair<double, int>> ranked;
    for (int k = 0; k < 4; ++k) {
      ranked.emplace_back(ring_visibility(center, radius, phase + k * CV_PI / 2.0), k);
    }
    std::sort(ranked.begin(), ranked.end(), [](const auto & a, const auto & b) {
      return a.first > b.first;
    });
    std::list<auto_aim::Armor> armors;
    for (int j = 0; j < count && j < static_cast<int>(ranked.size()); ++j) {
      armors.push_back(ring_armor(center, radius, phase, ranked[static_cast<std::size_t>(j)].second));
    }
    return armors;
  };

  std::list<auto_aim::Target> targets;
  for (int i = 0; i < 80; ++i) {
    targets = tracker.track(visible_armors(i / fps, 2), t, kTrackerImageSize);
    t += frame_dt;
  }
  // 两板同时可见也必须合并为一条车辆轨迹。
  CHECK(tracker.track_count() == 1);
  CHECK(targets.size() == 1);
  const int track_id = tracker.selected_track_id();
  CHECK(track_id >= 0);
  CHECK(tracker.state() == "tracking");

  // 短遮挡：5 帧（0.125 s）内保持 temp_lost、不再 updated，但同一 track 保留。
  for (int i = 0; i < 5; ++i) {
    targets = tracker.track({}, t, kTrackerImageSize);
    t += frame_dt;
  }
  CHECK(tracker.track_count() == 1);
  CHECK(tracker.selected_track_id() == track_id);
  CHECK(tracker.state() == "temp_lost");
  CHECK(targets.size() == 1);
  if (!targets.empty()) CHECK(!targets.front().updated());

  // 恢复：同一 track 恢复 tracking。
  for (int i = 0; i < 10; ++i) {
    targets = tracker.track(visible_armors(4.0 + i / fps, 1), t, kTrackerImageSize);
    t += frame_dt;
  }
  CHECK(tracker.track_count() == 1);
  CHECK(tracker.selected_track_id() == track_id);
  CHECK(tracker.state() == "tracking");

  // 长遮挡：超过 lost_timeout_s=0.35 s（约 15 帧）后删除轨迹。
  for (int i = 0; i < 20; ++i) {
    targets = tracker.track({}, t, kTrackerImageSize);
    t += frame_dt;
  }
  CHECK(targets.empty());
  CHECK(tracker.track_count() == 0);
  CHECK(tracker.state() == "lost");
}
using auto_aim::blue;
using auto_aim::Color;
using auto_aim::Lightbar;
using auto_aim::red;
using auto_aim::ReflectionSuppressionParams;
using auto_aim::suppress_reflection_lightbars;

Lightbar make_test_lightbar(
  float x, float y, double length, Color color = auto_aim::blue, double angle = CV_PI / 2.0)
{
  Lightbar bar;
  bar.center = cv::Point2f(x, y);
  bar.length = length;
  bar.width = 10.0;
  bar.ratio = length / bar.width;
  bar.angle = angle;
  bar.color = color;
  bar.top = cv::Point2f(
    x - static_cast<float>(std::cos(angle) * length * 0.5),
    y - static_cast<float>(std::sin(angle) * length * 0.5));
  bar.bottom = cv::Point2f(
    x + static_cast<float>(std::cos(angle) * length * 0.5),
    y + static_cast<float>(std::sin(angle) * length * 0.5));
  bar.top2bottom = bar.bottom - bar.top;
  return bar;
}

std::size_t count_bars_below(const std::list<Lightbar> & bars, float y)
{
  return static_cast<std::size_t>(
    std::count_if(bars.begin(), bars.end(), [&](const Lightbar & b) { return b.center.y > y; }));
}

void test_reflection_suppression()
{
  ReflectionSuppressionParams params;
  params.enabled = true;

  // 1) 典型单目标：4 根真灯条 + 4 根下方反光；应只删下方 4 根。
  {
    std::list<Lightbar> bars;
    for (float x : {500.0f, 560.0f, 700.0f, 760.0f}) {
      bars.push_back(make_test_lightbar(x, 350.0f, 55.0));
    }
    for (float x : {500.0f, 560.0f, 700.0f, 760.0f}) {
      bars.push_back(make_test_lightbar(x + 3.0f, 550.0f, 45.0));
    }
    const std::size_t removed = suppress_reflection_lightbars(bars, params);
    CHECK(removed == 4);
    CHECK(bars.size() == 4);
    CHECK(count_bars_below(bars, 450.0f) == 0);
  }

  // 2) 关闭开关：不删除任何灯条。
  {
    params.enabled = false;
    std::list<Lightbar> bars;
    bars.push_back(make_test_lightbar(100.0f, 300.0f, 60.0));
    bars.push_back(make_test_lightbar(103.0f, 500.0f, 48.0));
    CHECK(suppress_reflection_lightbars(bars, params) == 0);
    CHECK(bars.size() == 2);
    params.enabled = true;
  }

  // 3) 不水平对齐（普通上下位置关系，不是镜像）：不删。
  {
    std::list<Lightbar> bars;
    bars.push_back(make_test_lightbar(100.0f, 300.0f, 60.0));
    bars.push_back(make_test_lightbar(150.0f, 500.0f, 48.0));
    CHECK(suppress_reflection_lightbars(bars, params) == 0);
    CHECK(bars.size() == 2);
  }

  // 4) 下方灯条更长 / 更短 / 垂直间距过近或过远：不删。
  {
    std::list<Lightbar> too_long;
    too_long.push_back(make_test_lightbar(100.0f, 300.0f, 60.0));
    too_long.push_back(make_test_lightbar(102.0f, 500.0f, 75.0));  // 1.25x
    CHECK(suppress_reflection_lightbars(too_long, params) == 0);

    std::list<Lightbar> too_short;
    too_short.push_back(make_test_lightbar(100.0f, 300.0f, 60.0));
    too_short.push_back(make_test_lightbar(102.0f, 500.0f, 20.0));  // 0.33x
    CHECK(suppress_reflection_lightbars(too_short, params) == 0);

    std::list<Lightbar> too_close;
    too_close.push_back(make_test_lightbar(100.0f, 300.0f, 60.0));
    too_close.push_back(make_test_lightbar(102.0f, 330.0f, 50.0));  // dy=30=0.5L
    CHECK(suppress_reflection_lightbars(too_close, params) == 0);

    std::list<Lightbar> too_far;
    too_far.push_back(make_test_lightbar(100.0f, 300.0f, 60.0));
    too_far.push_back(make_test_lightbar(102.0f, 800.0f, 50.0));  // dy=500=8.3L
    CHECK(suppress_reflection_lightbars(too_far, params) == 0);
  }

  // 5) 不同颜色 / 明显不平行（真实结构或非反光）：不删。
  {
    std::list<Lightbar> diff_color;
    diff_color.push_back(make_test_lightbar(100.0f, 300.0f, 60.0, blue));
    diff_color.push_back(make_test_lightbar(102.0f, 500.0f, 48.0, red));
    CHECK(suppress_reflection_lightbars(diff_color, params) == 0);

    std::list<Lightbar> diff_angle;
    diff_angle.push_back(make_test_lightbar(100.0f, 300.0f, 60.0, blue, CV_PI / 2.0));
    diff_angle.push_back(make_test_lightbar(102.0f, 500.0f, 48.0, blue, CV_PI / 2.0 + 0.6));
    CHECK(suppress_reflection_lightbars(diff_angle, params) == 0);
  }

  // 6) 两根上下对齐的真实灯条（例如多层结构）在参数内也会按“下方反光”处理；
  //    这是本启发式的已知取舍，需要靠 gap/length 参数在场地复核。
  {
    std::list<Lightbar> bars;
    bars.push_back(make_test_lightbar(200.0f, 400.0f, 60.0));
    bars.push_back(make_test_lightbar(202.0f, 600.0f, 48.0));
    CHECK(suppress_reflection_lightbars(bars, params) == 1);
    CHECK(bars.size() == 1);
    CHECK(bars.front().center.y < 450.0f);
  }
}
}  // namespace

int main()
{
  std::printf("=== unit_test ===\n");
  test_format();
  test_yaml();
  test_configs();
  test_camera_orientation();
  test_math();
  test_trajectory();
  test_trajectory_drag();
  test_atmosphere();
  test_crc();
  test_ekf();
  test_transform();
  test_version();
  test_tracker_3v3_default_priority_assumptions();
  test_tracker_3v3_dual_targets();
  test_tracker_3v3_priority_switch();
  test_tracker_3v3_same_priority_hysteresis();
  test_tracker_3v3_crossing();
  test_tracker_3v3_occlusion_recovery();
  test_tracker_3v3_reselect_after_loss();
  test_tracker_3v3_unknown_fallback();
  test_tracker_3v3_dt_reset();
  test_tracker_1v1_single_target();
  test_tracker_priority_config_override();
  test_aimer_temp_lost_hold();
  test_tracker_vehicle_ring_convergence();
  test_tracker_vehicle_type_candidates();
  test_tracker_vehicle_quality_gates();
  test_tracker_vehicle_multiplate_and_occlusion();
  test_reflection_suppression();

  if (failures == 0) {
    std::printf("=== unit_test PASS ===\n");
    return 0;
  }
  std::printf("=== unit_test FAIL: %d checks failed ===\n", failures);
  return 1;
}
