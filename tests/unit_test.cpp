// tests/unit_test.cpp — 数学/YAML/CRC/EKF/弹道/坐标变换单元测试
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "tasks/auto_aim/transform.hpp"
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
}  // namespace

int main()
{
  std::printf("=== unit_test ===\n");
  test_format();
  test_yaml();
  test_configs();
  test_math();
  test_trajectory();
  test_crc();
  test_ekf();
  test_transform();
  test_version();

  if (failures == 0) {
    std::printf("=== unit_test PASS ===\n");
    return 0;
  }
  std::printf("=== unit_test FAIL: %d checks failed ===\n", failures);
  return 1;
}
