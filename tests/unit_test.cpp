// tests/unit_test.cpp — 数学/YAML/CRC/EKF/弹道/坐标变换单元测试
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "tasks/auto_aim/transform.hpp"
#include "tools/atmosphere.hpp"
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

  for (const auto & name : {std::string("sentry.yaml"), std::string("sentry_hik.yaml")}) {
    const auto sentry = tools::load(base + "/configs/" + name);
    CHECK(sentry["gimbal"]["protocol"].as<std::string>() == "seasky");
    CHECK(sentry["gimbal"]["angle_mode"].as<std::string>() == "relative");
    CHECK(sentry["gimbal"]["link_timeout_ms"].as<int>() == 500);
    CHECK(sentry["imu"]["name"].as<std::string>() == "seasky");
    const auto R_gi = sentry["transform"]["R_gimbal2imubody"].as<std::vector<double>>();
    CHECK(R_gi.size() == 9);
    if (R_gi.size() == 9) {
      for (int i = 0; i < 9; ++i) {
        CHECK_NEAR(R_gi[static_cast<std::size_t>(i)], (i % 4 == 0) ? 1.0 : 0.0, 1e-12);
      }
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
}  // namespace

int main()
{
  std::printf("=== unit_test ===\n");
  test_format();
  test_yaml();
  test_configs();
  test_math();
  test_trajectory();
  test_trajectory_drag();
  test_atmosphere();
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
