// tests/solver_pose_test.cpp — Solver 位姿候选 + 板外法向 yaw 独立验证
//
// 独立测试：不依赖相机/串口/仓库 configs（临时 yaml 写到系统临时目录，析构删除）。
// 覆盖 Phase 1 测量侧能力：
//   1. 板外法向 yaw 约定/符号/±π：normal_yaw = wrap(atan2(-n_y, -n_x))
//      = wrap(ypr_in_world[0] + π)，其中 n = R_armor2world * [1,0,0] 是模型 +x
//      （对可见板面即视线方向）；同时验证近侧板（外法向朝相机）：
//      normal_yaw ≈ π + 视线方向，车心 = 板心 - r*外法向（比板心更远离相机）。
//   2. 主解兼容：pose_variants 默认 false/未配置时 solve 不填候选；主解字段与
//      直接 cv::solvePnP(IPPE) + solvePnPRefineLM 参考完全一致；normal_yaw 始终填写。
//   3. 候选：small/big × IPPE 双解 + LM，数量/排序/主解/字段/过滤/确定性/独立接口。
//   4. small/big 距离差异与误判场景：大板按 big 解 ≈2 m、按 small 解 ≈1.2 m；
//      小板 yaw+30° 时主解/镜像解与 big 错模型解；重投影阈值过滤与失败清理。
//   5. 性能：pose_variants 开关前后 solve 耗时（µs/次）。
//
// 独立编译（先在仓库根目录 cmake --build build，然后一行执行）：
//   g++ -std=c++17 -O2 -I. tests/solver_pose_test.cpp build/tasks/auto_aim/libauto_aim.a
//       build/tools/libtools.a $(pkg-config --cflags --libs opencv4) -lpthread
//       -o /tmp/solver_pose_test
// 运行（仓库根目录）：
//   /tmp/solver_pose_test
//
// 注：合成的相机内参/畸变/外参分别镜像 configs/sentry_test.yaml（理想外参）
//     与 configs/sentry.yaml（标定外参、含相机平移）；pose_variants 由临时 yaml 打开。

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/transform.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace
{
int failures = 0;
int checks = 0;

#define CHECK(condition)                                                       \
  do {                                                                         \
    ++checks;                                                                  \
    if (!(condition)) {                                                        \
      std::printf("  [FAIL] %s:%d: %s\n", __FILE__, __LINE__, #condition);     \
      ++failures;                                                              \
    }                                                                          \
  } while (false)

#define CHECK_NEAR(actual, expected, tolerance)                                \
  do {                                                                         \
    ++checks;                                                                  \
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

// 角度比较：先把差值归一化到 (-π, π]。
#define CHECK_ANGLE_NEAR(actual, expected, tolerance)                          \
  do {                                                                         \
    ++checks;                                                                  \
    const double check_actual = static_cast<double>(actual);                   \
    const double check_expected = static_cast<double>(expected);               \
    const double check_diff = tools::limit_rad(check_actual - check_expected); \
    if (std::abs(check_diff) > (tolerance)) {                                  \
      std::printf(                                                             \
        "  [FAIL] %s:%d: %s = %.6f rad, expected %.6f rad +/- %.6f (diff %.6f)\n", \
        __FILE__, __LINE__, #actual, check_actual, check_expected,             \
        static_cast<double>(tolerance), check_diff);                           \
      ++failures;                                                              \
    }                                                                          \
  } while (false)

double wrap_angle(double angle) { return tools::limit_rad(angle); }

constexpr double kLightbarLength = 0.056;
constexpr double kSmallWidth = 0.135;
constexpr double kBigWidth = 0.230;
constexpr double kDefaultMaxReprojPx = 20.0;

// 相机 + 外参（同时保存 yaml 写法和 OpenCV 对象，便于独立构造合成投影）。
struct TestCamera
{
  const char * name = "";
  std::vector<double> camera_matrix;
  std::vector<double> distort_coeffs;
  std::vector<double> R_camera2gimbal;
  std::vector<double> t_camera2gimbal;
  cv::Mat K;
  cv::Mat D;
  cv::Matx33d R_cam2gim;
  cv::Vec3d t_cam2gim;
};

TestCamera make_camera(
  const char * name, std::vector<double> camera_matrix, std::vector<double> distort_coeffs,
  std::vector<double> R_camera2gimbal, std::vector<double> t_camera2gimbal)
{
  TestCamera cam;
  cam.name = name;
  cam.camera_matrix = std::move(camera_matrix);
  cam.distort_coeffs = std::move(distort_coeffs);
  cam.R_camera2gimbal = std::move(R_camera2gimbal);
  cam.t_camera2gimbal = std::move(t_camera2gimbal);

  CHECK(cam.camera_matrix.size() == 9);
  CHECK(cam.distort_coeffs.size() == 5);
  CHECK(cam.R_camera2gimbal.size() == 9);
  CHECK(cam.t_camera2gimbal.size() == 3);

  cam.K = cv::Mat(3, 3, CV_64F);
  for (int i = 0; i < 9; ++i) {
    cam.K.at<double>(i / 3, i % 3) = cam.camera_matrix[static_cast<std::size_t>(i)];
  }
  cam.D = cv::Mat(1, 5, CV_64F);
  for (int i = 0; i < 5; ++i) {
    cam.D.at<double>(0, i) = cam.distort_coeffs[static_cast<std::size_t>(i)];
  }
  const auto & r = cam.R_camera2gimbal;
  cam.R_cam2gim = cv::Matx33d(
    r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8]);
  cam.t_cam2gim = cv::Vec3d(
    cam.t_camera2gimbal[0], cam.t_camera2gimbal[1], cam.t_camera2gimbal[2]);
  return cam;
}

// configs/sentry_test.yaml：海康新相机内参 + 理想轴线占位外参（t=0）。
TestCamera sentry_test_camera()
{
  return make_camera(
    "sentry_test",
    {1829.3433007053247, 0, 756.68098171218298, 0, 1814.4614656512711, 481.71788011864578, 0, 0,
     1},
    {-0.05336895472989342, 0.15314047353023477, -0.0053057015177704848,
     -0.0012042742870273305, 0},
    {0, 0, 1, -1, 0, 0, 0, -1, 0}, {0, 0, 0});
}

// configs/sentry.yaml：标定外参（非理想旋转 + 相机安装平移），用于验证外参路径。
TestCamera calibrated_camera()
{
  return make_camera(
    "calibrated",
    {1818.3669452465165, 0, 751.06226574703498, 0, 1822.494494078506, 530.43671556112133, 0, 0,
     1},
    {-0.077944626599568856, 0.15447826031486889, -0.0025714394278524674,
     0.00083016311301273629, 0},
    {-0.0083195760046954614, 0.010498791137270739, 0.99991027599468041,
     -0.99960756138647755, -0.026835747568381807, -0.0080352891314148939,
     0.026748978935305992, -0.99958472279097077, 0.010717933047771133},
    {0.094969301833534511, 0.095006290298006682, 0.050987066291756609});
}

std::string make_config_yaml(
  const TestCamera & cam, bool include_pose_variants_key, bool pose_variants,
  double max_reprojection_error_px = kDefaultMaxReprojPx, bool refine_pnp = true)
{
  std::ostringstream os;
  os << std::setprecision(17);
  os << "transform:\n";
  os << "  camera_matrix: [";
  for (std::size_t i = 0; i < cam.camera_matrix.size(); ++i) {
    if (i > 0) os << ", ";
    os << cam.camera_matrix[i];
  }
  os << "]\n";
  os << "  distort_coeffs: [";
  for (std::size_t i = 0; i < cam.distort_coeffs.size(); ++i) {
    if (i > 0) os << ", ";
    os << cam.distort_coeffs[i];
  }
  os << "]\n";
  os << "  R_camera2gimbal: [";
  for (std::size_t i = 0; i < cam.R_camera2gimbal.size(); ++i) {
    if (i > 0) os << ", ";
    os << cam.R_camera2gimbal[i];
  }
  os << "]\n";
  os << "  t_camera2gimbal: [";
  for (std::size_t i = 0; i < cam.t_camera2gimbal.size(); ++i) {
    if (i > 0) os << ", ";
    os << cam.t_camera2gimbal[i];
  }
  os << "]\n";
  os << "  R_gimbal2imubody: [1, 0, 0, 0, 1, 0, 0, 0, 1]\n";
  os << "solver:\n";
  os << "  lightbar_length: " << kLightbarLength << "\n";
  os << "  small_armor_width: " << kSmallWidth << "\n";
  os << "  big_armor_width: " << kBigWidth << "\n";
  os << "  refine_pnp: " << (refine_pnp ? "true" : "false") << "\n";
  os << "  max_reprojection_error_px: " << max_reprojection_error_px << "\n";
  if (include_pose_variants_key) {
    os << "  pose_variants: " << (pose_variants ? "true" : "false") << "\n";
  }
  return os.str();
}

// 临时配置 RAII：构造写入系统临时目录，析构删除，不污染仓库。
struct TempConfig
{
  std::filesystem::path path;
  bool ok = false;

  TempConfig(const std::string & tag, const std::string & yaml)
  {
    path = std::filesystem::temp_directory_path() / ("yc_solver_pose_" + tag + ".yaml");
    std::ofstream out(path);
    ok = static_cast<bool>(out);
    if (ok) {
      out << yaml;
      out.flush();
      ok = static_cast<bool>(out);
    }
  }

  ~TempConfig()
  {
    std::error_code ec;
    std::filesystem::remove(path, ec);
  }

  TempConfig(const TempConfig &) = delete;
  TempConfig & operator=(const TempConfig &) = delete;
};

struct SolverFixture
{
  TempConfig config;
  auto_aim::Transform transform;
  auto_aim::Solver solver;

  SolverFixture(
    const std::string & tag, const TestCamera & cam, bool include_pose_variants_key,
    bool pose_variants, double max_reprojection_error_px = kDefaultMaxReprojPx,
    bool refine_pnp = true)
  : config(
      tag, make_config_yaml(
             cam, include_pose_variants_key, pose_variants, max_reprojection_error_px,
             refine_pnp)),
    transform(config.path.string()),
    solver(config.path.string(), transform)
  {
    CHECK(config.ok);
  }
};

// 与 Solver 完全相同的 3D 模型角点（左上/右上/右下/左下），测试中独立构造。
std::vector<cv::Point3f> model_points(double width)
{
  const float half_w = static_cast<float>(width * 0.5);
  const float half_h = static_cast<float>(kLightbarLength * 0.5);
  return {
    {0.0f, half_w, half_h},    // 左上
    {0.0f, -half_w, half_h},   // 右上
    {0.0f, -half_w, -half_h},  // 右下
    {0.0f, half_w, -half_h}};  // 左下
}

// 由「云台系下的装甲板真实位姿」投影出 4 个图像角点。
// R_armor2world 由调用方通过 Transform::set_gimbal_angles 设定；
// 这里只关心相机系：R_armor2camera = R_cam2gim^T * R_armor2gimbal，
// t_cam = R_cam2gim^T * (xyz_in_gimbal - t_cam2gim)。
std::vector<cv::Point2f> project_armor_gimbal(
  const TestCamera & cam, bool big, const cv::Vec3d & ypr_in_gimbal,
  const cv::Vec3d & xyz_in_gimbal, const std::vector<cv::Point2f> & pixel_offsets = {})
{
  const auto model = model_points(big ? kBigWidth : kSmallWidth);
  const cv::Matx33d R_armor2gimbal = tools::rotation_matrix(ypr_in_gimbal);
  const cv::Matx33d R_armor2camera = cam.R_cam2gim.t() * R_armor2gimbal;
  const cv::Vec3d t_cam = cam.R_cam2gim.t() * (xyz_in_gimbal - cam.t_cam2gim);

  cv::Mat R_armor2camera_mat(R_armor2camera);
  cv::Vec3d rvec;
  cv::Rodrigues(R_armor2camera_mat, rvec);

  std::vector<cv::Point2f> image_points;
  cv::projectPoints(model, rvec, t_cam, cam.K, cam.D, image_points);
  for (std::size_t i = 0; i < pixel_offsets.size() && i < image_points.size(); ++i) {
    image_points[i] += pixel_offsets[i];
  }
  return image_points;
}

auto_aim::Armor make_armor(
  const std::vector<cv::Point2f> & points, auto_aim::ArmorType type)
{
  auto_aim::Armor armor;
  armor.points = points;
  armor.type = type;
  armor.color = auto_aim::blue;
  armor.center = (points[0] + points[1] + points[2] + points[3]) * 0.25f;
  return armor;
}

// 11 维整车几何场景：车心 center_world、旋转半径 r、近侧板外法向 normal_yaw_world。
// 板心 = 车心 + r*[cos(normal), sin(normal), 0]；模型 +x（视线方向）= 外法向反方向
// => 装甲板模型 yaw = wrap(normal - π)。云台世界 yaw 由 Transform::set_gimbal_angles
// 设为 gimbal_yaw（R_gimbal2world = Rz(gimbal_yaw)）。
struct NearPlateSpec
{
  cv::Vec3d center_world;
  double normal_yaw_world = 0.0;
  double radius = 0.18;
  double gimbal_yaw = 0.0;
  bool big = false;
};

auto_aim::Armor make_near_plate_armor(const TestCamera & cam, const NearPlateSpec & spec)
{
  const cv::Matx33d R_gimbal2world =
    tools::rotation_matrix(cv::Vec3d(spec.gimbal_yaw, 0.0, 0.0));
  const cv::Vec3d plate_world =
    spec.center_world +
    cv::Vec3d(
      spec.radius * std::cos(spec.normal_yaw_world),
      spec.radius * std::sin(spec.normal_yaw_world), 0.0);
  const double armor_world_yaw = wrap_angle(spec.normal_yaw_world - CV_PI);
  const cv::Matx33d R_armor2world =
    tools::rotation_matrix(cv::Vec3d(armor_world_yaw, 0.0, 0.0));
  const cv::Matx33d R_armor2gimbal = R_gimbal2world.t() * R_armor2world;
  const cv::Vec3d xyz_in_gimbal = R_gimbal2world.t() * plate_world;
  const cv::Vec3d ypr_in_gimbal = tools::eulers(R_armor2gimbal);
  return make_armor(
    project_armor_gimbal(cam, spec.big, ypr_in_gimbal, xyz_in_gimbal),
    spec.big ? auto_aim::big : auto_aim::small);
}

// 参考 PnP：直接按原 Solver 主解流程（IPPE -> 可选 LM）计算，用于兼容性对照。
struct PnpReference
{
  cv::Vec3d xyz_in_gimbal;
  cv::Vec3d xyz_in_world;
  cv::Vec3d ypr_in_gimbal;
  cv::Vec3d ypr_in_world;
  double distance = 0.0;
  double reprojection_error = 0.0;
};

PnpReference reference_ippe_lm(
  const TestCamera & cam, const auto_aim::Armor & armor, const auto_aim::Transform & transform,
  bool refine)
{
  const auto model = model_points(armor.type == auto_aim::big ? kBigWidth : kSmallWidth);
  cv::Vec3d rvec;
  cv::Vec3d tvec;
  const bool ok = cv::solvePnP(
    model, armor.points, cam.K, cam.D, rvec, tvec, false, cv::SOLVEPNP_IPPE);
  CHECK(ok);
  if (refine) {
    cv::solvePnPRefineLM(model, armor.points, cam.K, cam.D, rvec, tvec);
  }

  cv::Mat R_armor2camera_cv;
  cv::Rodrigues(rvec, R_armor2camera_cv);
  cv::Matx33d R_armor2camera;
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      R_armor2camera(row, col) = R_armor2camera_cv.at<double>(row, col);
    }
  }
  const cv::Matx33d R_armor2gimbal = transform.R_camera2gimbal() * R_armor2camera;
  const cv::Matx33d R_armor2world = transform.R_gimbal2world() * R_armor2gimbal;

  PnpReference ref;
  ref.xyz_in_gimbal = transform.camera2gimbal(cv::Vec3d(tvec[0], tvec[1], tvec[2]));
  ref.xyz_in_world = transform.gimbal2world(ref.xyz_in_gimbal);
  ref.ypr_in_gimbal = tools::eulers(R_armor2gimbal);
  ref.ypr_in_world = tools::eulers(R_armor2world);
  ref.distance = cv::norm(ref.xyz_in_gimbal);

  std::vector<cv::Point2f> projected;
  cv::projectPoints(model, rvec, tvec, cam.K, cam.D, projected);
  double sum = 0.0;
  for (std::size_t i = 0; i < projected.size(); ++i) {
    sum += cv::norm(projected[i] - armor.points[i]);
  }
  ref.reprojection_error = projected.empty() ? 0.0 : sum / static_cast<double>(projected.size());
  return ref;
}

void check_armor_matches_reference(const auto_aim::Armor & armor, const PnpReference & ref)
{
  CHECK(armor.solved);
  CHECK_NEAR(armor.xyz_in_gimbal[0], ref.xyz_in_gimbal[0], 1e-9);
  CHECK_NEAR(armor.xyz_in_gimbal[1], ref.xyz_in_gimbal[1], 1e-9);
  CHECK_NEAR(armor.xyz_in_gimbal[2], ref.xyz_in_gimbal[2], 1e-9);
  CHECK_NEAR(armor.xyz_in_world[0], ref.xyz_in_world[0], 1e-9);
  CHECK_NEAR(armor.xyz_in_world[1], ref.xyz_in_world[1], 1e-9);
  CHECK_NEAR(armor.xyz_in_world[2], ref.xyz_in_world[2], 1e-9);
  CHECK_ANGLE_NEAR(armor.ypr_in_gimbal[0], ref.ypr_in_gimbal[0], 1e-9);
  CHECK_ANGLE_NEAR(armor.ypr_in_gimbal[1], ref.ypr_in_gimbal[1], 1e-9);
  CHECK_ANGLE_NEAR(armor.ypr_in_gimbal[2], ref.ypr_in_gimbal[2], 1e-9);
  CHECK_ANGLE_NEAR(armor.ypr_in_world[0], ref.ypr_in_world[0], 1e-9);
  CHECK_ANGLE_NEAR(armor.ypr_in_world[1], ref.ypr_in_world[1], 1e-9);
  CHECK_ANGLE_NEAR(armor.ypr_in_world[2], ref.ypr_in_world[2], 1e-9);
  CHECK_NEAR(armor.distance, ref.distance, 1e-9);
  CHECK_NEAR(armor.reprojection_error, ref.reprojection_error, 1e-9);
  // 法向字段不改变主解：必须由 R 的第一列按外法向约定得到。
  CHECK(armor.normal_yaw_valid);
  CHECK_ANGLE_NEAR(
    armor.normal_yaw_in_world, tools::limit_rad(ref.ypr_in_world[0] + CV_PI), 1e-9);
}

void check_candidate_contract(const auto_aim::ArmorPose & pose)
{
  CHECK(pose.valid);
  CHECK(std::isfinite(pose.reprojection_error));
  CHECK(pose.reprojection_error >= 0.0);
  CHECK(pose.reprojection_error <= kDefaultMaxReprojPx + 1e-9);
  for (int i = 0; i < 3; ++i) {
    CHECK(std::isfinite(pose.xyz_in_gimbal[i]));
    CHECK(std::isfinite(pose.xyz_in_world[i]));
    CHECK(std::isfinite(pose.ypr_in_gimbal[i]));
    CHECK(std::isfinite(pose.ypr_in_world[i]));
  }
  CHECK(pose.distance > 0.0 && std::isfinite(pose.distance));
  CHECK_NEAR(pose.distance, cv::norm(pose.xyz_in_gimbal), 1e-9);
  CHECK(pose.normal_yaw_in_world > -CV_PI - 1e-9);
  CHECK(pose.normal_yaw_in_world <= CV_PI + 1e-9);
  // 每个候选的法向 yaw 都按同一约定：外法向 = wrap(ypr 的模型 +x yaw + π)。
  CHECK_ANGLE_NEAR(
    pose.normal_yaw_in_world, tools::limit_rad(pose.ypr_in_world[0] + CV_PI), 1e-6);
}

// ============================================================================
// 1) 板外法向 yaw：符号、±π、pitch/roll、云台 yaw、近侧板几何
// ============================================================================
void test_normal_yaw_direct_poses()
{
  struct Case
  {
    const char * name;
    cv::Vec3d ypr_gimbal;  // 装甲板模型 +x 在云台/世界系的 yaw/pitch/roll
    cv::Vec3d xyz_gimbal;
  };
  const Case cases[] = {
    {"fronto", {0.0, 0.0, 0.0}, {2.0, 0.0, 0.2}},
    {"yaw+30deg", {0.5235987755982988, 0.0, 0.0}, {2.0, 0.0, 0.2}},
    {"yaw-30deg", {-0.5235987755982988, 0.0, 0.0}, {2.0, 0.0, 0.2}},
    {"yaw+150deg", {2.6179938779914944, 0.0, 0.0}, {2.0, 0.0, 0.2}},
    {"yaw-150deg", {-2.6179938779914944, 0.0, 0.0}, {2.0, 0.0, 0.2}},
    {"pitch+20deg", {0.0, 0.3490658503988659, 0.0}, {2.0, 0.0, 0.2}},
    {"roll+20deg", {0.0, 0.0, 0.3490658503988659}, {2.0, 0.0, 0.2}},
    {"offaxis", {0.0, 0.0, 0.0}, {3.0, 1.0, 0.2}},
    {"offaxis yaw+20deg", {0.3490658503988659, 0.0, 0.0}, {3.0, 1.0, 0.2}},
  };

  const TestCamera cameras[] = {sentry_test_camera(), calibrated_camera()};
  for (const auto & cam : cameras) {
    SolverFixture fx(std::string("normal_direct_") + cam.name, cam, false, false);
    fx.transform.set_gimbal_angles(0.0, 0.0);
    std::printf("-- normal_yaw direct poses (%s) --\n", cam.name);
    for (const auto & item : cases) {
      auto armor = make_armor(
        project_armor_gimbal(cam, false, item.ypr_gimbal, item.xyz_gimbal), auto_aim::small);
      CHECK(fx.solver.solve(armor));
      const PnpReference ref = reference_ippe_lm(cam, armor, fx.transform, true);
      check_armor_matches_reference(armor, ref);

      // 期望：外法向 yaw = wrap(模型 +x yaw + π)。
      const double expected_ypr_yaw = wrap_angle(item.ypr_gimbal[0]);
      const double expected_normal_yaw = wrap_angle(expected_ypr_yaw + CV_PI);
      CHECK_ANGLE_NEAR(armor.ypr_in_world[0], expected_ypr_yaw, 1e-2);
      CHECK_ANGLE_NEAR(armor.ypr_in_gimbal[0], expected_ypr_yaw, 1e-2);
      CHECK_ANGLE_NEAR(armor.normal_yaw_in_world, expected_normal_yaw, 1e-2);
      CHECK_ANGLE_NEAR(
        armor.normal_yaw_in_world, tools::limit_rad(armor.ypr_in_world[0] + CV_PI), 1e-6);
      // 位置与输入一致（只受 PnP 数值误差影响）。
      CHECK_NEAR(armor.xyz_in_gimbal[0], item.xyz_gimbal[0], 5e-3);
      CHECK_NEAR(armor.xyz_in_gimbal[1], item.xyz_gimbal[1], 5e-3);
      CHECK_NEAR(armor.xyz_in_gimbal[2], item.xyz_gimbal[2], 5e-3);

      std::printf(
        "  %-17s ypr_gt=(%7.2f,%6.2f,%6.2f)deg normal_yaw=%7.2fdeg (expected %7.2f) ypr_world_yaw=%7.2f\n",
        item.name, item.ypr_gimbal[0] * 180.0 / CV_PI, item.ypr_gimbal[1] * 180.0 / CV_PI,
        item.ypr_gimbal[2] * 180.0 / CV_PI, armor.normal_yaw_in_world * 180.0 / CV_PI,
        expected_normal_yaw * 180.0 / CV_PI, armor.ypr_in_world[0] * 180.0 / CV_PI);
    }
  }
}

// 近侧板（外法向朝相机）：normal_yaw ≈ π + 视线方向；车心 = 板心 - r*外法向，
// 比板心更远离相机；同时验证云台 yaw 旋转时世界系法向不变。
void test_normal_yaw_vehicle_geometry()
{
  const TestCamera cam = sentry_test_camera();
  SolverFixture fx("normal_vehicle", cam, true, true);
  constexpr double r = 0.18;

  struct Case
  {
    const char * name;
    cv::Vec3d center_world;
    double gimbal_yaw;
  };
  const Case cases[] = {
    {"ahead_gimbal0", {2.0, 0.0, 0.2}, 0.0},
    {"ahead_gimbal+20", {2.0, 0.0, 0.2}, 0.3490658503988659},
    {"offaxis_gimbal-35", {2.5, 0.8, 0.1}, -0.6108652381980153},
    {"offaxis_gimbal+15", {2.2, -1.1, 0.3}, 0.2617993877991494},
  };

  std::printf("-- normal_yaw near-plate / vehicle center (%s) --\n", cam.name);
  for (const auto & item : cases) {
    fx.transform.set_gimbal_angles(item.gimbal_yaw, 0.0);
    // 近侧板外法向：由车心指向相机/原点（= LOS yaw + π）。
    const double expected_normal_yaw = wrap_angle(std::atan2(-item.center_world[1], -item.center_world[0]));
    const cv::Vec3d expected_plate_world =
      item.center_world +
      r * cv::Vec3d(std::cos(expected_normal_yaw), std::sin(expected_normal_yaw), 0.0);

    NearPlateSpec spec;
    spec.center_world = item.center_world;
    spec.normal_yaw_world = expected_normal_yaw;
    spec.radius = r;
    spec.gimbal_yaw = item.gimbal_yaw;
    spec.big = false;
    auto armor = make_near_plate_armor(cam, spec);
    CHECK(fx.solver.solve(armor));
    CHECK(armor.normal_yaw_valid);

    const double los_yaw = std::atan2(expected_plate_world[1], expected_plate_world[0]);
    const double expected_ypr_world_yaw = wrap_angle(expected_normal_yaw - CV_PI);

    // 外法向 ≈ π + 视线方向；模型 +x（ypr）≈ 外法向反方向。
    CHECK_ANGLE_NEAR(armor.normal_yaw_in_world, expected_normal_yaw, 1e-2);
    CHECK_ANGLE_NEAR(armor.normal_yaw_in_world, tools::limit_rad(los_yaw + CV_PI), 1.5e-2);
    CHECK_ANGLE_NEAR(armor.ypr_in_world[0], expected_ypr_world_yaw, 1e-2);
    CHECK_ANGLE_NEAR(
      armor.ypr_in_gimbal[0], wrap_angle(expected_ypr_world_yaw - item.gimbal_yaw), 1e-2);
    // 位置：板心 ≈ 期望世界坐标（外参含相机偏移时也应正确）。
    CHECK_NEAR(armor.xyz_in_world[0], expected_plate_world[0], 5e-3);
    CHECK_NEAR(armor.xyz_in_world[1], expected_plate_world[1], 5e-3);
    CHECK_NEAR(armor.xyz_in_world[2], expected_plate_world[2], 5e-3);

    // 车心 = 板心 - r*外法向，应回到真实车心，且比板心更远离相机（|center| > |plate|）。
    const cv::Vec3d outward(
      std::cos(armor.normal_yaw_in_world), std::sin(armor.normal_yaw_in_world), 0.0);
    const cv::Vec3d center_est = armor.xyz_in_world - r * outward;
    CHECK_NEAR(center_est[0], item.center_world[0], 1e-2);
    CHECK_NEAR(center_est[1], item.center_world[1], 1e-2);
    CHECK_NEAR(center_est[2], item.center_world[2], 1e-2);
    CHECK(cv::norm(center_est) > cv::norm(armor.xyz_in_world));
    // 外法向指向相机（与 板心->相机 的点积为正）。
    const cv::Vec3d to_camera(-armor.xyz_in_world[0], -armor.xyz_in_world[1], 0.0);
    CHECK(outward[0] * to_camera[0] + outward[1] * to_camera[1] > 0.0);

    // 候选中的每个 valid 候选也满足同一外法向约定。
    for (const auto & pose : armor.pose_variants) {
      check_candidate_contract(pose);
    }
    CHECK(!armor.pose_variants.empty());
    if (!armor.pose_variants.empty()) {
      CHECK(armor.pose_variants[0].is_primary);
      CHECK_ANGLE_NEAR(
        armor.pose_variants[0].normal_yaw_in_world, armor.normal_yaw_in_world, 1e-9);
      CHECK_NEAR(armor.pose_variants[0].distance, armor.distance, 1e-12);
    }

    std::printf(
      "  %-18s plate=(%.3f,%.3f,%.3f) normal_yaw=%7.2fdeg (expected %7.2f; LOS+180=%7.2f) "
      "center_est=(%.3f,%.3f,%.3f) |plate|=%.3f < |center|=%.3f\n",
      item.name, armor.xyz_in_world[0], armor.xyz_in_world[1], armor.xyz_in_world[2],
      armor.normal_yaw_in_world * 180.0 / CV_PI, expected_normal_yaw * 180.0 / CV_PI,
      tools::limit_rad(los_yaw + CV_PI) * 180.0 / CV_PI, center_est[0], center_est[1],
      center_est[2], cv::norm(armor.xyz_in_world), cv::norm(center_est));
  }
}

// ============================================================================
// 2) 主解兼容与默认 pose_variants=false
// ============================================================================
void test_default_compat()
{
  const TestCamera cameras[] = {sentry_test_camera(), calibrated_camera()};
  for (const auto & cam : cameras) {
    SolverFixture omitted(std::string("default_omitted_") + cam.name, cam, false, false);
    SolverFixture explicit_false(std::string("default_false_") + cam.name, cam, true, false);
    CHECK(!omitted.solver.pose_variants_enabled());
    CHECK(!explicit_false.solver.pose_variants_enabled());

    for (SolverFixture * fixture : {&omitted, &explicit_false}) {
      fixture->transform.set_gimbal_angles(0.0, 0.0);
      // 大板 + 小板的转正/斜视样例，覆盖两种模型。
      const bool big_values[] = {false, true};
      const double yaws[] = {0.0, 0.5235987755982988};
      for (const bool big : big_values) {
        for (const double yaw : yaws) {
          auto armor = make_armor(
            project_armor_gimbal(
              cam, big, cv::Vec3d(yaw, 0.0, 0.0), cv::Vec3d(2.0, 0.0, 0.2)),
            big ? auto_aim::big : auto_aim::small);
          CHECK(fixture->solver.solve(armor));
          // 默认关闭：不得生成候选。
          CHECK(armor.pose_variants.empty());
          // 主解与原 IPPE + LM + 变换流程逐字段一致。
          const PnpReference ref =
            reference_ippe_lm(cam, armor, fixture->transform, true);
          check_armor_matches_reference(armor, ref);
          // normal_yaw 与模型 +x 的 yaw 差 π（正对相机时 ypr=0 → normal=π）。
          CHECK_ANGLE_NEAR(
            armor.normal_yaw_in_world, wrap_angle(armor.ypr_in_world[0] + CV_PI), 1e-9);
        }
      }
    }

    // 非 4 点：solve 失败并清理字段（复用 Armor 时不能残留上一次结果）。
    auto stale = make_armor(
      project_armor_gimbal(cam, false, cv::Vec3d(0.0, 0.0, 0.0), cv::Vec3d(2.0, 0.0, 0.0)),
      auto_aim::small);
    CHECK(omitted.solver.solve(stale));
    CHECK(stale.solved);
    CHECK(stale.normal_yaw_valid);
    stale.points.resize(3);
    CHECK(!omitted.solver.solve(stale));
    CHECK(!stale.solved);
    CHECK(!stale.normal_yaw_valid);
    CHECK_NEAR(stale.normal_yaw_in_world, 0.0, 0.0);
    CHECK(stale.pose_variants.empty());
  }

  // refine_pnp=false 时主解与 IPPE 初解一致（不 LM），候选同样跳过 LM。
  {
    const TestCamera cam = sentry_test_camera();
    SolverFixture fx("default_nolm", cam, true, true, kDefaultMaxReprojPx, false);
    fx.transform.set_gimbal_angles(0.0, 0.0);
    auto armor = make_armor(
      project_armor_gimbal(cam, false, cv::Vec3d(0.5235987755982988, 0.0, 0.0), cv::Vec3d(2.0, 0.0, 0.0)),
      auto_aim::small);
    CHECK(fx.solver.solve(armor));
    const PnpReference ref = reference_ippe_lm(cam, armor, fx.transform, false);
    check_armor_matches_reference(armor, ref);
    CHECK(!armor.pose_variants.empty());
    if (!armor.pose_variants.empty()) {
      CHECK(armor.pose_variants[0].is_primary);
      CHECK_NEAR(
        armor.pose_variants[0].reprojection_error, armor.reprojection_error, 1e-9);
      CHECK_NEAR(armor.pose_variants[0].distance, armor.distance, 1e-9);
    }
  }
}

// ============================================================================
// 3) pose_variants=true：数量/顺序/主解/字段/确定性/独立接口
// ============================================================================
void test_pose_variants_enabled()
{
  const TestCamera cameras[] = {sentry_test_camera(), calibrated_camera()};
  for (const auto & cam : cameras) {
    SolverFixture fx(std::string("variants_") + cam.name, cam, true, true);
    CHECK(fx.solver.pose_variants_enabled());
    fx.transform.set_gimbal_angles(0.0, 0.0);

    // 小装甲板 yaw+30°：两解明显不同，便于验证顺序与镜像解。
    const cv::Vec3d ypr_gt(0.5235987755982988, 0.0, 0.0);
    const cv::Vec3d xyz_gt(2.0, 0.0, 0.0);
    const auto points = project_armor_gimbal(cam, false, ypr_gt, xyz_gt);

    auto armor = make_armor(points, auto_aim::small);
    CHECK(fx.solver.solve(armor));
    const PnpReference ref = reference_ippe_lm(cam, armor, fx.transform, true);
    check_armor_matches_reference(armor, ref);

    const auto & variants = armor.pose_variants;
    CHECK(variants.size() == 4);
    if (variants.size() == 4) {
      // 顺序：[主型号 sol0, 主型号 sol1, 另一型号 sol0, 另一型号 sol1]
      CHECK(variants[0].type == auto_aim::small);
      CHECK(variants[1].type == auto_aim::small);
      CHECK(variants[2].type == auto_aim::big);
      CHECK(variants[3].type == auto_aim::big);
      CHECK(variants[0].solution_index == 0);
      CHECK(variants[1].solution_index == 1);
      CHECK(variants[2].solution_index == 0);
      CHECK(variants[3].solution_index == 1);
      CHECK(variants[0].is_primary);
      CHECK(!variants[1].is_primary);
      CHECK(!variants[2].is_primary);
      CHECK(!variants[3].is_primary);
      for (const auto & pose : variants) check_candidate_contract(pose);

      // 主解候选与 Armor 主解字段一致。
      CHECK(variants[0].type == armor.type);
      CHECK_NEAR(variants[0].xyz_in_gimbal[0], armor.xyz_in_gimbal[0], 1e-12);
      CHECK_NEAR(variants[0].xyz_in_gimbal[1], armor.xyz_in_gimbal[1], 1e-12);
      CHECK_NEAR(variants[0].xyz_in_gimbal[2], armor.xyz_in_gimbal[2], 1e-12);
      CHECK_NEAR(variants[0].xyz_in_world[0], armor.xyz_in_world[0], 1e-12);
      CHECK_NEAR(variants[0].xyz_in_world[1], armor.xyz_in_world[1], 1e-12);
      CHECK_NEAR(variants[0].xyz_in_world[2], armor.xyz_in_world[2], 1e-12);
      CHECK_ANGLE_NEAR(variants[0].ypr_in_gimbal[0], armor.ypr_in_gimbal[0], 1e-12);
      CHECK_ANGLE_NEAR(variants[0].ypr_in_gimbal[1], armor.ypr_in_gimbal[1], 1e-12);
      CHECK_ANGLE_NEAR(variants[0].ypr_in_gimbal[2], armor.ypr_in_gimbal[2], 1e-12);
      CHECK_ANGLE_NEAR(variants[0].ypr_in_world[0], armor.ypr_in_world[0], 1e-12);
      CHECK_NEAR(variants[0].normal_yaw_in_world, armor.normal_yaw_in_world, 1e-12);
      CHECK_NEAR(variants[0].distance, armor.distance, 1e-12);
      CHECK_NEAR(variants[0].reprojection_error, armor.reprojection_error, 1e-12);

      // 主解：ypr≈+30°，外法向≈+30°+180°=-150°（验证符号：不是 +150°）。
      CHECK_ANGLE_NEAR(variants[0].ypr_in_world[0], ypr_gt[0], 2e-2);
      CHECK_ANGLE_NEAR(variants[0].normal_yaw_in_world, wrap_angle(ypr_gt[0] + CV_PI), 2e-2);
      CHECK_ANGLE_NEAR(
        variants[0].normal_yaw_in_world, wrap_angle(armor.ypr_in_world[0] + CV_PI), 1e-6);

      // 镜像解：ypr 明显偏向另一侧、重投影不小于主解，但仍在阈值内。
      CHECK(variants[1].reprojection_error >= variants[0].reprojection_error);
      CHECK_ANGLE_NEAR(
        variants[1].normal_yaw_in_world,
        wrap_angle(variants[1].ypr_in_world[0] + CV_PI), 1e-6);
      // 错模型（big）两解的外法向与主解差别明显（同距离、姿态被“掰”到 ±50° 量级）。
      CHECK(
        std::abs(wrap_angle(variants[2].normal_yaw_in_world - armor.normal_yaw_in_world)) > 0.3);
      CHECK(
        std::abs(wrap_angle(variants[3].normal_yaw_in_world - armor.normal_yaw_in_world)) > 0.3);
      for (int i = 2; i < 4; ++i) {
        CHECK(variants[i].distance > 1.8 && variants[i].distance < 2.3);
      }
    }

    // 确定性：相同输入重复求解，候选数量/顺序/数值完全一致。
    auto armor2 = make_armor(points, auto_aim::small);
    CHECK(fx.solver.solve(armor2));
    CHECK(armor2.pose_variants.size() == armor.pose_variants.size());
    for (std::size_t i = 0; i < armor.pose_variants.size() && i < armor2.pose_variants.size(); ++i) {
      const auto & a = armor.pose_variants[i];
      const auto & b = armor2.pose_variants[i];
      CHECK(a.type == b.type);
      CHECK(a.solution_index == b.solution_index);
      CHECK(a.is_primary == b.is_primary);
      CHECK_NEAR(a.xyz_in_gimbal[0], b.xyz_in_gimbal[0], 1e-12);
      CHECK_NEAR(a.xyz_in_gimbal[1], b.xyz_in_gimbal[1], 1e-12);
      CHECK_NEAR(a.xyz_in_gimbal[2], b.xyz_in_gimbal[2], 1e-12);
      CHECK_NEAR(a.xyz_in_world[0], b.xyz_in_world[0], 1e-12);
      CHECK_NEAR(a.normal_yaw_in_world, b.normal_yaw_in_world, 1e-12);
      CHECK_NEAR(a.reprojection_error, b.reprojection_error, 1e-12);
      CHECK_NEAR(a.distance, b.distance, 1e-12);
    }

    // 独立接口：只给 2D 点/type（未 solved）也能生成同一组候选。
    auto raw = make_armor(points, auto_aim::small);
    CHECK(!raw.solved);
    const auto standalone = fx.solver.solve_pose_variants(raw);
    CHECK(standalone.size() == armor.pose_variants.size());
    for (std::size_t i = 0; i < standalone.size() && i < armor.pose_variants.size(); ++i) {
      const auto & a = standalone[i];
      const auto & b = armor.pose_variants[i];
      CHECK(a.type == b.type);
      CHECK(a.solution_index == b.solution_index);
      CHECK(a.is_primary == b.is_primary);
      CHECK_NEAR(a.xyz_in_gimbal[0], b.xyz_in_gimbal[0], 1e-9);
      CHECK_NEAR(a.xyz_in_gimbal[1], b.xyz_in_gimbal[1], 1e-9);
      CHECK_NEAR(a.xyz_in_gimbal[2], b.xyz_in_gimbal[2], 1e-9);
      CHECK_NEAR(a.xyz_in_world[0], b.xyz_in_world[0], 1e-9);
      CHECK_NEAR(a.xyz_in_world[1], b.xyz_in_world[1], 1e-9);
      CHECK_NEAR(a.xyz_in_world[2], b.xyz_in_world[2], 1e-9);
      CHECK_NEAR(a.normal_yaw_in_world, b.normal_yaw_in_world, 1e-9);
      CHECK_NEAR(a.reprojection_error, b.reprojection_error, 1e-9);
      CHECK_NEAR(a.distance, b.distance, 1e-9);
    }

    // 畸形输入：非 4 点 → 空候选；候选接口不要求 solved，也不修改 armor。
    auto bad = make_armor(points, auto_aim::small);
    bad.points.resize(2);
    CHECK(fx.solver.solve_pose_variants(bad).empty());
    CHECK(raw.pose_variants.empty());
    CHECK(!raw.solved);

    std::printf(
      "-- pose_variants enabled (%s): %zu candidates (primary small d=%.3f m ypr=%.1f deg "
      "normal=%.1f deg)\n",
      cam.name, armor.pose_variants.size(), armor.distance, armor.ypr_in_world[0] * 180.0 / CV_PI,
      armor.normal_yaw_in_world * 180.0 / CV_PI);
    for (std::size_t i = 0; i < armor.pose_variants.size(); ++i) {
      const auto & p = armor.pose_variants[i];
      std::printf(
        "  [%zu] type=%-5s sol=%d primary=%d d=%.3f m reproj=%.3f px ypr_yaw=%7.2f deg "
        "normal_yaw=%7.2f deg\n",
        i, p.type == auto_aim::big ? "big" : "small", p.solution_index, p.is_primary ? 1 : 0,
        p.distance, p.reprojection_error, p.ypr_in_world[0] * 180.0 / CV_PI,
        p.normal_yaw_in_world * 180.0 / CV_PI);
    }
  }
}

// ============================================================================
// 4) small/big 候选：距离差异、误判场景、镜像解
// ============================================================================
void test_small_big_candidates()
{
  const TestCamera cam = sentry_test_camera();
  SolverFixture fx("small_big", cam, true, true);
  fx.transform.set_gimbal_angles(0.0, 0.0);

  // (a) 大板（230 mm）正对相机、2 m：按 big 解 ≈2 m；按 small 解 ≈1.2 m。
  //     模拟“大板被检测成 small”的误判：主解是 1.22 m，但 big 候选能恢复 2 m。
  {
    const auto big_points =
      project_armor_gimbal(cam, true, cv::Vec3d(0.0, 0.0, 0.0), cv::Vec3d(2.0, 0.0, 0.0));

    auto big_armor = make_armor(big_points, auto_aim::big);
    CHECK(fx.solver.solve(big_armor));
    CHECK(big_armor.pose_variants.size() == 4);
    CHECK_NEAR(big_armor.distance, 2.0, 0.05);
    CHECK_ANGLE_NEAR(big_armor.normal_yaw_in_world, CV_PI, 0.12);
    int big_count = 0;
    int small_count = 0;
    for (const auto & pose : big_armor.pose_variants) {
      check_candidate_contract(pose);
      if (pose.type == auto_aim::big) {
        ++big_count;
        CHECK_NEAR(pose.distance, 2.0, 0.1);
      } else {
        ++small_count;
        CHECK(pose.distance > 1.0 && pose.distance < 1.6);
      }
    }
    CHECK(big_count == 2);
    CHECK(small_count == 2);

    std::printf("-- small/big distance difference (big plate at 2 m) --\n");
    std::printf(
      "  correct type=big: primary d=%.3f m reproj=%.3f px | ", big_armor.distance,
      big_armor.reprojection_error);
    for (const auto & pose : big_armor.pose_variants) {
      std::printf(
        "%s[%d] d=%.3f yaw=%.1f ", pose.type == auto_aim::big ? "big" : "small",
        pose.solution_index, pose.distance, pose.normal_yaw_in_world * 180.0 / CV_PI);
    }
    std::printf("\n");

    // 误判：同一组 2D 点，type=small（主型号变成 small，候选顺序 [small,small,big,big]）。
    auto misclassified = make_armor(big_points, auto_aim::small);
    CHECK(fx.solver.solve(misclassified));
    CHECK(misclassified.pose_variants.size() == 4);
    CHECK(misclassified.type == auto_aim::small);
    CHECK(misclassified.distance < 1.6);
    CHECK(misclassified.pose_variants.size() == 4);
    if (misclassified.pose_variants.size() == 4) {
      CHECK(misclassified.pose_variants[0].type == auto_aim::small);
      CHECK(misclassified.pose_variants[1].type == auto_aim::small);
      CHECK(misclassified.pose_variants[2].type == auto_aim::big);
      CHECK(misclassified.pose_variants[3].type == auto_aim::big);
      CHECK(misclassified.pose_variants[0].is_primary);
      // 大板候选恢复正确距离/姿态，且重投影比 small 主解更低（可用于纠正误判）。
      for (int i = 2; i < 4; ++i) {
        const auto & pose = misclassified.pose_variants[static_cast<std::size_t>(i)];
        CHECK_NEAR(pose.distance, 2.0, 0.1);
        CHECK(pose.reprojection_error < misclassified.reprojection_error);
        CHECK(pose.reprojection_error < 0.5);
        CHECK_ANGLE_NEAR(pose.normal_yaw_in_world, CV_PI, 0.15);
      }
    }
    std::printf(
      "  misclassified type=small: primary d=%.3f m reproj=%.3f px | big candidates: ",
      misclassified.distance, misclassified.reprojection_error);
    for (const auto & pose : misclassified.pose_variants) {
      std::printf(
        "%s[%d] d=%.3f reproj=%.2f ", pose.type == auto_aim::big ? "big" : "small",
        pose.solution_index, pose.distance, pose.reprojection_error);
    }
    std::printf("\n");
  }

  // (b) 小板（135 mm）在 2 m、模型 yaw +30°：主解/镜像解 + 错模型 big 解。
  {
    const cv::Vec3d ypr_gt(0.5235987755982988, 0.0, 0.0);
    const auto small_points = project_armor_gimbal(cam, false, ypr_gt, cv::Vec3d(2.0, 0.0, 0.0));
    auto armor = make_armor(small_points, auto_aim::small);
    CHECK(fx.solver.solve(armor));
    CHECK(armor.pose_variants.size() == 4);
    CHECK_NEAR(armor.distance, 2.0, 0.1);
    CHECK_ANGLE_NEAR(armor.ypr_in_world[0], ypr_gt[0], 2e-2);
    CHECK_ANGLE_NEAR(armor.normal_yaw_in_world, wrap_angle(ypr_gt[0] + CV_PI), 2e-2);
    if (armor.pose_variants.size() == 4) {
      const auto & primary = armor.pose_variants[0];
      const auto & mirror = armor.pose_variants[1];
      CHECK(primary.is_primary);
      // 镜像解：ypr 落在另一侧（约 -36°），重投影更大但仍 < 20 px。
      CHECK(mirror.reprojection_error > primary.reprojection_error);
      CHECK(mirror.ypr_in_world[0] < 0.0);
      CHECK(mirror.reprojection_error < kDefaultMaxReprojPx);
      CHECK_NEAR(mirror.distance, 2.0, 0.12);
      // 错模型 big 两解：距离仍 ≈2 m（靠 yaw 掰 ~±60° 解释宽度），姿态与真实值明显不同。
      for (int i = 2; i < 4; ++i) {
        const auto & pose = armor.pose_variants[static_cast<std::size_t>(i)];
        CHECK(pose.type == auto_aim::big);
        CHECK_NEAR(pose.distance, 2.0, 0.2);
        CHECK(
          std::abs(wrap_angle(pose.normal_yaw_in_world - armor.normal_yaw_in_world)) > 0.3);
        CHECK(pose.reprojection_error < kDefaultMaxReprojPx);
      }
    }
    std::printf("-- small plate at 2 m, model yaw +30 deg --\n");
    for (const auto & pose : armor.pose_variants) {
      std::printf(
        "  [%d] %-5s d=%.3f m ypr_yaw=%7.2f deg normal_yaw=%7.2f deg reproj=%.3f px primary=%d\n",
        pose.solution_index, pose.type == auto_aim::big ? "big" : "small", pose.distance,
        pose.ypr_in_world[0] * 180.0 / CV_PI, pose.normal_yaw_in_world * 180.0 / CV_PI,
        pose.reprojection_error, pose.is_primary ? 1 : 0);
    }
  }
}

// ============================================================================
// 5) 重投影阈值过滤 + 主解失败清理
// ============================================================================
void test_reprojection_filter()
{
  const TestCamera cam = sentry_test_camera();

  // 先取默认阈值下的候选，用其中“最小非主解重投影”的一半作为紧阈值。
  double primary_reproj = 0.0;
  double min_other_reproj = 1e9;
  {
    SolverFixture fx("filter_base", cam, true, true);
    fx.transform.set_gimbal_angles(0.0, 0.0);
    auto armor = make_armor(
      project_armor_gimbal(cam, false, cv::Vec3d(0.5235987755982988, 0.0, 0.0), cv::Vec3d(2.0, 0.0, 0.0)),
      auto_aim::small);
    CHECK(fx.solver.solve(armor));
    CHECK(armor.pose_variants.size() == 4);
    if (armor.pose_variants.size() == 4) {
      primary_reproj = armor.pose_variants[0].reprojection_error;
      for (std::size_t i = 1; i < armor.pose_variants.size(); ++i) {
        min_other_reproj = std::min(min_other_reproj, armor.pose_variants[i].reprojection_error);
      }
    }
  }
  const double tight_threshold = std::max(primary_reproj + 1e-3, 0.5 * min_other_reproj);
  CHECK(primary_reproj < tight_threshold);
  CHECK(tight_threshold < min_other_reproj);
  std::printf(
    "-- reprojection filter: primary=%.4f px, min_other=%.4f px, tight threshold=%.4f px\n",
    primary_reproj, min_other_reproj, tight_threshold);

  {
    SolverFixture fx("filter_tight", cam, true, true, tight_threshold);
    fx.transform.set_gimbal_angles(0.0, 0.0);
    auto armor = make_armor(
      project_armor_gimbal(cam, false, cv::Vec3d(0.5235987755982988, 0.0, 0.0), cv::Vec3d(2.0, 0.0, 0.0)),
      auto_aim::small);
    CHECK(fx.solver.solve(armor));
    // 只有主解（small sol0）能通过紧阈值；镜像解/错模型解被过滤。
    CHECK(armor.pose_variants.size() == 1);
    if (!armor.pose_variants.empty()) {
      CHECK(armor.pose_variants[0].is_primary);
      CHECK(armor.pose_variants[0].type == auto_aim::small);
      CHECK(armor.pose_variants[0].solution_index == 0);
      CHECK(armor.pose_variants[0].reprojection_error <= tight_threshold + 1e-9);
    }
    CHECK(armor.normal_yaw_valid);
  }

  // 主解失败：大板误判成 small + 紧阈值 → small 拟合重投影超标，solve 返回 false；
  // 候选接口仍能给出通过阈值的 big 候选；solve 必须清理所有 Phase 1 字段。
  const auto big_points =
    project_armor_gimbal(cam, true, cv::Vec3d(0.0, 0.0, 0.0), cv::Vec3d(2.0, 0.0, 0.0));
  double mismatch_reproj = 0.0;
  {
    SolverFixture fx("filter_mismatch_base", cam, true, true);
    fx.transform.set_gimbal_angles(0.0, 0.0);
    auto armor = make_armor(big_points, auto_aim::small);
    CHECK(fx.solver.solve(armor));
    mismatch_reproj = armor.reprojection_error;
  }
  const double fail_threshold = 0.5 * mismatch_reproj;
  CHECK(mismatch_reproj > 0.5);
  std::printf(
    "-- reprojection failure: big-as-small primary reproj=%.3f px, threshold=%.3f px\n",
    mismatch_reproj, fail_threshold);
  {
    SolverFixture fx("filter_mismatch_fail", cam, true, true, fail_threshold);
    fx.transform.set_gimbal_angles(0.0, 0.0);
    auto armor = make_armor(big_points, auto_aim::small);
    // 预置陈旧字段，验证 solve 失败时会清理。
    armor.solved = true;
    armor.normal_yaw_in_world = 1.234;
    armor.normal_yaw_valid = true;
    armor.pose_variants.resize(3);
    CHECK(!fx.solver.solve(armor));
    CHECK(!armor.solved);
    CHECK(!armor.normal_yaw_valid);
    CHECK_NEAR(armor.normal_yaw_in_world, 0.0, 0.0);
    CHECK(armor.pose_variants.empty());

    // 独立候选接口：small 解都超阈值被滤掉，只剩 big 解。
    const auto standalone = fx.solver.solve_pose_variants(armor);
    CHECK(!standalone.empty());
    for (const auto & pose : standalone) {
      CHECK(pose.type == auto_aim::big);
      CHECK(pose.reprojection_error <= fail_threshold + 1e-9);
      CHECK(pose.valid);
    }
    std::printf("  solve failed as expected; standalone candidate types: ");
    for (const auto & pose : standalone) {
      std::printf("%s[%d](reproj=%.3f) ", pose.type == auto_aim::big ? "big" : "small",
                  pose.solution_index, pose.reprojection_error);
    }
    std::printf("\n");
  }
}

// ============================================================================
// 6) 性能：pose_variants 开关前后 solve 耗时
// ============================================================================
void test_performance()
{
  const TestCamera cam = sentry_test_camera();
  SolverFixture off("perf_off", cam, false, false);
  SolverFixture on("perf_on", cam, true, true);
  off.transform.set_gimbal_angles(0.0, 0.0);
  on.transform.set_gimbal_angles(0.0, 0.0);
  CHECK(!off.solver.pose_variants_enabled());
  CHECK(on.solver.pose_variants_enabled());

  // 24 组模板：small/big × 若干 yaw/距离/位置，覆盖真实候选分支。
  std::vector<auto_aim::Armor> templates;
  const double yaws[] = {-0.6, -0.2, 0.0, 0.35, 0.8};
  const cv::Vec3d xyzs[] = {
    {1.8, 0.1, 0.1}, {2.0, -0.2, 0.2}, {2.4, 0.3, 0.0}, {3.0, -0.4, 0.25}};
  for (const bool big : {false, true}) {
    for (const double yaw : yaws) {
      for (std::size_t k = 0; k < 4; ++k) {
        templates.push_back(make_armor(
          project_armor_gimbal(cam, big, cv::Vec3d(yaw, 0.0, 0.05), xyzs[k]),
          big ? auto_aim::big : auto_aim::small));
      }
    }
  }
  const std::size_t n_templates = templates.size();

  auto average_solve_us = [&](const auto_aim::Solver & solver, bool & all_solved,
                              double & avg_candidates) {
    all_solved = true;
    avg_candidates = 0.0;
    // 预热
    for (int i = 0; i < 100; ++i) {
      auto armor = templates[static_cast<std::size_t>(i) % n_templates];
      if (!solver.solve(armor)) all_solved = false;
    }
    constexpr int kIterations = 4000;
    auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < kIterations; ++i) {
      auto armor = templates[static_cast<std::size_t>(i) % n_templates];
      if (!solver.solve(armor)) all_solved = false;
      avg_candidates += static_cast<double>(armor.pose_variants.size());
    }
    const auto t1 = std::chrono::steady_clock::now();
    const double total_us =
      std::chrono::duration_cast<std::chrono::duration<double, std::micro>>(t1 - t0).count();
    avg_candidates /= static_cast<double>(kIterations);
    return total_us / static_cast<double>(kIterations);
  };

  bool off_ok = false;
  bool on_ok = false;
  double off_candidates = 0.0;
  double on_candidates = 0.0;
  const double off_us = average_solve_us(off.solver, off_ok, off_candidates);
  const double on_us = average_solve_us(on.solver, on_ok, on_candidates);
  CHECK(off_ok);
  CHECK(on_ok);
  CHECK_NEAR(off_candidates, 0.0, 0.0);
  CHECK(on_candidates >= 1.0);

  // 候选接口单测（不含主解）：单独测 solve_pose_variants 的耗时。
  double variant_us = 0.0;
  {
    constexpr int kIterations = 2000;
    auto t0 = std::chrono::steady_clock::now();
    double count_sum = 0.0;
    for (int i = 0; i < kIterations; ++i) {
      const auto & armor = templates[static_cast<std::size_t>(i) % n_templates];
      count_sum += static_cast<double>(on.solver.solve_pose_variants(armor).size());
    }
    const auto t1 = std::chrono::steady_clock::now();
    variant_us = std::chrono::duration_cast<std::chrono::duration<double, std::micro>>(t1 - t0)
                   .count() /
                 static_cast<double>(kIterations);
    CHECK(count_sum / static_cast<double>(kIterations) >= 1.0);
  }

  std::printf("-- performance (synthetic %zu templates, sentry_test camera, no noise) --\n",
              n_templates);
  std::printf("  solve (pose_variants=false): %7.2f us/call, candidates=%.2f\n", off_us,
              off_candidates);
  std::printf("  solve (pose_variants=true ) : %7.2f us/call, candidates=%.2f, overhead=%.2fx "
              "(+%.2f us)\n",
              on_us, on_candidates, on_us / off_us, on_us - off_us);
  std::printf("  solve_pose_variants alone   : %7.2f us/call\n", variant_us);
}
}  // namespace

int main()
{
  tools::logger()->set_level(tools::LogLevel::warn);
  std::printf("=== solver_pose_test ===\n");

  test_normal_yaw_direct_poses();
  test_normal_yaw_vehicle_geometry();
  test_default_compat();
  test_pose_variants_enabled();
  test_small_big_candidates();
  test_reprojection_filter();
  test_performance();

  std::printf("=== checks=%d failures=%d ===\n", checks, failures);
  if (failures == 0) {
    std::printf("=== solver_pose_test PASS ===\n");
    return 0;
  }
  std::printf("=== solver_pose_test FAIL: %d checks failed ===\n", failures);
  return 1;
}
