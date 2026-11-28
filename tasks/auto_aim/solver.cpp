#include "tasks/auto_aim/solver.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

// ============================================================================
// Solver：把 2D 角点变成 3D 位姿
//
// 输入：Armor.points（图像 4 角点，左上/右上/右下/左下）+ 装甲板尺寸
// 输出：Armor.xyz_in_gimbal / xyz_in_world / ypr_* / distance / reprojection_error
//
// 核心数学：
//   cv::solvePnP(3D 模型点, 2D 像素点, 相机内参, 畸变) -> rvec(旋转), tvec(平移)
//   tvec = 装甲板中心在相机系的位置（米）
//   再用 Transform 做 相机->云台->世界 变换。
//
// 为什么用 SOLVEPNP_IPPE：
//   装甲板 4 点共面，IPPE 专门解决平面 PnP，比默认迭代法更稳、更快。
//   IPPE 仍有平面位姿歧义（两个解），当前只取一个；后续可用
//   solvePnPGeneric + 时间连续性/重投影选解（P1）。
//
// 重投影误差：
//   用解出的 rvec/tvec 把 4 个 3D 点重新投回图像，和检测到的 4 个角点
//   求平均像素距离。误差过大的解直接丢弃，避免把误检送进 Tracker。
// ============================================================================

namespace auto_aim
{
namespace
{
cv::Matx33d mat_to_matx33d(const cv::Mat & matrix)
{
  cv::Matx33d result;
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      result(row, col) = matrix.at<double>(row, col);
    }
  }
  return result;
}

bool finite_vec3(const cv::Vec3d & value)
{
  return std::isfinite(value[0]) && std::isfinite(value[1]) && std::isfinite(value[2]);
}
}  // namespace

Solver::Solver(const std::string & config_path, Transform & transform) : transform_(transform)
{
  const auto yaml = tools::load(config_path);
  const auto transform_yaml = yaml["transform"];
  const auto solver_yaml = yaml["solver"];

  const auto camera_matrix =
    tools::read<std::vector<double>>(transform_yaml, "camera_matrix");
  if (camera_matrix.size() != 9) {
    throw std::runtime_error("transform.camera_matrix must contain 9 numbers");
  }
  camera_matrix_ = cv::Mat(3, 3, CV_64F);
  for (int i = 0; i < 9; ++i) camera_matrix_.at<double>(i / 3, i % 3) = camera_matrix[i];

  const auto distort_coeffs =
    tools::read<std::vector<double>>(transform_yaml, "distort_coeffs", {0, 0, 0, 0, 0});
  if (distort_coeffs.empty()) {
    throw std::runtime_error("transform.distort_coeffs must not be empty");
  }
  distort_coeffs_ = cv::Mat(1, static_cast<int>(distort_coeffs.size()), CV_64F);
  for (std::size_t i = 0; i < distort_coeffs.size(); ++i) {
    distort_coeffs_.at<double>(0, static_cast<int>(i)) = distort_coeffs[i];
  }

  // 装甲板物理尺寸（米）。这些值决定“像素尺度 -> 距离”的换算，
  // 换赛季/换装甲板后必须按实物更新，不能一直用默认值。
  const double lightbar_length = tools::read<double>(solver_yaml, "lightbar_length", 0.056);
  const double small_width = tools::read<double>(solver_yaml, "small_armor_width", 0.135);
  const double big_width = tools::read<double>(solver_yaml, "big_armor_width", 0.230);
  refine_pnp_ = tools::read<bool>(solver_yaml, "refine_pnp", true);
  max_reprojection_error_px_ =
    tools::read<double>(solver_yaml, "max_reprojection_error_px", 20.0);

  // 装甲板 3D 模型，顺序必须和 Armor.points 一致：
  //   左上、右上、右下、左下。
  // 装甲板坐标系：x 垂直板面向外，y 水平向左，z 竖直向上。
  // 原点在装甲板中心，所以 y/z 都取半宽/半高。
  const auto make_points = [lightbar_length](double width) {
    const double half_w = width * 0.5;
    const double half_h = lightbar_length * 0.5;
    return std::vector<cv::Point3f>{
      {0.0f, static_cast<float>(half_w), static_cast<float>(half_h)},    // 左上
      {0.0f, static_cast<float>(-half_w), static_cast<float>(half_h)},   // 右上
      {0.0f, static_cast<float>(-half_w), static_cast<float>(-half_h)},  // 右下
      {0.0f, static_cast<float>(half_w), static_cast<float>(-half_h)}};  // 左下
  };

  small_armor_points_ = make_points(small_width);
  big_armor_points_ = make_points(big_width);

  tools::logger()->info(
    "[Solver] lightbar={:.3f} m, small={:.3f} m, big={:.3f} m, refine_pnp={}, max_reproj={:.1f} "
    "px",
    lightbar_length, small_width, big_width, refine_pnp_, max_reprojection_error_px_);
}

bool Solver::solve(Armor & armor) const
{
  armor.solved = false;

  if (armor.points.size() != 4) return false;

  const auto & object_points =
    armor.type == ArmorType::big ? big_armor_points_ : small_armor_points_;

  // 步骤 1：IPPE 初解。失败时退回迭代法，兼容退化/极端视角。
  // rvec 是旋转向量（Rodrigues），tvec 是相机系平移（米）。
  cv::Vec3d rvec;
  cv::Vec3d tvec;
  bool ok = false;

  try {
    ok = cv::solvePnP(
      object_points, armor.points, camera_matrix_, distort_coeffs_, rvec, tvec, false,
      cv::SOLVEPNP_IPPE);
  } catch (const cv::Exception &) {
    ok = false;
  }

  if (!ok) {
    try {
      ok = cv::solvePnP(
        object_points, armor.points, camera_matrix_, distort_coeffs_, rvec, tvec, false,
        cv::SOLVEPNP_ITERATIVE);
    } catch (const cv::Exception &) {
      ok = false;
    }
  }

  if (!ok) return false;

  // 步骤 2：LM 精化。以 IPPE 为初值，最小化重投影误差；
  // 对近距离/大目标通常能改善距离和姿态的稳定性。
  if (refine_pnp_) {
    try {
      cv::solvePnPRefineLM(
        object_points, armor.points, camera_matrix_, distort_coeffs_, rvec, tvec);
    } catch (const cv::Exception &) {
      // 精化失败就保留初解
    }
  }

  // 步骤 3：检查解在相机前方且数值有限。z<=0 说明点跑到相机背后，直接丢弃。
  const cv::Vec3d xyz_in_camera(tvec[0], tvec[1], tvec[2]);
  if (!finite_vec3(xyz_in_camera) || xyz_in_camera[2] <= 0.0) return false;

  // 步骤 4：旋转向量 -> 旋转矩阵，并做 相机->云台->世界 变换。
  // 平移用 Transform（含相机安装偏移），姿态只用旋转矩阵。
  cv::Mat R_armor2camera_cv;
  cv::Rodrigues(rvec, R_armor2camera_cv);
  const cv::Matx33d R_armor2camera = mat_to_matx33d(R_armor2camera_cv);
  const cv::Matx33d R_armor2gimbal = transform_.R_camera2gimbal() * R_armor2camera;
  const cv::Matx33d R_armor2world = transform_.R_gimbal2world() * R_armor2gimbal;

  armor.xyz_in_gimbal = transform_.camera2gimbal(xyz_in_camera);
  armor.xyz_in_world = transform_.gimbal2world(armor.xyz_in_gimbal);
  if (!finite_vec3(armor.xyz_in_gimbal) || !finite_vec3(armor.xyz_in_world)) return false;

  armor.ypr_in_gimbal = tools::eulers(R_armor2gimbal);
  armor.ypr_in_world = tools::eulers(R_armor2world);
  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);
  // 步骤 5：距离 = 云台原点到装甲板中心的欧氏距离（米）。
  armor.distance = cv::norm(armor.xyz_in_gimbal);

  // 步骤 6：重投影误差 = 用解出的位姿把 4 个 3D 角点投回图像，
  // 和检测到的 4 个 2D 角点求平均像素误差。超过阈值视为不可信。
  armor.reprojection_error =
    reprojection_error(object_points, armor.points, rvec, tvec);

  if (!std::isfinite(armor.reprojection_error) ||
      armor.reprojection_error > max_reprojection_error_px_) {
    return false;
  }

  armor.solved = true;
  return true;
}

double Solver::reprojection_error(
  const std::vector<cv::Point3f> & object_points, const std::vector<cv::Point2f> & image_points,
  const cv::Vec3d & rvec, const cv::Vec3d & tvec) const
{
  std::vector<cv::Point2f> projected;
  cv::projectPoints(
    object_points, rvec, tvec, camera_matrix_, distort_coeffs_, projected);
  if (projected.size() != image_points.size() || projected.empty()) {
    return std::numeric_limits<double>::infinity();
  }

  double sum = 0.0;
  for (std::size_t i = 0; i < projected.size(); ++i) {
    sum += cv::norm(projected[i] - image_points[i]);
  }
  return sum / static_cast<double>(projected.size());
}
}  // namespace auto_aim
