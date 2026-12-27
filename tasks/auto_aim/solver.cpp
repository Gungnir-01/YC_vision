#include "tasks/auto_aim/solver.hpp"

#include <algorithm>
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
//       + normal_yaw_in_world（板外法向 yaw，见下方及 armor.hpp 说明）
//
// 核心数学：
//   cv::solvePnP(3D 模型点, 2D 像素点, 相机内参, 畸变) -> rvec(旋转), tvec(平移)
//   tvec = 装甲板中心在相机系的位置（米）
//   再用 Transform 做 相机->云台->世界 变换。
//
// 为什么用 SOLVEPNP_IPPE：
//   装甲板 4 点共面，IPPE 专门解决平面 PnP，比默认迭代法更稳、更快。
//   IPPE 仍有平面位姿歧义（两个解）；主解仍取 IPPE 第一个解并 LM 精化，
//   候选接口 solve_pose_variants() 用 solvePnPGeneric 同时保留两解。
//
// 重投影误差：
//   用解出的 rvec/tvec 把 4 个 3D 点重新投回图像，和检测到的 4 个角点
//   求平均像素距离。误差过大的解直接丢弃，避免把误检送进 Tracker。
//
// 法向 yaw（Phase 1）与符号/±π 验证：
//   3D 模型点（左上/右上/右下/左下）为 (0, ±w/2, ±h/2)，模型 x 轴 =
//   R_armor2world 第一列。对一块“正对相机”的可见装甲板，OpenCV 解出的
//   R_armor2camera 把模型 +x 映到相机 +z（视线方向，相机 -> 目标），
//   变换到世界系后 R_armor2world 第一列仍是从观察者指向装甲板的视线方向；
//   而物理外法向（板面朝向观察者、由车心指向近侧板）与之相反。故：
//       n = R_armor2world * [1,0,0];
//       normal_yaw_in_world = wrap(atan2(-n_y, -n_x)) = wrap(ypr_in_world[0] + π)
//   正对相机、世界 yaw=0 的板：ypr_in_world[0]=0，normal_yaw=π；
//   旋转 θ 的可见板：ypr_in_world[0]=θ-π，normal_yaw=θ。
//   ypr_* 字段保持原样（模型 +x/视线方向），只有法向字段做了 +π 修正。
//   合成验证见 tests/solver_pose_test.cpp（近侧板外法向 ≈ π+视线方向，
//   车心 = 板心 - r*外法向，比板心更远离相机）。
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

bool finite_matx33d(const cv::Matx33d & matrix)
{
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      if (!std::isfinite(matrix(row, col))) return false;
    }
  }
  return true;
}

// 板外法向世界 yaw：由 R_armor2world 第一列（模型 +x，视线方向）取反得到
// 物理外法向，再按世界系 atan2(y, x) 求 yaw；范围 (-π, π]，与 tools::eulers 一致。
double normal_yaw_outward_in_world(const cv::Matx33d & R_armor2world)
{
  const cv::Vec3d model_x_in_world = R_armor2world * cv::Vec3d(1.0, 0.0, 0.0);
  return tools::limit_rad(std::atan2(-model_x_in_world[1], -model_x_in_world[0]));
}

struct IppeSolution
{
  cv::Vec3d rvec;
  cv::Vec3d tvec;
  int index = 0;  // 同一模型内 IPPE 返回序号：0=主解，1=平面镜像解
};

bool mat_to_vec3d(const cv::Mat & matrix, cv::Vec3d & value)
{
  if (matrix.total() != 3) return false;
  cv::Mat converted;
  if (matrix.type() == CV_64F) {
    converted = matrix;
  } else {
    matrix.convertTo(converted, CV_64F);
  }
  converted = converted.reshape(1, 1);
  if (converted.cols != 3) return false;
  value = cv::Vec3d(
    converted.at<double>(0, 0), converted.at<double>(0, 1), converted.at<double>(0, 2));
  return true;
}

// 取 IPPE 的平面双解。OpenCV >= 4.5 的 solvePnPGeneric + SOLVEPNP_IPPE 返回
// 两个解（0=重投影更优/主解，1=平面镜像解）；旧版本退回单次 solvePnP(IPPE)。
std::vector<IppeSolution> solve_ippe_solutions(
  const std::vector<cv::Point3f> & object_points, const std::vector<cv::Point2f> & image_points,
  const cv::Mat & camera_matrix, const cv::Mat & distort_coeffs)
{
  std::vector<IppeSolution> solutions;

#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 5)
  try {
    std::vector<cv::Mat> rvecs;
    std::vector<cv::Mat> tvecs;
    const int count = cv::solvePnPGeneric(
      object_points, image_points, camera_matrix, distort_coeffs, rvecs, tvecs, false,
      cv::SOLVEPNP_IPPE);
    for (int i = 0; i < count && i < static_cast<int>(rvecs.size()) &&
                    i < static_cast<int>(tvecs.size());
         ++i) {
      IppeSolution solution;
      if (!mat_to_vec3d(rvecs[static_cast<std::size_t>(i)], solution.rvec) ||
          !mat_to_vec3d(tvecs[static_cast<std::size_t>(i)], solution.tvec)) {
        continue;
      }
      solution.index = i;
      solutions.push_back(solution);
    }
  } catch (const cv::Exception &) {
    solutions.clear();
  }
  if (!solutions.empty()) return solutions;
#endif

  // 兜底：无 Generic IPPE 双解时只做一次 solvePnP(IPPE)。
  try {
    IppeSolution solution;
    if (cv::solvePnP(
          object_points, image_points, camera_matrix, distort_coeffs, solution.rvec,
          solution.tvec, false, cv::SOLVEPNP_IPPE)) {
      solution.index = 0;
      solutions.push_back(solution);
    }
  } catch (const cv::Exception &) {
    solutions.clear();
  }
  return solutions;
}

// 两个候选是否可视为同一主解（同型号 + 位置/姿态在数值误差内一致）。
bool same_as_primary(const ArmorPose & pose, const ArmorPose & primary)
{
  if (!pose.valid || pose.type != primary.type) return false;
  if (cv::norm(pose.xyz_in_gimbal - primary.xyz_in_gimbal) > 1e-3) return false;
  for (int i = 0; i < 3; ++i) {
    if (std::abs(tools::limit_rad(pose.ypr_in_gimbal[i] - primary.ypr_in_gimbal[i])) > 1e-2) {
      return false;
    }
  }
  return true;
}

// 保证主解一定在候选列表中且排在首位（is_primary=true 唯一）。
void ensure_primary_first(std::vector<ArmorPose> & variants, const ArmorPose & primary)
{
  int match = -1;
  double best_score = std::numeric_limits<double>::infinity();
  for (int i = 0; i < static_cast<int>(variants.size()); ++i) {
    const auto & candidate = variants[static_cast<std::size_t>(i)];
    if (!same_as_primary(candidate, primary)) continue;
    const double score = cv::norm(candidate.xyz_in_gimbal - primary.xyz_in_gimbal);
    if (score < best_score) {
      best_score = score;
      match = i;
    }
  }

  if (match >= 0) {
    variants[static_cast<std::size_t>(match)] = primary;
    if (match > 0) {
      std::rotate(variants.begin(), variants.begin() + match, variants.begin() + match + 1);
    }
  } else {
    // IPPE 失败/主解走 ITERATIVE 兜底等罕见情况：主解仍必须出现在候选中。
    variants.insert(variants.begin(), primary);
  }

  for (auto & pose : variants) pose.is_primary = false;
  if (!variants.empty()) variants.front().is_primary = true;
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
  // Phase 1：是否在 solve() 中顺带填充 Armor.pose_variants（small/big × IPPE 双解）。
  // 默认 false，保持 infantry/原 pipeline 行为与耗时不变；sentry 配置按需打开。
  pose_variants_ = tools::read<bool>(solver_yaml, "pose_variants", false);

  // 装甲板 3D 模型，顺序必须和 Armor.points 一致：
  //   左上、右上、右下、左下。
  // 装甲板坐标系：x 垂直板面（对正对相机的可见板，PnP 解出的 +x 指向视线/
  // 目标方向，即物理外法向的反方向；见文件头“法向 yaw”推导），
  // y 水平向左（观察者视角），z 竖直向上。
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
    "px, pose_variants={}",
    lightbar_length, small_width, big_width, refine_pnp_, max_reprojection_error_px_,
    pose_variants_);
}

bool Solver::solve(Armor & armor) const
{
  armor.solved = false;
  // 清理上一次求解可能残留的 Phase 1 字段（同一个 Armor 可能被复用）。
  armor.normal_yaw_in_world = 0.0;
  armor.normal_yaw_valid = false;
  armor.pose_variants.clear();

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

  // 步骤 7：板外法向 yaw。由 R_armor2world 第一列（模型 +x，指向视线/目标）
  // 取反得物理外法向；对正对相机的板 normal_yaw ≈ ypr_in_world[0] + π。
  // 详见文件头与 armor.hpp 的推导；ypr_in_world 本身保持原样。
  const double normal_yaw_in_world = normal_yaw_outward_in_world(R_armor2world);
  if (!std::isfinite(normal_yaw_in_world)) return false;

  armor.solved = true;
  armor.normal_yaw_in_world = normal_yaw_in_world;
  armor.normal_yaw_valid = true;

  // 步骤 8：按配置生成 small/big × IPPE 双解候选，并保证主解在首位。
  if (pose_variants_) {
    ArmorPose primary;
    primary.type = armor.type;
    primary.valid = true;
    primary.reprojection_error = armor.reprojection_error;
    primary.xyz_in_gimbal = armor.xyz_in_gimbal;
    primary.xyz_in_world = armor.xyz_in_world;
    primary.ypr_in_gimbal = armor.ypr_in_gimbal;
    primary.ypr_in_world = armor.ypr_in_world;
    primary.normal_yaw_in_world = armor.normal_yaw_in_world;
    primary.distance = armor.distance;
    primary.solution_index = 0;
    primary.is_primary = true;

    armor.pose_variants = solve_pose_variants(armor);
    ensure_primary_first(armor.pose_variants, primary);
  }

  return true;
}

bool Solver::build_armor_pose(
  const std::vector<cv::Point3f> & object_points, const std::vector<cv::Point2f> & image_points,
  ArmorType type, const cv::Vec3d & rvec, const cv::Vec3d & tvec, int solution_index,
  ArmorPose & pose) const
{
  pose = ArmorPose{};
  pose.type = type;
  pose.solution_index = solution_index;

  // 过滤 1：平移有限且在相机前方（z>0，与 solve() 主解一致）。
  if (!finite_vec3(rvec) || !finite_vec3(tvec)) return false;
  const cv::Vec3d xyz_in_camera(tvec[0], tvec[1], tvec[2]);
  if (xyz_in_camera[2] <= 0.0) return false;

  // 相机->云台->世界（与 solve() 完全相同的变换与角点/模型约定）。
  cv::Mat R_armor2camera_cv;
  try {
    cv::Rodrigues(rvec, R_armor2camera_cv);
  } catch (const cv::Exception &) {
    return false;
  }
  if (
    R_armor2camera_cv.rows != 3 || R_armor2camera_cv.cols != 3 ||
    R_armor2camera_cv.type() != CV_64F) {
    return false;
  }
  const cv::Matx33d R_armor2camera = mat_to_matx33d(R_armor2camera_cv);
  if (!finite_matx33d(R_armor2camera)) return false;
  const cv::Matx33d R_armor2gimbal = transform_.R_camera2gimbal() * R_armor2camera;
  const cv::Matx33d R_armor2world = transform_.R_gimbal2world() * R_armor2gimbal;
  if (!finite_matx33d(R_armor2gimbal) || !finite_matx33d(R_armor2world)) return false;

  pose.xyz_in_gimbal = transform_.camera2gimbal(xyz_in_camera);
  pose.xyz_in_world = transform_.gimbal2world(pose.xyz_in_gimbal);
  if (!finite_vec3(pose.xyz_in_gimbal) || !finite_vec3(pose.xyz_in_world)) return false;

  pose.ypr_in_gimbal = tools::eulers(R_armor2gimbal);
  pose.ypr_in_world = tools::eulers(R_armor2world);
  if (!finite_vec3(pose.ypr_in_gimbal) || !finite_vec3(pose.ypr_in_world)) return false;

  pose.normal_yaw_in_world = normal_yaw_outward_in_world(R_armor2world);
  if (!std::isfinite(pose.normal_yaw_in_world)) return false;

  pose.distance = cv::norm(pose.xyz_in_gimbal);
  if (!std::isfinite(pose.distance)) return false;

  // 过滤 2：与主解同一重投影指标（4 角点平均像素误差）及阈值。
  pose.reprojection_error = reprojection_error(object_points, image_points, rvec, tvec);
  if (
    !std::isfinite(pose.reprojection_error) ||
    pose.reprojection_error > max_reprojection_error_px_) {
    return false;
  }

  pose.valid = true;
  return true;
}

std::vector<ArmorPose> Solver::solve_pose_variants(const Armor & armor) const
{
  std::vector<ArmorPose> variants;
  if (armor.points.size() != 4) return variants;

  // 固定顺序：先 armor.type 对应模型，再另一尺寸模型；每个模型内按 IPPE 返回顺序
  // （index 0 为主解、1 为平面镜像解）。被过滤的解直接剔除。
  const ArmorType model_types[2] = {
    armor.type, armor.type == ArmorType::big ? ArmorType::small : ArmorType::big};

  for (const ArmorType type : model_types) {
    const auto & object_points = type == ArmorType::big ? big_armor_points_ : small_armor_points_;
    const auto solutions = solve_ippe_solutions(
      object_points, armor.points, camera_matrix_, distort_coeffs_);

    for (const auto & solution : solutions) {
      cv::Vec3d rvec = solution.rvec;
      cv::Vec3d tvec = solution.tvec;

      // 逐解 LM 精化；与主解一致：refine_pnp=false 时跳过，LM 抛异常则保留初解。
      if (refine_pnp_) {
        if (!finite_vec3(rvec) || !finite_vec3(tvec)) continue;
        try {
          cv::solvePnPRefineLM(
            object_points, armor.points, camera_matrix_, distort_coeffs_, rvec, tvec);
        } catch (const cv::Exception &) {
          // 精化失败就保留 IPPE 初解
        }
      }

      ArmorPose pose;
      if (!build_armor_pose(
            object_points, armor.points, type, rvec, tvec, solution.index, pose)) {
        continue;
      }
      // 主型号 + IPPE 第 0 解视为主解候选；solve() 会用实际主解替换/校验。
      pose.is_primary = (type == armor.type && solution.index == 0);
      variants.push_back(pose);
    }
  }

  return variants;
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
