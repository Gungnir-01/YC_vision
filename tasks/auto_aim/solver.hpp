// tasks/auto_aim/solver.hpp — PnP 位姿解算（相机系 -> 云台系 -> 世界系）
//
// 输入：Armor.points（4 个图像角点，顺序 左上/右上/右下/左下）+ Armor.type
// 输出：Armor.xyz_in_gimbal / xyz_in_world / ypr_* / distance / reprojection_error
//
// 3D 模型：装甲板坐标系 x 垂直板面、y 水平向左、z 向上；
//          小装甲板宽 135 mm，大装甲板宽 230 mm，灯条长 56 mm（可由 yaml 覆盖）。
// 解算：solvePnP(IPPE) -> 可选 RefineLM -> 重投影误差过滤。
#ifndef AUTO_AIM__SOLVER_HPP
#define AUTO_AIM__SOLVER_HPP

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include <string>
#include <vector>

#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/transform.hpp"

namespace auto_aim
{
class Solver
{
public:
  Solver(const std::string & config_path, Transform & transform);

  // 成功则写入 armor 的 3D 字段并返回 true
  bool solve(Armor & armor) const;

  const cv::Mat & camera_matrix() const { return camera_matrix_; }

private:
  double reprojection_error(
    const std::vector<cv::Point3f> & object_points, const std::vector<cv::Point2f> & image_points,
    const cv::Vec3d & rvec, const cv::Vec3d & tvec) const;

  Transform & transform_;

  cv::Mat camera_matrix_;
  cv::Mat distort_coeffs_;

  std::vector<cv::Point3f> small_armor_points_;
  std::vector<cv::Point3f> big_armor_points_;

  bool refine_pnp_ = true;
  double max_reprojection_error_px_ = 20.0;
};
}  // namespace auto_aim

#endif  // AUTO_AIM__SOLVER_HPP
