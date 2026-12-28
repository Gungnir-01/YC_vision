// tasks/auto_aim/solver.hpp — PnP 位姿解算（相机系 -> 云台系 -> 世界系）
//
// 输入：Armor.points（4 个图像角点，顺序 左上/右上/右下/左下）+ Armor.type
// 输出：Armor.xyz_in_gimbal / xyz_in_world / ypr_* / distance / reprojection_error
//       + normal_yaw_in_world（板外法向，见 armor.hpp 推导）
//
// 3D 模型：装甲板坐标系 x 垂直板面（朝视线/目标方向）、y 水平向左、z 向上；
//          小装甲板宽 135 mm，大装甲板宽 230 mm，灯条长 56 mm（可由 yaml 覆盖）。
// 解算：solvePnP(IPPE) -> 可选 RefineLM -> 重投影误差过滤。
//
// Phase 1 候选接口：
//   solve_pose_variants() 对 small/big 两种模型各用 solvePnPGeneric(SOLVEPNP_IPPE)
//   取两解并逐解 LM 精化，过滤后按固定顺序返回 ArmorPose 列表；
//   solver.pose_variants=true（默认 false）时 solve() 顺带填入 Armor.pose_variants。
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

  // 成功则写入 armor 的 3D 字段并返回 true。
  // 主解行为与原实现完全兼容（IPPE + 可选 LM + 原阈值/结果），额外填写
  // normal_yaw_in_world / normal_yaw_valid；若配置 solver.pose_variants=true，
  // 再填充 armor.pose_variants（首元素为主解，至少包含主解）。
  bool solve(Armor & armor) const;

  // 生成装甲板位姿候选（不修改 armor；只读 armor.points / armor.type）：
  //   - 对 armor.type 对应模型和另一尺寸模型各用 IPPE 取两解（solvePnPGeneric；
  //     旧 OpenCV 不可用时退回单次 solvePnP IPPE）；
  //   - 逐解 solvePnPRefineLM（refine_pnp=false 时跳过 LM，与主解一致）；
  //   - 过滤：相机系 z>0、平移/位置/姿态/重投影有限、平均重投影误差 <=
  //     max_reprojection_error_px；保留的候选 valid=true；
  //   - 排序固定：[armor.type 的 IPPE sol0, sol1, 另一型号的 IPPE sol0, sol1]，
  //     被过滤的解直接剔除；首元素（主型号 sol0）is_primary=true，正常即 solve()
  //     的主解（solve() 会额外保证主解一定在首位）。
  //   - 相同输入结果确定可重复；armor.points 不是 4 点或 IPPE 全部失败时返回空。
  std::vector<ArmorPose> solve_pose_variants(const Armor & armor) const;

  // 是否启用 Armor::pose_variants 自动填充（configs: solver.pose_variants，默认 false）。
  bool pose_variants_enabled() const { return pose_variants_; }

  const cv::Mat & camera_matrix() const { return camera_matrix_; }
  const cv::Mat & distort_coeffs() const { return distort_coeffs_; }

private:
  double reprojection_error(
    const std::vector<cv::Point3f> & object_points, const std::vector<cv::Point2f> & image_points,
    const cv::Vec3d & rvec, const cv::Vec3d & tvec) const;

  // 把单个 PnP 解（rvec/tvec）转换到云台/世界系并做全部过滤；通过则填充 pose。
  bool build_armor_pose(
    const std::vector<cv::Point3f> & object_points,
    const std::vector<cv::Point2f> & image_points, ArmorType type, const cv::Vec3d & rvec,
    const cv::Vec3d & tvec, int solution_index, ArmorPose & pose) const;

  Transform & transform_;

  cv::Mat camera_matrix_;
  cv::Mat distort_coeffs_;

  std::vector<cv::Point3f> small_armor_points_;
  std::vector<cv::Point3f> big_armor_points_;

  bool refine_pnp_ = true;
  bool pose_variants_ = false;
  double max_reprojection_error_px_ = 20.0;
};
}  // namespace auto_aim

#endif  // AUTO_AIM__SOLVER_HPP
