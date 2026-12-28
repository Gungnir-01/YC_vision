// tasks/auto_aim/projection.hpp — 世界系预测点/协方差到像素的投影（只读可视化用）
//
// 输入当前帧的 Transform 快照与相机内参 K/畸变 D；不改任何算法状态。
// 近平面阈值 0.05 m：后方/过近的点不投影，折线在无效点处断开，避免像素爆炸。
#ifndef AUTO_AIM__PROJECTION_HPP
#define AUTO_AIM__PROJECTION_HPP

#include <opencv2/core.hpp>

#include <string>
#include <vector>

#include "tasks/auto_aim/transform.hpp"

namespace auto_aim
{
struct ProjectedPoint
{
  bool in_front = false;
  bool in_image = false;
  cv::Point2f px{0.0f, 0.0f};
  double depth_m = 0.0;
};

class Projection
{
public:
  Projection(
    const cv::Mat & camera_matrix, const cv::Mat & distort_coeffs,
    const Transform & transform, cv::Size image_size);

  ProjectedPoint project_world(const cv::Vec3d & xyz_in_world) const;

  // 返回按“连续可见（在相机前方）”切分后的图像折线；不连接跨越后方点的线段。
  // truncated 非空时，若曾丢弃后方/过近点则置 true。
  std::vector<std::vector<cv::Point2f>> project_polyline(
    const std::vector<cv::Vec3d> & world, bool * truncated = nullptr) const;

  // 用投影的有限差分雅可比把 3x3 世界位置协方差映射为图像 2σ 椭圆。
  // 任一点在后方、协方差非有限或特征值为负时返回 false；过大时夹紧并置 clamped=true。
  bool project_covariance(
    const cv::Vec3d & xyz_in_world, const cv::Matx33d & cov_world, cv::RotatedRect & ellipse_px,
    bool * clamped = nullptr) const;

  const cv::Size & image_size() const { return image_size_; }

private:
  ProjectedPoint project_camera_point(const cv::Vec3d & xyz_in_camera) const;

  cv::Mat camera_matrix_;
  cv::Mat distort_coeffs_;
  Transform transform_;
  cv::Size image_size_;
};
}  // namespace auto_aim

#endif  // AUTO_AIM__PROJECTION_HPP
