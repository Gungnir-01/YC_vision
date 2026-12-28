#include "tasks/auto_aim/projection.hpp"

#include <algorithm>
#include <cmath>

namespace auto_aim
{
namespace
{
constexpr double kMinDepthM = 0.05;
constexpr double kMaxEllipseHalfAxisPx = 120.0;

double distortion_value(const cv::Mat & distort, int index)
{
  if (distort.empty()) return 0.0;
  if (distort.total() <= static_cast<std::size_t>(index)) return 0.0;
  if (distort.type() == CV_64F) return distort.at<double>(index);
  if (distort.type() == CV_32F) return static_cast<double>(distort.at<float>(index));
  cv::Mat flat = distort.reshape(1, 1);
  if (flat.type() == CV_64F) return flat.at<double>(0, index);
  if (flat.type() == CV_32F) return static_cast<double>(flat.at<float>(0, index));
  return 0.0;
}
}  // namespace

Projection::Projection(
  const cv::Mat & camera_matrix, const cv::Mat & distort_coeffs, const Transform & transform,
  cv::Size image_size)
: camera_matrix_(camera_matrix.clone()),
  distort_coeffs_(distort_coeffs.empty() ? cv::Mat() : distort_coeffs.clone()),
  transform_(transform),
  image_size_(image_size)
{
}

ProjectedPoint Projection::project_camera_point(const cv::Vec3d & xyz_in_camera) const
{
  ProjectedPoint out;
  out.depth_m = xyz_in_camera[2];
  if (
    !std::isfinite(xyz_in_camera[0]) || !std::isfinite(xyz_in_camera[1]) ||
    !std::isfinite(xyz_in_camera[2]) || xyz_in_camera[2] <= kMinDepthM) {
    out.in_front = false;
    return out;
  }
  out.in_front = true;

  const double x = xyz_in_camera[0] / xyz_in_camera[2];
  const double y = xyz_in_camera[1] / xyz_in_camera[2];
  const double r2 = x * x + y * y;
  const double k1 = distortion_value(distort_coeffs_, 0);
  const double k2 = distortion_value(distort_coeffs_, 1);
  const double p1 = distortion_value(distort_coeffs_, 2);
  const double p2 = distortion_value(distort_coeffs_, 3);
  const double k3 = distortion_value(distort_coeffs_, 4);
  const double radial = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2;
  const double xd = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
  const double yd = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;

  const double fx = camera_matrix_.at<double>(0, 0);
  const double fy = camera_matrix_.at<double>(1, 1);
  const double cx = camera_matrix_.at<double>(0, 2);
  const double cy = camera_matrix_.at<double>(1, 2);
  const double u = fx * xd + cx;
  const double v = fy * yd + cy;
  if (!std::isfinite(u) || !std::isfinite(v)) {
    out.in_front = false;
    return out;
  }
  out.px = cv::Point2f(static_cast<float>(u), static_cast<float>(v));
  out.in_image =
    u >= 0.0 && u < static_cast<double>(image_size_.width) && v >= 0.0 &&
    v < static_cast<double>(image_size_.height);
  return out;
}

ProjectedPoint Projection::project_world(const cv::Vec3d & xyz_in_world) const
{
  return project_camera_point(transform_.world2camera(xyz_in_world));
}

std::vector<std::vector<cv::Point2f>> Projection::project_polyline(
  const std::vector<cv::Vec3d> & world, bool * truncated) const
{
  std::vector<std::vector<cv::Point2f>> segments;
  std::vector<cv::Point2f> current;
  if (truncated != nullptr) *truncated = false;
  constexpr float kMargin = 260.0f;
  const float min_x = -kMargin;
  const float min_y = -kMargin;
  const float max_x = static_cast<float>(image_size_.width) + kMargin;
  const float max_y = static_cast<float>(image_size_.height) + kMargin;
  for (const auto & p : world) {
    const ProjectedPoint proj = project_world(p);
    const bool near_image =
      proj.in_front && proj.px.x >= min_x && proj.px.x <= max_x && proj.px.y >= min_y &&
      proj.px.y <= max_y;
    if (!near_image) {
      if (!current.empty()) {
        segments.push_back(std::move(current));
        current.clear();
      }
      if (truncated != nullptr) *truncated = true;
      continue;
    }
    current.push_back(proj.px);
  }
  if (!current.empty()) segments.push_back(std::move(current));
  return segments;
}

bool Projection::project_covariance(
  const cv::Vec3d & xyz_in_world, const cv::Matx33d & cov_world, cv::RotatedRect & ellipse_px,
  bool * clamped) const
{
  if (clamped != nullptr) *clamped = false;
  const ProjectedPoint center = project_world(xyz_in_world);
  if (!center.in_front) return false;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      if (!std::isfinite(cov_world(i, j))) return false;
    }
  }

  // 投影的有限差分雅可比（2x3）：把世界系位置协方差映射为像素协方差。
  // 直接用完整投影（含畸变）比线性化畸变更稳，代价仅 6 次投影。
  constexpr double kEps = 1e-3;
  cv::Mat J = cv::Mat::zeros(2, 3, CV_64F);
  for (int axis = 0; axis < 3; ++axis) {
    cv::Vec3d plus = xyz_in_world;
    cv::Vec3d minus = xyz_in_world;
    plus[axis] += kEps;
    minus[axis] -= kEps;
    const ProjectedPoint pp = project_world(plus);
    const ProjectedPoint pm = project_world(minus);
    if (!pp.in_front || !pm.in_front) return false;
    J.at<double>(0, axis) = (pp.px.x - pm.px.x) / (2.0 * kEps);
    J.at<double>(1, axis) = (pp.px.y - pm.px.y) / (2.0 * kEps);
  }
  cv::Mat P(3, 3, CV_64F);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) P.at<double>(r, c) = cov_world(r, c);
  }
  cv::Mat S = J * P * J.t();
  const double a = S.at<double>(0, 0);
  const double b = 0.5 * (S.at<double>(0, 1) + S.at<double>(1, 0));
  const double c = S.at<double>(1, 1);
  if (!std::isfinite(a) || !std::isfinite(b) || !std::isfinite(c)) return false;

  // 2x2 对称矩阵特征分解：λ1 >= λ2。
  const double trace = a + c;
  const double det = a * c - b * b;
  const double disc = std::sqrt(std::max(0.0, trace * trace * 0.25 - det));
  const double lambda1 = trace * 0.5 + disc;
  const double lambda2 = trace * 0.5 - disc;
  if (!std::isfinite(lambda1) || !std::isfinite(lambda2) || lambda1 < -1e-6 || lambda2 < -1e-6) {
    return false;
  }
  const double half1 = 2.0 * std::sqrt(std::max(0.0, lambda1));  // 2σ 半轴
  const double half2 = 2.0 * std::sqrt(std::max(0.0, lambda2));
  const double capped1 = std::min(half1, kMaxEllipseHalfAxisPx);
  const double capped2 = std::min(half2, kMaxEllipseHalfAxisPx);
  if (capped1 != half1 || capped2 != half2) {
    if (clamped != nullptr) *clamped = true;
  }
  double angle = 0.5 * std::atan2(2.0 * b, a - c);
  if (capped1 < 1.0 && capped2 < 1.0) return false;
  ellipse_px = cv::RotatedRect(
    center.px, cv::Size2f(static_cast<float>(2.0 * capped1), static_cast<float>(2.0 * capped2)),
    static_cast<float>(angle * 180.0 / CV_PI));
  return true;
}
}  // namespace auto_aim
