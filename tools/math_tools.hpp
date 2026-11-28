// tools/math_tools.hpp — 四元数、欧拉角、球坐标、时间差等数学工具
#ifndef TOOLS__MATH_TOOLS_HPP
#define TOOLS__MATH_TOOLS_HPP

#include <opencv2/core.hpp>

#include <chrono>

namespace tools
{
// 四元数 w,x,y,z，语义为 body -> world 的旋转
struct Quaterniond
{
  double w = 1.0;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;

  Quaterniond() = default;
  Quaterniond(double w, double x, double y, double z) : w(w), x(x), y(y), z(z) {}

  static Quaterniond from_rotation_matrix(const cv::Matx33d & R);
  cv::Matx33d to_rotation_matrix() const;

  Quaterniond normalized() const;
  Quaterniond conjugate() const;
  Quaterniond operator*(const Quaterniond & other) const;

  // 球面线性插值，t=0 返回 a，t=1 返回 b
  static Quaterniond slerp(const Quaterniond & a, const Quaterniond & b, double t);
};

// 角度归一化到 (-pi, pi]
double limit_rad(double angle);

inline double deg2rad(double degree) { return degree * CV_PI / 180.0; }
inline double rad2deg(double radian) { return radian * 180.0 / CV_PI; }

// ypr: yaw, pitch(下正), roll；返回 R = Rz(yaw) * Ry(pitch) * Rx(roll)
cv::Matx33d rotation_matrix(const cv::Vec3d & ypr);

// 从旋转矩阵恢复 yaw, pitch(下正), roll
cv::Vec3d eulers(const cv::Matx33d & R);

// 直角坐标 -> 球坐标 (yaw, pitch, distance)
cv::Vec3d xyz2ypd(const cv::Vec3d & xyz);

// 球坐标 -> 直角坐标
cv::Vec3d ypd2xyz(const cv::Vec3d & ypd);

// a - b，单位：秒
double delta_time(
  const std::chrono::steady_clock::time_point & a,
  const std::chrono::steady_clock::time_point & b);

double limit_min_max(double input, double min, double max);
}  // namespace tools

#endif  // TOOLS__MATH_TOOLS_HPP
