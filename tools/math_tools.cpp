#include "tools/math_tools.hpp"

#include <algorithm>
#include <cmath>

namespace tools
{
Quaterniond Quaterniond::from_rotation_matrix(const cv::Matx33d & R)
{
  const double trace = R(0, 0) + R(1, 1) + R(2, 2);
  Quaterniond q;

  if (trace > 0.0) {
    const double s = std::sqrt(trace + 1.0) * 2.0;
    q.w = 0.25 * s;
    q.x = (R(2, 1) - R(1, 2)) / s;
    q.y = (R(0, 2) - R(2, 0)) / s;
    q.z = (R(1, 0) - R(0, 1)) / s;
  } else if (R(0, 0) > R(1, 1) && R(0, 0) > R(2, 2)) {
    const double s = std::sqrt(1.0 + R(0, 0) - R(1, 1) - R(2, 2)) * 2.0;
    q.w = (R(2, 1) - R(1, 2)) / s;
    q.x = 0.25 * s;
    q.y = (R(0, 1) + R(1, 0)) / s;
    q.z = (R(0, 2) + R(2, 0)) / s;
  } else if (R(1, 1) > R(2, 2)) {
    const double s = std::sqrt(1.0 + R(1, 1) - R(0, 0) - R(2, 2)) * 2.0;
    q.w = (R(0, 2) - R(2, 0)) / s;
    q.x = (R(0, 1) + R(1, 0)) / s;
    q.y = 0.25 * s;
    q.z = (R(1, 2) + R(2, 1)) / s;
  } else {
    const double s = std::sqrt(1.0 + R(2, 2) - R(0, 0) - R(1, 1)) * 2.0;
    q.w = (R(1, 0) - R(0, 1)) / s;
    q.x = (R(0, 2) + R(2, 0)) / s;
    q.y = (R(1, 2) + R(2, 1)) / s;
    q.z = 0.25 * s;
  }

  return q.normalized();
}

cv::Matx33d Quaterniond::to_rotation_matrix() const
{
  const double xx = x * x;
  const double yy = y * y;
  const double zz = z * z;
  const double xy = x * y;
  const double xz = x * z;
  const double yz = y * z;
  const double wx = w * x;
  const double wy = w * y;
  const double wz = w * z;

  return cv::Matx33d(
    1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy),
    2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx),
    2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy));
}

Quaterniond Quaterniond::normalized() const
{
  const double norm = std::sqrt(w * w + x * x + y * y + z * z);
  if (norm < 1e-12) return Quaterniond{};
  return Quaterniond(w / norm, x / norm, y / norm, z / norm);
}

Quaterniond Quaterniond::conjugate() const { return Quaterniond(w, -x, -y, -z); }

Quaterniond Quaterniond::operator*(const Quaterniond & other) const
{
  return Quaterniond(
    w * other.w - x * other.x - y * other.y - z * other.z,
    w * other.x + x * other.w + y * other.z - z * other.y,
    w * other.y - x * other.z + y * other.w + z * other.x,
    w * other.z + x * other.y - y * other.x + z * other.w);
}

Quaterniond Quaterniond::slerp(const Quaterniond & a, const Quaterniond & b, double t)
{
  Quaterniond q0 = a.normalized();
  Quaterniond q1 = b.normalized();

  double dot = q0.w * q1.w + q0.x * q1.x + q0.y * q1.y + q0.z * q1.z;
  if (dot < 0.0) {
    q1 = Quaterniond(-q1.w, -q1.x, -q1.y, -q1.z);
    dot = -dot;
  }

  if (dot > 0.9995) {
    return Quaterniond(
             q0.w + t * (q1.w - q0.w), q0.x + t * (q1.x - q0.x), q0.y + t * (q1.y - q0.y),
             q0.z + t * (q1.z - q0.z))
      .normalized();
  }

  const double theta_0 = std::acos(std::clamp(dot, -1.0, 1.0));
  const double sin_theta_0 = std::sin(theta_0);
  const double s0 = std::sin((1.0 - t) * theta_0) / sin_theta_0;
  const double s1 = std::sin(t * theta_0) / sin_theta_0;

  return Quaterniond(
           s0 * q0.w + s1 * q1.w, s0 * q0.x + s1 * q1.x, s0 * q0.y + s1 * q1.y,
           s0 * q0.z + s1 * q1.z)
    .normalized();
}

double limit_rad(double angle)
{
  while (angle > CV_PI) angle -= 2.0 * CV_PI;
  while (angle <= -CV_PI) angle += 2.0 * CV_PI;
  return angle;
}

cv::Matx33d rotation_matrix(const cv::Vec3d & ypr)
{
  const double yaw = ypr[0];
  const double pitch = ypr[1];
  const double roll = ypr[2];

  const double cy = std::cos(yaw);
  const double sy = std::sin(yaw);
  const double cp = std::cos(pitch);
  const double sp = std::sin(pitch);
  const double cr = std::cos(roll);
  const double sr = std::sin(roll);

  return cv::Matx33d(
    cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
    sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
    -sp, cp * sr, cp * cr);
}

cv::Vec3d eulers(const cv::Matx33d & R)
{
  const double sin_pitch = std::clamp(-R(2, 0), -1.0, 1.0);
  const double pitch = std::asin(sin_pitch);

  double yaw = 0.0;
  double roll = 0.0;

  if (std::abs(sin_pitch) < 0.999999) {
    yaw = std::atan2(R(1, 0), R(0, 0));
    roll = std::atan2(R(2, 1), R(2, 2));
  } else {
    // 万向锁附近，roll 与 yaw 耦合；把 yaw 置 0，解出等效 roll
    yaw = 0.0;
    roll = std::atan2(R(0, 1), R(1, 1));
  }

  return cv::Vec3d(limit_rad(yaw), limit_rad(pitch), limit_rad(roll));
}

cv::Vec3d xyz2ypd(const cv::Vec3d & xyz)
{
  const double x = xyz[0];
  const double y = xyz[1];
  const double z = xyz[2];

  return cv::Vec3d(
    std::atan2(y, x), std::atan2(z, std::sqrt(x * x + y * y)), std::sqrt(x * x + y * y + z * z));
}

cv::Vec3d ypd2xyz(const cv::Vec3d & ypd)
{
  const double yaw = ypd[0];
  const double pitch = ypd[1];
  const double distance = ypd[2];

  const double cp = std::cos(pitch);
  return cv::Vec3d(
    distance * cp * std::cos(yaw), distance * cp * std::sin(yaw), distance * std::sin(pitch));
}

double delta_time(
  const std::chrono::steady_clock::time_point & a,
  const std::chrono::steady_clock::time_point & b)
{
  return std::chrono::duration<double>(a - b).count();
}

double limit_min_max(double input, double min, double max)
{
  if (input > max) return max;
  if (input < min) return min;
  return input;
}
}  // namespace tools
