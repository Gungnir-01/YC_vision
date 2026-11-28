#include "tools/trajectory.hpp"

#include <cmath>

namespace tools
{
namespace
{
constexpr double GRAVITY = 9.7833;  // m/s^2，比赛场地当地重力
}

Trajectory::Trajectory(double v0, double d, double h)
{
  // 无空气阻力抛体：
  //   h = d*tan(theta) - g*d^2 / (2*v0^2*cos^2(theta))
  // 令 a=g*d^2/(2v0^2), b=-d, c=a+h，解 a*tan^2(theta)+b*tan(theta)+c=0。
  // 两个解分别对应“高抛/低伸”；选飞行时间更短的解，缩短暴露时间。
  if (v0 <= 1.0 || d < 1e-6) {
    unsolvable = true;
    return;
  }

  const double a = GRAVITY * d * d / (2.0 * v0 * v0);
  const double b = -d;
  const double c = a + h;
  const double delta = b * b - 4.0 * a * c;

  if (delta < 0.0) {
    unsolvable = true;
    return;
  }

  const double tan_pitch_1 = (-b + std::sqrt(delta)) / (2.0 * a);
  const double tan_pitch_2 = (-b - std::sqrt(delta)) / (2.0 * a);
  const double pitch_1 = std::atan(tan_pitch_1);
  const double pitch_2 = std::atan(tan_pitch_2);
  const double cos_1 = std::cos(pitch_1);
  const double cos_2 = std::cos(pitch_2);

  if (std::abs(cos_1) < 1e-9 || std::abs(cos_2) < 1e-9) {
    unsolvable = true;
    return;
  }

  const double time_1 = d / (v0 * cos_1);
  const double time_2 = d / (v0 * cos_2);

  unsolvable = false;
  if (time_1 < time_2) {
    pitch = pitch_1;
    fly_time = time_1;
  } else {
    pitch = pitch_2;
    fly_time = time_2;
  }
}
}  // namespace tools
