// tools/trajectory.hpp — 无空气阻力弹道解算
#ifndef TOOLS__TRAJECTORY_HPP
#define TOOLS__TRAJECTORY_HPP

namespace tools
{
struct Trajectory
{
  bool unsolvable = true;
  double fly_time = 0.0;
  double pitch = 0.0;  // 抬头为正

  Trajectory() = default;

  // v0: 子弹初速度 m/s
  // d : 目标水平距离 m
  // h : 目标相对枪口高度 m
  Trajectory(double v0, double d, double h);
};
}  // namespace tools

#endif  // TOOLS__TRAJECTORY_HPP
