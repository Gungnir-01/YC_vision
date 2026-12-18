// tools/trajectory.hpp — 真空/线性空气阻力统一弹道解算
#ifndef TOOLS__TRAJECTORY_HPP
#define TOOLS__TRAJECTORY_HPP

namespace tools
{
// 弹道解：给定初速、水平距离、目标相对高度，求抬头角和飞行时间。
//
// 物理模型（线性空气阻力，k=0 时退化为真空）：
//   dvx/dt = -k*vx
//   dvz/dt = -g - k*vz
//
// 其中 k 是线性阻力系数，单位 1/s。真实弹丸不是严格线性阻力，但
// 在 20~30 m/s、5~10 m 的比赛距离内，线性模型足以描述“速度越快、阻力越大”
// 的主要误差；k 必须用实弹弹着点/测速数据标定。
struct Trajectory
{
  bool unsolvable = true;
  double fly_time = 0.0;
  double pitch = 0.0;  // 抬头为正，单位 rad

  Trajectory() = default;

  // v0: 子弹初速度 m/s（必须 > 1）
  // d : 目标水平距离 m（必须 > 1e-6）
  // h : 目标相对枪口的竖直高度 m（向上为正，可负）
  // k : 线性阻力系数 1/s；k=0 表示真空弹道，保留原闭式解
  Trajectory(double v0, double d, double h, double k = 0.0);
};
}  // namespace tools

#endif  // TOOLS__TRAJECTORY_HPP
