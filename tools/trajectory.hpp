// tools/trajectory.hpp — 真空/线性空气阻力统一弹道解算
#ifndef TOOLS__TRAJECTORY_HPP
#define TOOLS__TRAJECTORY_HPP

#include <vector>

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

// 弹道采样点：相对枪口原点的水平距离与高度（m）。
// 与 Trajectory 使用同一线性阻力模型与重力常量；用于把 EKF 提前弹道画到屏幕上。
struct BallisticSample
{
  double time = 0.0;      // s
  double horizontal = 0.0; // m
  double height = 0.0;     // m，向上为正
};

// 在 [0, fly_time] 上等间隔采样 n 个点（n>=2）。真空/阻力均使用与
// Trajectory 代数一致的解析式；小 k 用级数展开避免数值抵消。
// 首点 (0,0,0)，末点 (d, h)（与 Trajectory 的命中点一致）。
std::vector<BallisticSample> sample_ballistic(
  double v0, double pitch_up, double k, double fly_time, int n = 25);
}  // namespace tools

#endif  // TOOLS__TRAJECTORY_HPP
