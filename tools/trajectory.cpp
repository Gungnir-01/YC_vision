#include "tools/trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace tools
{
namespace
{
constexpr double GRAVITY = 9.7833;  // m/s^2，比赛场地当地重力
constexpr double PI = 3.14159265358979323846;
constexpr double MAX_PITCH = PI / 3.0;  // 云台俯仰安全范围 ±60°，与参考实现一致
constexpr double MIN_PITCH = -PI / 3.0;

// 真空弹道闭式解（原实现，保留为 k=0 的精确路径）。
bool solve_vacuum(double v0, double d, double h, double & pitch, double & fly_time)
{
  const double a = GRAVITY * d * d / (2.0 * v0 * v0);
  const double b = -d;
  const double c = a + h;
  const double delta = b * b - 4.0 * a * c;
  if (delta < 0.0) return false;

  const double tan_pitch_1 = (-b + std::sqrt(delta)) / (2.0 * a);
  const double tan_pitch_2 = (-b - std::sqrt(delta)) / (2.0 * a);
  const double pitch_1 = std::atan(tan_pitch_1);
  const double pitch_2 = std::atan(tan_pitch_2);
  const double cos_1 = std::cos(pitch_1);
  const double cos_2 = std::cos(pitch_2);
  if (std::abs(cos_1) < 1e-9 || std::abs(cos_2) < 1e-9) return false;

  const double time_1 = d / (v0 * cos_1);
  const double time_2 = d / (v0 * cos_2);
  if (time_1 < time_2) {
    pitch = pitch_1;
    fly_time = time_1;
  } else {
    pitch = pitch_2;
    fly_time = time_2;
  }
  return true;
}

struct DragEval
{
  double f = 0.0;       // z(theta) - h
  double time = 0.0;    // 飞到水平距离 d 的时间
  bool ok = false;
};

// 线性阻力下，给定抬头角 theta，飞到水平距离 d 时的竖直高度与飞行时间。
//
// 解析解：
//   r = k*d/(v0*cos(theta))           （0 < r < 1）
//   t = -ln(1-r)/k
//   z = v0*sin(theta)*r/k + g*(r + ln(1-r))/k^2
//
// 第二个式子把 g 项整理成 r + ln(1-r)，避免小 k 时两个大数相减。
DragEval eval_drag(double theta, double v0, double d, double h, double k)
{
  DragEval out;
  const double c = std::cos(theta);
  const double s = std::sin(theta);
  if (c <= 1e-9) return out;

  const double r = k * d / (v0 * c);
  if (!(r > 0.0 && r < 1.0 - 1e-12)) return out;

  const double log1mr = std::log1p(-r);
  const double z = v0 * s * r / k + GRAVITY * (r + log1mr) / (k * k);
  if (!std::isfinite(z)) return out;

  out.f = z - h;
  out.time = -log1mr / k;
  out.ok = std::isfinite(out.time);
  return out;
}

// 线性阻力没有初等闭式反解，用“扫描 + 二分”求 pitch。
// 扫描 [-60°, 60°]，收集所有 f=0 根，选择飞行时间最短的解（低伸弹道）。
// 这样不会像牛顿法一样在低/高弧两个根之间跳变，也不依赖 Ceres/Eigen。
bool solve_drag(double v0, double d, double h, double k, double & pitch, double & fly_time)
{
  // 在 ±60° 内，cos(theta) 最小为 cos(60°)=0.5。
  // 若 k*d/v0 >= 0.5，则所有允许角度都有 r>=1，子弹追不上水平距离，无解。
  if (k * d / v0 >= std::cos(MAX_PITCH)) return false;

  constexpr int SAMPLES = 720;
  std::vector<double> roots;
  roots.reserve(4);

  const auto record_root = [&roots](double value) {
    for (const double existing : roots) {
      if (std::abs(existing - value) < 1e-6) return;
    }
    roots.push_back(value);
  };

  double prev_theta = MIN_PITCH;
  DragEval prev = eval_drag(prev_theta, v0, d, h, k);

  for (int i = 1; i <= SAMPLES; ++i) {
    const double theta = MIN_PITCH + (MAX_PITCH - MIN_PITCH) * i / SAMPLES;
    const DragEval current = eval_drag(theta, v0, d, h, k);

    if (prev.ok && current.ok) {
      if (std::abs(current.f) < 1e-10) {
        record_root(theta);
      } else if (prev.f * current.f < 0.0) {
        double a = prev_theta;
        double b = theta;
        double fa = prev.f;
        for (int iter = 0; iter < 80; ++iter) {
          const double mid = 0.5 * (a + b);
          const DragEval em = eval_drag(mid, v0, d, h, k);
          if (!em.ok) break;
          if (std::abs(em.f) < 1e-11 || (b - a) < 1e-10) {
            a = b = mid;
            break;
          }
          if (fa * em.f <= 0.0) {
            b = mid;
          } else {
            a = mid;
            fa = em.f;
          }
        }
        record_root(0.5 * (a + b));
      }
    }

    prev_theta = theta;
    prev = current;
  }

  if (roots.empty()) return false;

  double best_pitch = 0.0;
  double best_time = std::numeric_limits<double>::infinity();
  for (const double root : roots) {
    const DragEval e = eval_drag(root, v0, d, h, k);
    if (!e.ok || !std::isfinite(e.time)) continue;
    if (e.time < best_time) {
      best_time = e.time;
      best_pitch = root;
    }
  }

  if (!std::isfinite(best_time) || !std::isfinite(best_pitch)) return false;
  pitch = best_pitch;
  fly_time = best_time;
  return true;
}
}  // namespace

Trajectory::Trajectory(double v0, double d, double h, double k)
{
  if (!std::isfinite(v0) || !std::isfinite(d) || !std::isfinite(h) || !std::isfinite(k)) {
    unsolvable = true;
    return;
  }
  if (v0 <= 1.0 || d < 1e-6) {
    unsolvable = true;
    return;
  }
  if (k < 0.0) k = 0.0;

  if (k < 1e-9) {
    // 阻力可忽略：走真空闭式解，保证与旧版本完全一致。
    if (solve_vacuum(v0, d, h, pitch, fly_time)) {
      unsolvable = false;
    }
    return;
  }

  if (solve_drag(v0, d, h, k, pitch, fly_time)) {
    unsolvable = false;
  }
}

std::vector<BallisticSample> sample_ballistic(
  double v0, double pitch_up, double k, double fly_time, int n)
{
  std::vector<BallisticSample> samples;
  if (
    !std::isfinite(v0) || v0 <= 1.0 || !std::isfinite(pitch_up) || !std::isfinite(k) ||
    !std::isfinite(fly_time) || fly_time <= 0.0 || n < 2) {
    return samples;
  }
  if (k < 0.0) k = 0.0;

  const double cos_pitch = std::cos(pitch_up);
  const double sin_pitch = std::sin(pitch_up);
  samples.reserve(static_cast<std::size_t>(n));
  for (int i = 0; i < n; ++i) {
    const double t = fly_time * static_cast<double>(i) / static_cast<double>(n - 1);
    BallisticSample sample;
    sample.time = t;
    if (k < 1e-9) {
      sample.horizontal = v0 * cos_pitch * t;
      sample.height = v0 * sin_pitch * t - 0.5 * GRAVITY * t * t;
    } else {
      const double u = k * t;
      double phi1 = 1.0;  // (1 - e^-u) / u
      double psi = 0.0;   // (phi1 - 1) / u
      if (u < 1e-4) {
        // 小 k 时用级数，避免 (1-e^-u)/u 与 (phi1-1)/u 的抵消误差。
        const double u2 = u * u;
        const double u3 = u2 * u;
        const double u4 = u3 * u;
        phi1 = 1.0 - u / 2.0 + u2 / 6.0 - u3 / 24.0 + u4 / 120.0;
        psi = -1.0 / 2.0 + u / 6.0 - u2 / 24.0 + u3 / 120.0 - u4 / 720.0;
      } else {
        phi1 = -std::expm1(-u) / u;
        psi = (phi1 - 1.0) / u;
      }
      sample.horizontal = v0 * cos_pitch * t * phi1;
      sample.height =
        v0 * sin_pitch * t * phi1 + GRAVITY * t * t * psi;
    }
    samples.push_back(sample);
  }
  return samples;
}
}  // namespace tools
