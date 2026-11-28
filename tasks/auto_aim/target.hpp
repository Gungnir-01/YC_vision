// tasks/auto_aim/target.hpp — 世界系 6 维匀速模型 EKF
//
// 状态 x = [x,y,z,vx,vy,vz]，量测 z = [x,y,z]，全部世界系、米/米每秒。
// 预测为匀速模型；Q 用 accel_noise 构造连续白噪声加速度模型；
// R 用 measurement_noise 构造。predicted_xyz() 给 Aimer 做提前量。
//
// 局限：跟踪装甲板中心，不是整车中心；换板会跳变（P1 升级点）。
#ifndef AUTO_AIM__TARGET_HPP
#define AUTO_AIM__TARGET_HPP

#include <opencv2/core.hpp>

#include <chrono>

#include "tasks/auto_aim/armor.hpp"
#include "tools/extended_kalman_filter.hpp"

namespace auto_aim
{
struct TargetParams
{
  double accel_noise = 5.0;        // m/s^2，过程噪声
  double measurement_noise = 0.05; // m，PnP 位置噪声
  double max_speed = 20.0;         // m/s，发散判定
};

class Target
{
public:
  Target() = default;
  explicit Target(const TargetParams & params) : params_(params) {}

  void init(const Armor & armor, std::chrono::steady_clock::time_point timestamp);
  void update(const Armor & armor, std::chrono::steady_clock::time_point timestamp);

  cv::Vec3d predicted_xyz(std::chrono::steady_clock::time_point timestamp) const;
  cv::Vec3d xyz() const;
  cv::Vec3d velocity() const;

  double distance() const;
  bool diverged() const;
  bool initialized() const { return initialized_; }
  bool updated() const { return updated_; }
  void clear_updated() { updated_ = false; }

  ArmorType type() const { return type_; }
  std::chrono::steady_clock::time_point last_update() const { return timestamp_; }
  int update_count() const { return update_count_; }

private:
  TargetParams params_;
  tools::ExtendedKalmanFilter ekf_;
  std::chrono::steady_clock::time_point timestamp_{};
  ArmorType type_ = small;
  bool initialized_ = false;
  bool updated_ = false;
  int update_count_ = 0;
};
}  // namespace auto_aim

#endif  // AUTO_AIM__TARGET_HPP
