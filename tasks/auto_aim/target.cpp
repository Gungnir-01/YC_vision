#include "tasks/auto_aim/target.hpp"

#include <algorithm>
#include <cmath>

#include "tools/math_tools.hpp"

// ============================================================================
// Target：世界系 6 维匀速 EKF
//
// 状态：x = [x, y, z, vx, vy, vz]^T（米 / 米每秒，世界系）
// 量测：z = [x, y, z]^T（Solver 解出的装甲板中心世界坐标）
//
// 预测（匀速模型）：
//   x_{k+1} = F x_k，F = [I  dt*I; 0  I]
//   P_{k+1} = F P F^T + Q
//
// 过程噪声 Q（连续白噪声加速度模型，每个轴）：
//   Q_axis = sigma_a^2 * [dt^4/4  dt^3/2; dt^3/2  dt^2]
//   sigma_a 来自 configs 的 tracker.accel_noise，单位 m/s^2。
//   它表示“目标可能有多大的加速度”；越大越信任量测、跟踪越灵敏但更抖。
//
// 量测噪声 R = measurement_noise^2 * I3，单位 m^2。
//   它表示 PnP 位置噪声；越大越信任预测、越平滑但滞后。
//
// 局限：跟踪的是装甲板中心，不是整车旋转中心；换板会跳变。
//       后续可升级同济的整车旋转/装甲板模型（P1）。
// ============================================================================

namespace auto_aim
{
namespace
{
cv::Mat make_state(const cv::Vec3d & xyz)
{
  cv::Mat x = cv::Mat::zeros(6, 1, CV_64F);
  x.at<double>(0, 0) = xyz[0];
  x.at<double>(1, 0) = xyz[1];
  x.at<double>(2, 0) = xyz[2];
  return x;
}

cv::Mat make_initial_covariance()
{
  cv::Mat P = cv::Mat::zeros(6, 6, CV_64F);
  for (int i = 0; i < 3; ++i) P.at<double>(i, i) = 1.0;
  for (int i = 3; i < 6; ++i) P.at<double>(i, i) = 100.0;
  return P;
}

cv::Mat make_transition(double dt)
{
  cv::Mat F = cv::Mat::eye(6, 6, CV_64F);
  F.at<double>(0, 3) = dt;
  F.at<double>(1, 4) = dt;
  F.at<double>(2, 5) = dt;
  return F;
}

cv::Mat make_process_noise(double dt, double accel_noise)
{
  cv::Mat Q = cv::Mat::zeros(6, 6, CV_64F);
  const double sigma2 = accel_noise * accel_noise;
  const double dt2 = dt * dt;
  const double dt3 = dt2 * dt;
  const double dt4 = dt3 * dt;

  for (int axis = 0; axis < 3; ++axis) {
    Q.at<double>(axis, axis) = sigma2 * dt4 / 4.0;
    Q.at<double>(axis, axis + 3) = sigma2 * dt3 / 2.0;
    Q.at<double>(axis + 3, axis) = sigma2 * dt3 / 2.0;
    Q.at<double>(axis + 3, axis + 3) = sigma2 * dt2;
  }
  return Q;
}

cv::Mat make_measurement_noise(double measurement_noise)
{
  cv::Mat R = cv::Mat::eye(3, 3, CV_64F) * (measurement_noise * measurement_noise);
  return R;
}

cv::Mat make_measurement_matrix()
{
  cv::Mat H = cv::Mat::zeros(3, 6, CV_64F);
  H.at<double>(0, 0) = 1.0;
  H.at<double>(1, 1) = 1.0;
  H.at<double>(2, 2) = 1.0;
  return H;
}
}  // namespace

void Target::init(const Armor & armor, std::chrono::steady_clock::time_point timestamp)
{
  // 第一次观测：位置直接用 PnP 结果，速度未知先置 0；
  // 初始协方差给位置较小、速度很大（100），让 EKF 快速学会速度。
  ekf_ = tools::ExtendedKalmanFilter(make_state(armor.xyz_in_world), make_initial_covariance());
  timestamp_ = timestamp;
  type_ = armor.type;
  initialized_ = true;
  updated_ = true;
  update_count_ = 1;
}

void Target::update(const Armor & armor, std::chrono::steady_clock::time_point timestamp)
{
  if (!initialized_) {
    init(armor, timestamp);
    return;
  }

  const double dt = tools::delta_time(timestamp, timestamp_);
  if (dt <= 1e-6) return;

  // 断流或目标长时间不可见（>0.5 s），旧状态已经不可信；
  // 直接用当前量测重新初始化，避免速度外推到发散。
  if (dt > 0.5) {
    init(armor, timestamp);
    return;
  }

  // EKF 标准两步：先按匀速模型预测，再用 PnP 量测更新。
  // dt 来自相机帧时间戳，不是固定 1/120；丢帧时 dt 会自动变大。
  const cv::Mat F = make_transition(dt);
  const cv::Mat Q = make_process_noise(dt, params_.accel_noise);
  const cv::Mat H = make_measurement_matrix();
  const cv::Mat R = make_measurement_noise(params_.measurement_noise);

  ekf_.predict(F, Q);

  const cv::Vec3d xyz = armor.xyz_in_world;
  cv::Mat z(3, 1, CV_64F);
  z.at<double>(0, 0) = xyz[0];
  z.at<double>(1, 0) = xyz[1];
  z.at<double>(2, 0) = xyz[2];
  ekf_.update(z, H, R);

  timestamp_ = timestamp;
  update_count_++;
  updated_ = true;
}

cv::Vec3d Target::predicted_xyz(std::chrono::steady_clock::time_point timestamp) const
{
  if (!initialized_) return {};

  // 纯匀速外推：p(t) = p_now + v_now * dt。
  // 注意：这只是 EKF 状态的线性外推，不会修改 EKF；Aimer 迭代预测时反复调用。
  // 对加速/急停目标会有滞后，后续用更好的运动模型解决。
  const double dt = std::max(0.0, tools::delta_time(timestamp, timestamp_));
  return cv::Vec3d(
    ekf_.x.at<double>(0, 0) + ekf_.x.at<double>(3, 0) * dt,
    ekf_.x.at<double>(1, 0) + ekf_.x.at<double>(4, 0) * dt,
    ekf_.x.at<double>(2, 0) + ekf_.x.at<double>(5, 0) * dt);
}

cv::Vec3d Target::xyz() const
{
  if (!initialized_) return {};
  return cv::Vec3d(ekf_.x.at<double>(0, 0), ekf_.x.at<double>(1, 0), ekf_.x.at<double>(2, 0));
}

cv::Vec3d Target::velocity() const
{
  if (!initialized_) return {};
  return cv::Vec3d(ekf_.x.at<double>(3, 0), ekf_.x.at<double>(4, 0), ekf_.x.at<double>(5, 0));
}

double Target::distance() const { return cv::norm(xyz()); }

bool Target::diverged() const
{
  if (!initialized_) return false;

  // 发散判定：速度超过 max_speed、位置跑到 100 m 外、或出现 NaN/Inf，
  // 都说明 EKF 已经被错误量测带飞；Tracker 会重置目标。
  const cv::Vec3d v = velocity();
  const cv::Vec3d p = xyz();
  return cv::norm(v) > params_.max_speed || cv::norm(p) > 100.0 ||
         !std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2]);
}
}  // namespace auto_aim
