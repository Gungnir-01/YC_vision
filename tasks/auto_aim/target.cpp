#include "tasks/auto_aim/target.hpp"

#include <algorithm>
#include <cmath>

#include "tools/math_tools.hpp"

// ============================================================================
// Target：cv6 单板 6 维 EKF + vehicle 整车 11 维 EKF
//
// cv6（默认，保持原行为）：
//   状态 x = [x, y, z, vx, vy, vz]^T（米 / 米每秒，世界系）
//   量测 z = [x, y, z]^T（装甲板中心）
//
// vehicle（同济 11 维思路）：
//   状态 x = [x, vx, y, vy, z, vz, a, w, r, l, h]^T
//   第 k 块板：
//     theta_k = a + k * 2*pi / armor_num
//     r_k     = r + (k%2) * l
//     z_k     = z + (k%2) * h
//     p_k     = [x + r_k cos(theta_k), y + r_k sin(theta_k), z_k]
//     psi_k   = theta_k（板外法向世界 yaw）
//   量测 z = [p_x, p_y, p_z, psi]^T（可选只用位置）。
//
// EKF 更新说明：ExtendedKalmanFilter::update 计算 z - H x，而本模型的量测方程
// 是非线性的；因此这里先算真实残差 y = z_obs - h(x_pred)，再构造
// z_eff = H * x_pred + y 传给通用 EKF，使 update 内部得到的残差正是 y。
// ============================================================================

namespace auto_aim
{
namespace
{
constexpr int kX = 0;
constexpr int kVX = 1;
constexpr int kY = 2;
constexpr int kVY = 3;
constexpr int kZ = 4;
constexpr int kVZ = 5;
constexpr int kA = 6;
constexpr int kW = 7;
constexpr int kR = 8;
constexpr int kL = 9;
constexpr int kH = 10;
constexpr int kN = 11;
constexpr int kMaxArmorNum = 4;
constexpr double kMaxVehicleDt = 0.5;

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

bool finite_vec(const cv::Vec3d & value)
{
  return std::isfinite(value[0]) && std::isfinite(value[1]) && std::isfinite(value[2]);
}

int clamp_armor_num(int value)
{
  if (value < 2) return 2;
  if (value > kMaxArmorNum) return kMaxArmorNum;
  return value;
}

cv::Mat make_vehicle_F(double dt)
{
  cv::Mat F = cv::Mat::eye(kN, kN, CV_64F);
  F.at<double>(kX, kVX) = dt;
  F.at<double>(kY, kVY) = dt;
  F.at<double>(kZ, kVZ) = dt;
  F.at<double>(kA, kW) = dt;
  return F;
}

cv::Mat make_vehicle_Q(double dt, const VehicleParams & p)
{
  cv::Mat Q = cv::Mat::zeros(kN, kN, CV_64F);
  const double dt2 = dt * dt;
  const double dt3 = dt2 * dt;
  const double dt4 = dt3 * dt;

  // 旋转中心：连续白噪声加速度模型（x/y/z 各一套）。
  const double a2 = p.center_accel_noise * p.center_accel_noise;
  for (const int axis : {kX, kY, kZ}) {
    const int vel = axis + 1;
    Q.at<double>(axis, axis) = a2 * dt4 / 4.0;
    Q.at<double>(axis, vel) = a2 * dt3 / 2.0;
    Q.at<double>(vel, axis) = a2 * dt3 / 2.0;
    Q.at<double>(vel, vel) = a2 * dt2;
  }

  // yaw 相位/角速度：w 的随机游走（角加速度白噪声）。
  const double yaw2 = p.yaw_accel_noise * p.yaw_accel_noise;
  Q.at<double>(kA, kA) = yaw2 * dt3 / 3.0;
  Q.at<double>(kA, kW) = yaw2 * dt2 / 2.0;
  Q.at<double>(kW, kA) = yaw2 * dt2 / 2.0;
  Q.at<double>(kW, kW) = yaw2 * dt;

  // 半径/几何参数慢变。
  const double r2 = p.radius_walk * p.radius_walk;
  Q.at<double>(kR, kR) = r2 * dt;
  if (p.estimate_secondary_geometry) {
    const double g2 = p.geometry_walk * p.geometry_walk;
    Q.at<double>(kL, kL) = g2 * dt;
    Q.at<double>(kH, kH) = g2 * dt;
  }
  return Q;
}

cv::Mat make_vehicle_initial_covariance(const VehicleParams & p)
{
  cv::Mat P = cv::Mat::zeros(kN, kN, CV_64F);
  P.at<double>(kX, kX) = 0.05 * 0.05;
  P.at<double>(kY, kY) = 0.05 * 0.05;
  P.at<double>(kZ, kZ) = 0.05 * 0.05;
  P.at<double>(kVX, kVX) = 0.5 * 0.5;
  P.at<double>(kVY, kVY) = 0.5 * 0.5;
  P.at<double>(kVZ, kVZ) = 0.5 * 0.5;
  P.at<double>(kA, kA) = 0.15 * 0.15;
  P.at<double>(kW, kW) = 4.0 * 4.0;
  P.at<double>(kR, kR) = 0.04 * 0.04;
  P.at<double>(kL, kL) = 0.01 * 0.01;
  P.at<double>(kH, kH) = 0.01 * 0.01;
  if (!p.estimate_secondary_geometry) {
    P.at<double>(kL, kL) = 1e-8;
    P.at<double>(kH, kH) = 1e-8;
  }
  return P;
}

VehicleState state_from_x(const cv::Mat & x, int armor_num)
{
  VehicleState s;
  s.center = cv::Vec3d(x.at<double>(kX, 0), x.at<double>(kY, 0), x.at<double>(kZ, 0));
  s.velocity = cv::Vec3d(x.at<double>(kVX, 0), x.at<double>(kVY, 0), x.at<double>(kVZ, 0));
  s.yaw = tools::limit_rad(x.at<double>(kA, 0));
  s.yaw_rate = x.at<double>(kW, 0);
  s.radius = x.at<double>(kR, 0);
  s.secondary_radius = x.at<double>(kL, 0);
  s.height_offset = x.at<double>(kH, 0);
  s.armor_num = armor_num;
  return s;
}

cv::Mat x_from_state(const VehicleState & s)
{
  cv::Mat x = cv::Mat::zeros(kN, 1, CV_64F);
  x.at<double>(kX, 0) = s.center[0];
  x.at<double>(kY, 0) = s.center[1];
  x.at<double>(kZ, 0) = s.center[2];
  x.at<double>(kVX, 0) = s.velocity[0];
  x.at<double>(kVY, 0) = s.velocity[1];
  x.at<double>(kVZ, 0) = s.velocity[2];
  x.at<double>(kA, 0) = s.yaw;
  x.at<double>(kW, 0) = s.yaw_rate;
  x.at<double>(kR, 0) = s.radius;
  x.at<double>(kL, 0) = s.secondary_radius;
  x.at<double>(kH, 0) = s.height_offset;
  return x;
}

double wrap_angle(double a) { return tools::limit_rad(a); }
}  // namespace

Target::Target(const VehicleParams & vehicle_params) : vehicle_params_(vehicle_params)
{
  model_ = TargetModel::vehicle;
  vehicle_params_.armor_num = clamp_armor_num(vehicle_params_.armor_num);
  vehicle_params_.radius_min = std::max(0.01, vehicle_params_.radius_min);
  vehicle_params_.radius_max = std::max(vehicle_params_.radius_min, vehicle_params_.radius_max);
  vehicle_params_.radius_prior =
    std::clamp(vehicle_params_.radius_prior, vehicle_params_.radius_min, vehicle_params_.radius_max);
  vehicle_params_.secondary_radius_max = std::max(0.0, vehicle_params_.secondary_radius_max);
  vehicle_params_.secondary_radius_prior = std::clamp(
    vehicle_params_.secondary_radius_prior, -vehicle_params_.secondary_radius_max,
    vehicle_params_.secondary_radius_max);
  vehicle_params_.height_offset_max = std::max(0.0, vehicle_params_.height_offset_max);
  vehicle_params_.height_offset_prior = std::clamp(
    vehicle_params_.height_offset_prior, -vehicle_params_.height_offset_max,
    vehicle_params_.height_offset_max);
  vehicle_params_.measurement_xy_noise = std::max(1e-4, vehicle_params_.measurement_xy_noise);
  vehicle_params_.measurement_z_noise = std::max(1e-4, vehicle_params_.measurement_z_noise);
  vehicle_params_.measurement_yaw_noise = std::max(1e-4, vehicle_params_.measurement_yaw_noise);
  vehicle_params_.max_nis = std::max(1.0, vehicle_params_.max_nis);
  vehicle_params_.max_speed = std::max(1.0, vehicle_params_.max_speed);
  vehicle_params_.max_yaw_rate = std::max(1.0, vehicle_params_.max_yaw_rate);
}

// ============================================================================
// cv6：原单板 6 维 EKF，行为保持不变
// ============================================================================
void Target::init(const Armor & armor, std::chrono::steady_clock::time_point timestamp)
{
  model_ = TargetModel::cv6;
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

  if (dt > 0.5) {
    init(armor, timestamp);
    return;
  }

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

// ============================================================================
// vehicle：11 维整车 EKF
// ============================================================================
int Target::plate_index_for_phase(int plate, int armor_num)
{
  if (armor_num <= 0) return 0;
  int n = plate % armor_num;
  if (n < 0) n += armor_num;
  return n;
}

bool Target::is_secondary_plate(int plate) { return (plate % 2) != 0; }

double Target::plate_phase(int plate, int armor_num)
{
  const int n = std::max(1, armor_num);
  return 2.0 * CV_PI * static_cast<double>(plate_index_for_phase(plate, n)) /
         static_cast<double>(n);
}

cv::Vec3d Target::plate_center(const VehicleState & s, int plate, int armor_num)
{
  const int n = std::max(1, armor_num);
  const double theta = s.yaw + plate_phase(plate, n);
  const double r = s.radius + (is_secondary_plate(plate) ? s.secondary_radius : 0.0);
  const double z = s.center[2] + (is_secondary_plate(plate) ? s.height_offset : 0.0);
  return cv::Vec3d(
    s.center[0] + r * std::cos(theta), s.center[1] + r * std::sin(theta), z);
}

double Target::plate_yaw(const VehicleState & s, int plate, int armor_num)
{
  return wrap_angle(s.yaw + plate_phase(plate, std::max(1, armor_num)));
}

double Target::plate_visibility(const VehicleState & s, int plate, int armor_num)
{
  // 世界原点 = 云台旋转中心；板外法向朝向原点时 visibility 为正。
  const cv::Vec3d p = plate_center(s, plate, armor_num);
  const double theta = plate_yaw(s, plate, armor_num);
  const cv::Vec3d normal(std::cos(theta), std::sin(theta), 0.0);
  const cv::Vec3d to_origin(-p[0], -p[1], 0.0);
  const double norm = std::hypot(to_origin[0], to_origin[1]);
  if (norm < 1e-6) return 0.0;
  return (normal[0] * to_origin[0] + normal[1] * to_origin[1]) / norm;
}

cv::Vec3d Target::plate_velocity(const VehicleState & s, int plate, int armor_num)
{
  if (!finite_vec(s.center) || !finite_vec(s.velocity)) return {};
  const int n = std::max(1, armor_num);
  const double theta = s.yaw + plate_phase(plate, n);
  const double r = s.radius + (is_secondary_plate(plate) ? s.secondary_radius : 0.0);
  return cv::Vec3d(
    s.velocity[0] - s.yaw_rate * r * std::sin(theta),
    s.velocity[1] + s.yaw_rate * r * std::cos(theta), s.velocity[2]);
}

VehicleState Target::predict_vehicle_state(
  std::chrono::steady_clock::time_point timestamp) const
{
  VehicleState s;
  if (!initialized_ || !ekf_.valid()) return s;
  s = state_from_x(ekf_.x, vehicle_params_.armor_num);
  const double dt = std::max(0.0, tools::delta_time(timestamp, timestamp_));
  s.center += s.velocity * dt;
  s.yaw = wrap_angle(s.yaw + s.yaw_rate * dt);
  return s;
}

VehicleState Target::vehicle_state() const
{
  if (model_ != TargetModel::vehicle || !initialized_ || !ekf_.valid()) return {};
  return state_from_x(ekf_.x, vehicle_params_.armor_num);
}

VehicleState Target::predicted_vehicle_state(
  std::chrono::steady_clock::time_point timestamp) const
{
  return predict_vehicle_state(timestamp);
}

bool Target::init_vehicle(
  const VehicleMeasurement & measurement, std::chrono::steady_clock::time_point timestamp,
  int initial_plate)
{
  if (model_ != TargetModel::vehicle) model_ = TargetModel::vehicle;
  if (!measurement.normal_yaw_valid || !finite_vec(measurement.xyz_in_world)) return false;

  const int armor_num = vehicle_params_.armor_num;
  const int plate = plate_index_for_phase(initial_plate, armor_num);
  const double yaw = wrap_angle(measurement.normal_yaw_in_world);
  const double r_used =
    vehicle_params_.radius_prior + (is_secondary_plate(plate) ? vehicle_params_.secondary_radius_prior : 0.0);
  const double z_used =
    (is_secondary_plate(plate) ? vehicle_params_.height_offset_prior : 0.0);

  VehicleState s;
  s.center = cv::Vec3d(
    measurement.xyz_in_world[0] - r_used * std::cos(yaw),
    measurement.xyz_in_world[1] - r_used * std::sin(yaw),
    measurement.xyz_in_world[2] - z_used);
  s.velocity = cv::Vec3d(0.0, 0.0, 0.0);
  s.yaw = wrap_angle(yaw - plate_phase(plate, armor_num));
  s.yaw_rate = 0.0;
  s.radius = vehicle_params_.radius_prior;
  s.secondary_radius = vehicle_params_.secondary_radius_prior;
  s.height_offset = vehicle_params_.height_offset_prior;
  s.armor_num = armor_num;

  ekf_ = tools::ExtendedKalmanFilter(x_from_state(s), make_vehicle_initial_covariance(vehicle_params_));
  timestamp_ = timestamp;
  type_ = measurement.type;
  plate_types_.fill(measurement.type);
  selected_armor_ = plate;
  initialized_ = true;
  updated_ = true;
  update_count_ = 1;
  last_nis_ = 0.0;
  return true;
}

PlateMatch Target::match_plate(
  const VehicleMeasurement & measurement, std::chrono::steady_clock::time_point timestamp,
  double max_pos_error, double max_yaw_error) const
{
  PlateMatch best;
  if (model_ != TargetModel::vehicle || !initialized_) return best;

  const VehicleState s = predict_vehicle_state(timestamp);
  const bool yaw_valid = measurement.normal_yaw_valid && vehicle_params_.yaw_measurement_enabled;
  const double yaw_sigma = vehicle_params_.measurement_yaw_noise;
  const double pos_sigma = std::max(vehicle_params_.measurement_xy_noise, vehicle_params_.measurement_z_noise);

  for (int plate = 0; plate < vehicle_params_.armor_num; ++plate) {
    const cv::Vec3d p = plate_center(s, plate, vehicle_params_.armor_num);
    const double pos_error = cv::norm(measurement.xyz_in_world - p);
    const double yaw_error =
      yaw_valid ? std::abs(wrap_angle(measurement.normal_yaw_in_world - plate_yaw(s, plate, vehicle_params_.armor_num)))
                : 0.0;
    if (pos_error > max_pos_error) continue;
    if (yaw_valid && yaw_error > max_yaw_error) continue;
    const double cost =
      (pos_error / pos_sigma) * (pos_error / pos_sigma) +
      (yaw_valid ? (yaw_error / yaw_sigma) * (yaw_error / yaw_sigma) : 0.0);
    if (best.plate < 0 || cost < best.cost) {
      best.plate = plate;
      best.pos_error = pos_error;
      best.yaw_error = yaw_error;
      best.cost = cost;
      best.yaw_used = yaw_valid;
    }
  }
  return best;
}

VehicleUpdateResult Target::update_vehicle(
  const VehicleMeasurement & measurement, std::chrono::steady_clock::time_point timestamp,
  int plate_index, bool use_yaw)
{
  VehicleUpdateResult result;
  if (model_ != TargetModel::vehicle) return result;
  const int armor_num = vehicle_params_.armor_num;
  if (plate_index < 0 || plate_index >= armor_num) return result;
  if (!measurement.normal_yaw_valid || !finite_vec(measurement.xyz_in_world)) {
    // 没有法向的观测不能用于整车初始化/更新；保留状态由 Tracker 决定。
    return result;
  }
  if (!initialized_) {
    result.initialized = init_vehicle(measurement, timestamp, plate_index);
    result.accepted = result.initialized;
    return result;
  }

  const double dt = tools::delta_time(timestamp, timestamp_);
  if (!std::isfinite(dt) || dt < -1e-6) return result;
  if (dt > kMaxVehicleDt) {
    result.initialized = init_vehicle(measurement, timestamp, plate_index);
    result.accepted = result.initialized;
    return result;
  }

  // 在副本上预测，NIS 拒绝时不污染原状态。
  tools::ExtendedKalmanFilter predicted = ekf_;
  if (dt > 1e-9) {
    predicted.predict(make_vehicle_F(dt), make_vehicle_Q(dt, vehicle_params_));
    predicted.x.at<double>(kA, 0) = wrap_angle(predicted.x.at<double>(kA, 0));
  }

  VehicleState s = state_from_x(predicted.x, armor_num);
  const cv::Vec3d p_pred = plate_center(s, plate_index, armor_num);
  const double yaw_pred = plate_yaw(s, plate_index, armor_num);
  const cv::Vec3d pos_res = measurement.xyz_in_world - p_pred;
  const bool yaw_used = use_yaw && measurement.normal_yaw_valid && vehicle_params_.yaw_measurement_enabled;
  const double yaw_res = yaw_used ? wrap_angle(measurement.normal_yaw_in_world - yaw_pred) : 0.0;

  result.pos_error = cv::norm(pos_res);
  result.yaw_error = std::abs(yaw_res);

  const int m = yaw_used ? 4 : 3;
  cv::Mat H = cv::Mat::zeros(m, kN, CV_64F);
  H.at<double>(0, kX) = 1.0;
  H.at<double>(1, kY) = 1.0;
  H.at<double>(2, kZ) = 1.0;

  const double theta = s.yaw + plate_phase(plate_index, armor_num);
  const double r_used =
    s.radius + (is_secondary_plate(plate_index) ? s.secondary_radius : 0.0);
  const double c = std::cos(theta);
  const double sn = std::sin(theta);
  H.at<double>(0, kA) = -r_used * sn;
  H.at<double>(1, kA) = r_used * c;
  H.at<double>(0, kR) = c;
  H.at<double>(1, kR) = sn;
  if (is_secondary_plate(plate_index)) {
    if (vehicle_params_.estimate_secondary_geometry) {
      H.at<double>(0, kL) = c;
      H.at<double>(1, kL) = sn;
      H.at<double>(2, kH) = 1.0;
    }
  }
  if (yaw_used) H.at<double>(3, kA) = 1.0;

  cv::Mat R = cv::Mat::zeros(m, m, CV_64F);
  const double xy2 = vehicle_params_.measurement_xy_noise * vehicle_params_.measurement_xy_noise;
  const double z2 = vehicle_params_.measurement_z_noise * vehicle_params_.measurement_z_noise;
  R.at<double>(0, 0) = xy2;
  R.at<double>(1, 1) = xy2;
  R.at<double>(2, 2) = z2;
  if (yaw_used) {
    const double yaw2 =
      vehicle_params_.measurement_yaw_noise * vehicle_params_.measurement_yaw_noise;
    R.at<double>(3, 3) = yaw2;
  }

  cv::Mat y = cv::Mat::zeros(m, 1, CV_64F);
  y.at<double>(0, 0) = pos_res[0];
  y.at<double>(1, 0) = pos_res[1];
  y.at<double>(2, 0) = pos_res[2];
  if (yaw_used) y.at<double>(3, 0) = yaw_res;

  const cv::Mat S = H * predicted.P * H.t() + R;
  const cv::Mat S_inv = S.inv(cv::DECOMP_SVD);
  const cv::Mat nis_mat = y.t() * S_inv * y;
  const double nis = nis_mat.at<double>(0, 0);
  result.nis = nis;
  last_nis_ = nis;
  if (!std::isfinite(nis) || nis > vehicle_params_.max_nis) return result;

  // 非线性量测：把真实残差 y 编码进 z_eff，使 EKF::update 得到 y。
  const cv::Mat z_eff = H * predicted.x + y;
  predicted.update(z_eff, H, R);

  // 数值/几何保护：wrap、半径/几何限幅、NaN 检查。
  double a = wrap_angle(predicted.x.at<double>(kA, 0));
  double r = std::clamp(
    predicted.x.at<double>(kR, 0), vehicle_params_.radius_min, vehicle_params_.radius_max);
  double l = vehicle_params_.secondary_radius_prior;
  double h = vehicle_params_.height_offset_prior;
  if (vehicle_params_.estimate_secondary_geometry) {
    l = std::clamp(
      predicted.x.at<double>(kL, 0), -vehicle_params_.secondary_radius_max,
      vehicle_params_.secondary_radius_max);
    h = std::clamp(
      predicted.x.at<double>(kH, 0), -vehicle_params_.height_offset_max,
      vehicle_params_.height_offset_max);
  }
  predicted.x.at<double>(kA, 0) = a;
  predicted.x.at<double>(kR, 0) = r;
  predicted.x.at<double>(kL, 0) = l;
  predicted.x.at<double>(kH, 0) = h;
  for (int i = 0; i < kN; ++i) {
    if (!std::isfinite(predicted.x.at<double>(i, 0))) return result;
  }

  ekf_ = predicted;
  timestamp_ = timestamp;
  plate_types_[plate_index] = measurement.type;
  if (plate_index == selected_armor_) type_ = measurement.type;
  updated_ = true;
  update_count_++;
  result.accepted = true;
  return result;
}

cv::Vec3d Target::predicted_armor_xyz(
  int plate_index, std::chrono::steady_clock::time_point timestamp) const
{
  if (model_ != TargetModel::vehicle || !initialized_) return {};
  const VehicleState s = predict_vehicle_state(timestamp);
  return plate_center(s, plate_index, vehicle_params_.armor_num);
}

double Target::predicted_armor_yaw(
  int plate_index, std::chrono::steady_clock::time_point timestamp) const
{
  if (model_ != TargetModel::vehicle || !initialized_) return 0.0;
  const VehicleState s = predict_vehicle_state(timestamp);
  return plate_yaw(s, plate_index, vehicle_params_.armor_num);
}

cv::Vec3d Target::predicted_center(std::chrono::steady_clock::time_point timestamp) const
{
  if (model_ != TargetModel::vehicle || !initialized_) return {};
  return predict_vehicle_state(timestamp).center;
}

int Target::aim_plate_index(std::chrono::steady_clock::time_point timestamp) const
{
  if (model_ != TargetModel::vehicle || !initialized_) return 0;
  const VehicleState s = predict_vehicle_state(timestamp);
  int plate = selected_armor_;
  if (vehicle_params_.aim_plate_mode == AimPlateMode::best_facing) {
    const double current_vis = plate_visibility(s, plate, vehicle_params_.armor_num);
    if (current_vis < 0.25) {
      double best_vis = current_vis;
      for (int k = 0; k < vehicle_params_.armor_num; ++k) {
        const double vis = plate_visibility(s, k, vehicle_params_.armor_num);
        if (vis > best_vis) {
          best_vis = vis;
          plate = k;
        }
      }
    }
  }
  return plate;
}

cv::Vec3d Target::predicted_aim_xyz(std::chrono::steady_clock::time_point timestamp) const
{
  if (model_ != TargetModel::vehicle) return predicted_xyz(timestamp);
  if (!initialized_) return {};
  const VehicleState s = predict_vehicle_state(timestamp);
  const int plate = aim_plate_index(timestamp);
  return plate_center(s, plate, vehicle_params_.armor_num);
}

cv::Matx33d Target::aim_position_covariance(
  std::chrono::steady_clock::time_point timestamp) const
{
  cv::Matx33d out = cv::Matx33d::zeros();
  if (!initialized_ || !ekf_.valid()) return out;
  const double dt = std::max(0.0, tools::delta_time(timestamp, timestamp_));

  if (model_ != TargetModel::vehicle) {
    // CV 模型：P(t) = F P F^T + Q，位置块 Ppp + dt(Ppv+Pvp) + dt^2 Pvv。
    // 这里只取预测概率传播（不含 Q 也足以表达 EKF 不确定度；与 predicted_xyz 一致）。
    cv::Mat F = make_transition(dt);
    cv::Mat P = ekf_.P;
    const cv::Mat Pf = F * P * F.t();
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) out(r, c) = Pf.at<double>(r, c);
    }
    return out;
  }

  // vehicle：先按 11 维预测得到 P_pred，再用板中心对状态的雅可比映射到 3x3。
  tools::ExtendedKalmanFilter pred = ekf_;
  if (dt > 1e-9) {
    pred.predict(make_vehicle_F(dt), make_vehicle_Q(dt, vehicle_params_));
    pred.x.at<double>(kA, 0) = wrap_angle(pred.x.at<double>(kA, 0));
  }
  const int armor_num = vehicle_params_.armor_num;
  const int plate = aim_plate_index(timestamp);
  const VehicleState s = state_from_x(pred.x, armor_num);
  const double theta = s.yaw + plate_phase(plate, armor_num);
  const double r = s.radius + (is_secondary_plate(plate) ? s.secondary_radius : 0.0);
  const double c = std::cos(theta);
  const double sn = std::sin(theta);

  cv::Mat H = cv::Mat::zeros(3, kN, CV_64F);
  H.at<double>(0, kX) = 1.0;
  H.at<double>(1, kY) = 1.0;
  H.at<double>(2, kZ) = 1.0;
  H.at<double>(0, kA) = -r * sn;
  H.at<double>(1, kA) = r * c;
  H.at<double>(0, kR) = c;
  H.at<double>(1, kR) = sn;
  if (is_secondary_plate(plate)) {
    H.at<double>(0, kL) = c;
    H.at<double>(1, kL) = sn;
    H.at<double>(2, kH) = 1.0;
  }
  const cv::Mat cov = H * pred.P * H.t();
  for (int rr = 0; rr < 3; ++rr) {
    for (int cc = 0; cc < 3; ++cc) out(rr, cc) = cov.at<double>(rr, cc);
  }
  return out;
}

// ============================================================================
// 公共访问器（按模型分派）
// ============================================================================
cv::Vec3d Target::predicted_xyz(std::chrono::steady_clock::time_point timestamp) const
{
  if (model_ == TargetModel::vehicle) {
    return predicted_armor_xyz(selected_armor_, timestamp);
  }
  if (!initialized_) return {};
  const double dt = std::max(0.0, tools::delta_time(timestamp, timestamp_));
  return cv::Vec3d(
    ekf_.x.at<double>(0, 0) + ekf_.x.at<double>(3, 0) * dt,
    ekf_.x.at<double>(1, 0) + ekf_.x.at<double>(4, 0) * dt,
    ekf_.x.at<double>(2, 0) + ekf_.x.at<double>(5, 0) * dt);
}

cv::Vec3d Target::xyz() const
{
  if (model_ == TargetModel::vehicle) {
    if (!initialized_) return {};
    return plate_center(vehicle_state(), selected_armor_, vehicle_params_.armor_num);
  }
  if (!initialized_) return {};
  return cv::Vec3d(ekf_.x.at<double>(0, 0), ekf_.x.at<double>(1, 0), ekf_.x.at<double>(2, 0));
}

cv::Vec3d Target::velocity() const
{
  if (model_ == TargetModel::vehicle) {
    if (!initialized_) return {};
    return plate_velocity(vehicle_state(), selected_armor_, vehicle_params_.armor_num);
  }
  if (!initialized_) return {};
  return cv::Vec3d(ekf_.x.at<double>(3, 0), ekf_.x.at<double>(4, 0), ekf_.x.at<double>(5, 0));
}

cv::Vec3d Target::vehicle_velocity() const
{
  if (model_ == TargetModel::vehicle) {
    if (!initialized_) return {};
    return vehicle_state().velocity;
  }
  return velocity();
}

double Target::distance() const { return cv::norm(xyz()); }

bool Target::diverged() const
{
  if (!initialized_) return false;
  if (model_ == TargetModel::vehicle) {
    const VehicleState s = vehicle_state();
    if (!finite_vec(s.center) || !finite_vec(s.velocity)) return true;
    if (!std::isfinite(s.yaw) || !std::isfinite(s.yaw_rate) || !std::isfinite(s.radius)) return true;
    if (!std::isfinite(s.secondary_radius) || !std::isfinite(s.height_offset)) return true;
    if (cv::norm(s.center) > 100.0) return true;
    if (cv::norm(s.velocity) > vehicle_params_.max_speed) return true;
    if (std::abs(s.yaw_rate) > vehicle_params_.max_yaw_rate) return true;
    if (s.radius < vehicle_params_.radius_min - 1e-3 ||
        s.radius > vehicle_params_.radius_max + 1e-3) {
      return true;
    }
    if (std::abs(s.secondary_radius) > vehicle_params_.secondary_radius_max + 1e-3) return true;
    if (std::abs(s.height_offset) > vehicle_params_.height_offset_max + 1e-3) return true;
    return false;
  }
  const cv::Vec3d v = velocity();
  const cv::Vec3d p = xyz();
  return cv::norm(v) > params_.max_speed || cv::norm(p) > 100.0 ||
         !std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2]);
}

ArmorType Target::type() const
{
  if (model_ == TargetModel::vehicle) {
    if (selected_armor_ >= 0 && selected_armor_ < kMaxArmorNum) {
      return plate_types_[selected_armor_];
    }
    return type_;
  }
  return type_;
}

int Target::armor_count() const
{
  return model_ == TargetModel::vehicle ? vehicle_params_.armor_num : 1;
}

void Target::set_selected_armor_index(int index)
{
  if (model_ != TargetModel::vehicle) return;
  const int n = vehicle_params_.armor_num;
  selected_armor_ = ((index % n) + n) % n;
  type_ = plate_types_[selected_armor_];
}
}  // namespace auto_aim
