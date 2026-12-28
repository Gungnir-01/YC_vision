// tasks/auto_aim/target.hpp — 目标状态估计：cv6 单板 6 维 + vehicle 整车 11 维
//
// 默认（cv6）保持原行为：
//   状态 x = [x,y,z,vx,vy,vz]，量测 z = [x,y,z]，跟踪装甲板中心。
//
// vehicle 模式（同济 11 维思路）：
//   状态 x = [x, vx, y, vy, z, vz, a, w, r, l, h]
//     x,y,z   整车旋转中心（世界系，m）
//     vx,vy,vz 旋转中心速度（m/s）
//     a       第一组装甲板的 yaw 相位（rad），w 为 yaw 角速度（rad/s）
//     r       第一组（0/2 板）旋转半径（m）
//     l       第二组（1/3 板）相对第一组的半径差（m）
//     h       第二组相对第一组的高度差（m）
//   第 k 块板的预测：
//     theta_k = a + k * 2*pi/armor_num
//     r_k = r + (k%2) * l
//     p_k = [x + r_k*cos(theta_k), y + r_k*sin(theta_k), z + (k%2)*h]
//     板外法向 yaw = theta_k
//   量测为观测装甲板的 [p_x, p_y, p_z, normal_yaw]。
//   几何参数 l/h 默认固定为 prior（标准 4 板地面车 l≈h≈0），
//   只有 estimate_secondary_geometry=true 时才估计，避免不可观测量漂移。
//
// 注意：vehicle 模式下 xyz()/predicted_xyz()/distance()/type() 都指“当前选中装甲板”，
// Aimer/aim_view 可保持原接口；整车中心/环参数通过 vehicle_state() 等访问。
#ifndef AUTO_AIM__TARGET_HPP
#define AUTO_AIM__TARGET_HPP

#include <opencv2/core.hpp>

#include <array>
#include <chrono>
#include <limits>

#include "tasks/auto_aim/armor.hpp"
#include "tools/extended_kalman_filter.hpp"

namespace auto_aim
{
struct TargetParams
{
  double accel_noise = 5.0;        // m/s^2，过程噪声（cv6）
  double measurement_noise = 0.05; // m，PnP 位置噪声（cv6）
  double max_speed = 20.0;         // m/s，发散判定
};

enum class TargetModel
{
  cv6,
  vehicle
};

enum class AimPlateMode
{
  tracked,     // 瞄准当前跟踪/最近观测到的板
  best_facing  // 在命中时刻优先选择更正对镜头的板
};

// 整车 11 维模型参数（tracker.vehicle.* 读取）。
struct VehicleParams
{
  int armor_num = 4;
  double radius_prior = 0.18;          // m
  double radius_min = 0.06;            // m
  double radius_max = 0.45;            // m
  double secondary_radius_prior = 0.0; // m
  double secondary_radius_max = 0.12;  // m（l 的绝对值上限）
  double height_offset_prior = 0.0;    // m
  double height_offset_max = 0.10;     // m
  double center_accel_noise = 3.0;     // m/s^2
  double yaw_accel_noise = 3.0;        // rad/s^2（w 的随机游走强度）
  double radius_walk = 0.002;          // m/sqrt(s)
  double geometry_walk = 0.001;        // m/sqrt(s)
  double measurement_xy_noise = 0.03;  // m
  double measurement_z_noise = 0.03;   // m
  double measurement_yaw_noise = 0.15; // rad
  double max_speed = 20.0;             // m/s
  double max_yaw_rate = 15.0;          // rad/s
  double max_nis = 9.0;
  bool estimate_secondary_geometry = false;
  bool yaw_measurement_enabled = true;
  AimPlateMode aim_plate_mode = AimPlateMode::tracked;
};

// 传给 vehicle 模型的一条装甲板量测（由 Tracker 从 Armor/ArmorPose 转换）。
struct VehicleMeasurement
{
  cv::Vec3d xyz_in_world;
  double normal_yaw_in_world = 0.0; // 板外法向世界 yaw（rad）
  bool normal_yaw_valid = false;
  ArmorType type = small;
  double reprojection_error = 0.0;
};

struct VehicleState
{
  cv::Vec3d center;
  cv::Vec3d velocity;
  double yaw = 0.0;
  double yaw_rate = 0.0;
  double radius = 0.0;
  double secondary_radius = 0.0;
  double height_offset = 0.0;
  int armor_num = 4;
};

struct PlateMatch
{
  int plate = -1;
  double pos_error = 0.0;
  double yaw_error = 0.0;
  double cost = 0.0;
  bool yaw_used = false;
};

struct VehicleUpdateResult
{
  bool accepted = false;
  bool initialized = false;
  double nis = 0.0;
  double pos_error = 0.0;
  double yaw_error = 0.0;
};

class Target
{
public:
  Target() = default;
  explicit Target(const TargetParams & params) : params_(params) {}
  explicit Target(const VehicleParams & vehicle_params);

  // ---- cv6（原行为） ----
  void init(const Armor & armor, std::chrono::steady_clock::time_point timestamp);
  void update(const Armor & armor, std::chrono::steady_clock::time_point timestamp);

  // ---- vehicle 11 维 ----
  // 需要有效法向 yaw；失败返回 false。
  bool init_vehicle(
    const VehicleMeasurement & measurement, std::chrono::steady_clock::time_point timestamp,
    int initial_plate = 0);
  // 把观测与预测板 k 做位置/法向匹配；不修改状态。
  PlateMatch match_plate(
    const VehicleMeasurement & measurement, std::chrono::steady_clock::time_point timestamp,
    double max_pos_error, double max_yaw_error) const;
  // 预测到 timestamp 后做 EKF 更新；NIS 超限/异常时拒绝（不改状态）。
  VehicleUpdateResult update_vehicle(
    const VehicleMeasurement & measurement, std::chrono::steady_clock::time_point timestamp,
    int plate_index, bool use_yaw);

  // 选中/任意装甲板在未来时刻的预测位置与法向 yaw。
  cv::Vec3d predicted_armor_xyz(int plate_index, std::chrono::steady_clock::time_point timestamp) const;
  double predicted_armor_yaw(int plate_index, std::chrono::steady_clock::time_point timestamp) const;
  cv::Vec3d predicted_center(std::chrono::steady_clock::time_point timestamp) const;
  cv::Vec3d predicted_aim_xyz(std::chrono::steady_clock::time_point timestamp) const;
  VehicleState predicted_vehicle_state(std::chrono::steady_clock::time_point timestamp) const;
  VehicleState vehicle_state() const;

  // ---- Aimer / aim_view / 调试通用接口 ----
  TargetModel model() const { return model_; }
  bool vehicle_mode() const { return model_ == TargetModel::vehicle; }

  // 当前瞄准板编号（vehicle 下考虑 aim_plate_mode=best_facing；cv6 恒为 0）。
  int aim_plate_index(std::chrono::steady_clock::time_point timestamp) const;
  // 当前瞄准板在 timestamp 时刻的位置协方差（世界系 3x3）：
  //   cv6：CV 解析传播；vehicle：预测后的 11 维协方差经板中心量测雅可比映射。
  // 仅用于可视化不确定度，不参与控制/开火决策。
  cv::Matx33d aim_position_covariance(std::chrono::steady_clock::time_point timestamp) const;

  // vehicle 模式下返回当前选中装甲板；cv6 模式返回装甲板中心。
  cv::Vec3d predicted_xyz(std::chrono::steady_clock::time_point timestamp) const;
  cv::Vec3d xyz() const;
  cv::Vec3d velocity() const;
  cv::Vec3d vehicle_velocity() const;

  double distance() const;
  bool diverged() const;
  bool initialized() const { return initialized_; }
  bool updated() const { return updated_; }
  void clear_updated() { updated_ = false; }

  ArmorType type() const;
  std::chrono::steady_clock::time_point last_update() const { return timestamp_; }
  int update_count() const { return update_count_; }

  int armor_count() const;
  int selected_armor_index() const { return selected_armor_; }
  void set_selected_armor_index(int index);
  AimPlateMode aim_plate_mode() const { return vehicle_params_.aim_plate_mode; }
  void set_aim_plate_mode(AimPlateMode mode) { vehicle_params_.aim_plate_mode = mode; }
  const VehicleParams & vehicle_params() const { return vehicle_params_; }
  double last_nis() const { return last_nis_; }

private:
  // 由当前状态与时间预测（不修改 EKF）；vehicle 模式返回整车状态。
  VehicleState predict_vehicle_state(std::chrono::steady_clock::time_point timestamp) const;
  static int plate_index_for_phase(int plate, int armor_num);
  static bool is_secondary_plate(int plate);
  static double plate_phase(int plate, int armor_num);
  static cv::Vec3d plate_center(const VehicleState & state, int plate, int armor_num);
  static double plate_yaw(const VehicleState & state, int plate, int armor_num);
  static double plate_visibility(const VehicleState & state, int plate, int armor_num);
  static cv::Vec3d plate_velocity(const VehicleState & state, int plate, int armor_num);

  TargetParams params_;
  VehicleParams vehicle_params_;
  TargetModel model_ = TargetModel::cv6;
  tools::ExtendedKalmanFilter ekf_;
  std::chrono::steady_clock::time_point timestamp_{};
  ArmorType type_ = small;
  std::array<ArmorType, 4> plate_types_{small, small, small, small};
  int selected_armor_ = 0;
  bool initialized_ = false;
  bool updated_ = false;
  int update_count_ = 0;
  double last_nis_ = 0.0;
};
}  // namespace auto_aim

#endif  // AUTO_AIM__TARGET_HPP
