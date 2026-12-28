// tasks/auto_aim/aim_debug.hpp — Aimer 的只读调试快照（EKF 提前量 / 弹道 / 开火门控）
//
// AimDebug 只在调用方显式传入时填充；不参与任何控制决策，也不修改 EKF/跟踪状态。
// 同时兼容 cv6（单板 6 维）与 vehicle（整车 11 维）：
//   - ekf_now_xyz / aim_point_world / lead_world 始终是“当前瞄准板”的世界系位置；
//   - vehicle_mode=true 时额外给出整车中心/角速度/半径等，供 HUD 与俯视图使用；
//   - temp_lost_lead=false 时瞄准点保持在 last_update（不随陈旧速度外推），
//     lead 会被表示为 0 且 lead_enabled=false，与 Aimer 实际命令一致。
#ifndef AUTO_AIM__AIM_DEBUG_HPP
#define AUTO_AIM__AIM_DEBUG_HPP

#include <opencv2/core.hpp>

#include <vector>

namespace auto_aim
{
enum class AimStatus
{
  Ok,
  NoTarget,
  TargetNotInitialized,
  UnsolvableTrajectory
};

struct AimDebug
{
  AimStatus status = AimStatus::NoTarget;

  // 与 Aimer 返回的 io::Command 对应：control/raw fire_request 为 Aimer 原始决策，
  // 最终是否发 AUTO_FIRE 由 FireController 的 FireStatus 决定。
  bool control = false;
  bool fire_request = false;
  bool auto_fire = false;
  bool target_updated = false;
  bool trajectory_ok = false;
  bool yaw_ok = false;
  bool pitch_ok = false;
  bool relative_angles = false;
  bool near_distance = false;

  // 11D / temp_lost 安全参数（与 Aimer 当前配置和实际行为一致）
  bool temp_lost_lead = false;
  bool lead_enabled = false;
  bool lead_clamped = false;
  double max_lead_m = 0.0;
  double lead_raw_m = 0.0;
  double lead_clamped_m = 0.0;

  // 目标/轨迹信息（由主循环填 tracker.selected_track_id()；Aimer 不知道 track id）
  int track_id = -1;
  bool vehicle_mode = false;
  int armor_num = 1;
  int selected_armor = 0;
  int aim_plate = 0;
  double last_nis = 0.0;

  // EKF 快照（世界系，m / m/s）
  cv::Vec3d ekf_xyz;        // target.xyz()：上次更新时滤波后的选中板位置
  cv::Vec3d ekf_now_xyz;    // 当前时刻瞄准点（lead 基准）；temp_lost 持有时=last_update
  cv::Vec3d ekf_velocity;   // target.velocity()：选中板世界系速度（11D 含旋转线速度）
  cv::Matx33d cov_now;      // 当前瞄准板位置协方差（11D 用整车状态雅可比）
  cv::Matx33d cov_aim;      // 命中时刻瞄准板位置协方差

  // vehicle 11 维快照（cv6 时保持 0）
  cv::Vec3d vehicle_center;
  cv::Vec3d vehicle_velocity;
  double vehicle_yaw = 0.0;
  double vehicle_yaw_rate = 0.0;
  double vehicle_radius = 0.0;
  double vehicle_secondary_radius = 0.0;
  double vehicle_height_offset = 0.0;

  // 时间/距离/弹道
  double target_age_s = 0.0;
  double target_distance_m = 0.0;
  double bullet_speed_mps = 0.0;
  double air_resistance_k = 0.0;
  double aim_delay_s = 0.0;
  double fly_time_s = 0.0;
  double lead_time_s = 0.0;       // target_age + aim_delay + fly_time
  double lead_from_now_s = 0.0;   // aim_delay + fly_time
  double launch_pitch_rad = 0.0;  // 抬头为正

  cv::Vec3d predicted_raw_xyz;    // 限幅前的预测命中点
  cv::Vec3d aim_point_world;      // 限幅后的最终瞄准点（与 Aimer 命令一致）
  cv::Vec3d lead_world;           // aim_point_world - ekf_now_xyz

  // 可视化采样（世界系，来自同一 EKF 状态；仅 debug!=nullptr 时填充）
  std::vector<cv::Vec3d> target_path_world;  // 未来瞄准板轨迹
  std::vector<cv::Vec3d> ballistic_world;    // 枪口原点 -> 命中点的弹道弧

  // 云台/命令
  double gimbal_yaw_rad = 0.0;
  double gimbal_pitch_rad = 0.0;
  double command_yaw_rad = 0.0;
  double command_pitch_rad = 0.0;
  double yaw_error_rad = 0.0;
  double pitch_error_rad = 0.0;
  double tolerance_rad = 0.0;
};
}  // namespace auto_aim

#endif  // AUTO_AIM__AIM_DEBUG_HPP
