#include "tasks/auto_aim/aimer.hpp"

#include <algorithm>
#include <cmath>

#include "tools/atmosphere.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"
#include "tools/yaml.hpp"

// ============================================================================
// Aimer：决策器
//
// 输入：Tracker 给出的 Target（世界系位置/速度/本帧是否更新）
// 输出：io::Command { control, fire, yaw, pitch }
//
// 关键步骤：
//   1. 预测：目标会动 + 子弹要飞，所以瞄准点不是当前位置；
//      迭代求“未来时刻”和“飞行时间”，最多 5 次。
//   2. 弹道：Trajectory(v0, 水平距离, 高度, k) 给出抬头角 pitch 和飞行时间；
//      k 为线性空气阻力系数，k=0 退化为真空。
//   3. 角度：期望世界方向 yaw=atan2(y,x)，pitch_down=-trajectory.pitch。
//   4. 命令：
//        absolute：发给下位机世界系绝对角；
//        relative：发给下位机“相对当前姿态”的增量。
//   5. 开火：目标本帧有效 + auto_fire + 弹道可解 + 命令角误差在容差内。
//
// 注意：
//   - Trajectory::pitch 是抬头为正，而云台命令 pitch 下正，所以取负；
//   - 开火误差包含 yaw/pitch offset（机械零偏补偿）；
//   - 短暂丢失时 Target 还在，但 updated=false，所以只控制不开火。
// ============================================================================

namespace auto_aim
{
Aimer::Aimer(const std::string & config_path)
{
  const auto yaml = tools::load(config_path);
  const auto aimer = yaml["aimer"];
  const auto gimbal = yaml["gimbal"];

  yaw_offset_ = tools::deg2rad(tools::read<double>(aimer, "yaw_offset", 0.0));
  pitch_offset_ = tools::deg2rad(tools::read<double>(aimer, "pitch_offset", 0.0));
  aim_delay_ = tools::read<double>(aimer, "aim_delay", 0.02);
  temp_lost_lead_ = tools::read<bool>(aimer, "temp_lost_lead", false);
  max_lead_m_ = tools::read<double>(aimer, "max_lead_m", 0.8);
  auto_fire_ = tools::read<bool>(aimer, "auto_fire", true);
  first_tolerance_ = tools::deg2rad(tools::read<double>(aimer, "first_tolerance", 3.0));
  second_tolerance_ = tools::deg2rad(tools::read<double>(aimer, "second_tolerance", 2.0));
  judge_distance_ = tools::read<double>(aimer, "judge_distance", 2.0);
  air_resistance_k_ref_ = tools::read<double>(aimer, "air_resistance_k", 0.0);
  bullet_speed_override_ = tools::read<double>(aimer, "bullet_speed_override", 0.0);
  if (!std::isfinite(bullet_speed_override_) || bullet_speed_override_ < 10.0 ||
      bullet_speed_override_ > 40.0) {
    bullet_speed_override_ = 0.0;
  }

  // 赛场环境：输入当前温度/气压，按干空气密度修正参考 k。
  // 参考环境默认 20 degC / 101.325 kPa；k_ref 应在这个环境下标定。
  const double air_temperature_c = tools::read<double>(
    aimer, "air_temperature_c", tools::STANDARD_TEMPERATURE_C);
  const double air_pressure_kpa = tools::read<double>(
    aimer, "air_pressure_kpa", tools::STANDARD_PRESSURE_KPA);
  const double reference_temperature_c = tools::read<double>(
    aimer, "air_reference_temperature_c", tools::STANDARD_TEMPERATURE_C);
  const double reference_pressure_kpa = tools::read<double>(
    aimer, "air_reference_pressure_kpa", tools::STANDARD_PRESSURE_KPA);

  relative_angles_ = tools::read<std::string>(gimbal, "angle_mode", "absolute") == "relative";

  if (aim_delay_ < 0.0) aim_delay_ = 0.0;
  if (!std::isfinite(max_lead_m_)) max_lead_m_ = 0.0;
  if (!std::isfinite(air_resistance_k_ref_) || air_resistance_k_ref_ < 0.0) {
    air_resistance_k_ref_ = 0.0;
  }

  const double air_density = tools::air_density(air_temperature_c, air_pressure_kpa);
  const double reference_air_density =
    tools::air_density(reference_temperature_c, reference_pressure_kpa);

  if (
    !std::isfinite(air_density) || air_density <= 0.0 ||
    !std::isfinite(reference_air_density) || reference_air_density <= 0.0) {
    air_resistance_k_ = air_resistance_k_ref_;
    tools::logger()->warn(
      "[Aimer] invalid air environment: T={:.2f}C P={:.2f}kPa ref=({:.2f}C,{:.2f}kPa), "
      "use k_ref={:.4f} without density correction",
      air_temperature_c, air_pressure_kpa, reference_temperature_c, reference_pressure_kpa,
      air_resistance_k_ref_);
  } else {
    air_resistance_k_ = air_resistance_k_ref_ * air_density / reference_air_density;
  }

  tools::logger()->info(
    "[Aimer] offset=({:.2f},{:.2f}) deg, delay={:.3f}s, auto_fire={}, angle_mode={}, "
    "temp_lost_lead={}, max_lead={:.2f} m, air_resistance_k={:.4f} 1/s",
    tools::rad2deg(yaw_offset_), tools::rad2deg(pitch_offset_), aim_delay_, auto_fire_,
    relative_angles_ ? "relative" : "absolute", temp_lost_lead_, max_lead_m_, air_resistance_k_);
  tools::logger()->info(
    "[Aimer] air: T={:.1f}C P={:.2f}kPa rho={:.4f}kg/m3, ref=({:.1f}C,{:.2f}kPa,rho={:.4f}), "
    "k_ref={:.4f} -> k={:.4f} 1/s, bullet_speed_override={:.2f} m/s",
    air_temperature_c, air_pressure_kpa, air_density, reference_temperature_c,
    reference_pressure_kpa, reference_air_density, air_resistance_k_ref_, air_resistance_k_,
    bullet_speed_override_);
}

void Aimer::set_pitch_offset_deg(double deg)
{
  if (!std::isfinite(deg)) return;
  // 现场标定只允许小范围俯仰偏置；限幅 ±5°，避免误操作把炮口抬/压过头。
  deg = std::clamp(deg, -5.0, 5.0);
  pitch_offset_ = tools::deg2rad(deg);
}

double Aimer::pitch_offset_deg() const { return tools::rad2deg(pitch_offset_); }

void Aimer::set_yaw_offset_deg(double deg)
{
  if (!std::isfinite(deg)) return;
  deg = std::clamp(deg, -5.0, 5.0);
  yaw_offset_ = tools::deg2rad(deg);
}

double Aimer::yaw_offset_deg() const { return tools::rad2deg(yaw_offset_); }

io::Command Aimer::aim(
  const std::list<Target> & targets, const io::GimbalState & state,
  const Transform & transform, AimDebug * debug,
  std::chrono::steady_clock::time_point now) const
{
  AimDebug scratch;
  AimDebug * dbg = debug != nullptr ? debug : &scratch;
  *dbg = AimDebug{};
  dbg->auto_fire = auto_fire_;
  dbg->relative_angles = relative_angles_;
  dbg->temp_lost_lead = temp_lost_lead_;
  dbg->max_lead_m = max_lead_m_;
  dbg->aim_delay_s = aim_delay_;

  if (targets.empty()) {
    dbg->status = AimStatus::NoTarget;
    return {};
  }

  const Target & target = targets.front();
  if (!target.initialized()) {
    dbg->status = AimStatus::TargetNotInitialized;
    return {};
  }

  // 弹速来自下位机；异常值（0、负数、明显不可能）退回 25 m/s。
  // 真实弹速应通过测速仪/弹道试验标定，不能长期用默认值。
  // 弹速：优先使用标定覆盖值（>0），否则用下位机上报；异常值退回 25 m/s。
  // 注意当前下位机 0x0002 的 bullet_speed 固定为 30（未测速），实弹低弹/偏高时
  // 应通过 `aimer.bullet_speed_override` 做弹道标定，而不是修改下位机常量。
  const double bullet_speed =
    bullet_speed_override_ > 0.0
      ? bullet_speed_override_
      : ((state.bullet_speed > 10.0 && state.bullet_speed < 40.0) ? state.bullet_speed : 25.0);
  dbg->bullet_speed_mps = bullet_speed;
  dbg->air_resistance_k = air_resistance_k_;
  dbg->target_distance_m = target.distance();
  dbg->target_updated = target.updated();
  dbg->target_age_s = std::max(0.0, tools::delta_time(now, target.last_update()));
  dbg->ekf_xyz = target.xyz();
  dbg->ekf_velocity = target.velocity();
  dbg->vehicle_mode = target.vehicle_mode();
  dbg->armor_num = target.armor_count();
  dbg->selected_armor = target.selected_armor_index();
  dbg->last_nis = target.last_nis();
  if (target.vehicle_mode()) {
    const VehicleState vs = target.predicted_vehicle_state(now);
    dbg->vehicle_center = vs.center;
    dbg->vehicle_velocity = vs.velocity;
    dbg->vehicle_yaw = vs.yaw;
    dbg->vehicle_yaw_rate = vs.yaw_rate;
    dbg->vehicle_radius = vs.radius;
    dbg->vehicle_secondary_radius = vs.secondary_radius;
    dbg->vehicle_height_offset = vs.height_offset;
  }

  // temp_lost 期间默认不做陈旧速度外推（只保持最后有效瞄准点）；
  // 若 temp_lost_lead=true，则允许整车环模型继续预测，但仍受 max_lead_m 限幅。
  const bool lead_enabled = target.updated() || temp_lost_lead_;
  dbg->lead_enabled = lead_enabled;
  const auto predicted_at = [&](std::chrono::steady_clock::time_point t) {
    if (!lead_enabled) return target.predicted_aim_xyz(target.last_update());
    return target.predicted_aim_xyz(t);
  };
  const auto held_or_now = lead_enabled ? now : target.last_update();
  const cv::Vec3d aim_now_xyz = target.predicted_aim_xyz(held_or_now);
  dbg->ekf_now_xyz = aim_now_xyz;
  dbg->aim_plate = target.aim_plate_index(held_or_now);

  const auto fill_debug_target = [&]() {
    if (debug == nullptr) return;
    dbg->cov_now = target.aim_position_covariance(held_or_now);
    dbg->cov_aim = dbg->cov_now;
    // 未来瞄准板轨迹：与 Aimer 相同的时间基准；temp_lost 保持时退化为静止点。
    const double horizon = std::clamp(std::max(0.4, aim_delay_ + 0.30), 0.4, 1.2);
    constexpr int kSamples = 21;
    dbg->target_path_world.clear();
    dbg->target_path_world.reserve(kSamples);
    for (int i = 0; i < kSamples; ++i) {
      const double s = horizon * static_cast<double>(i) / static_cast<double>(kSamples - 1);
      const auto t = now + std::chrono::microseconds(static_cast<int>(s * 1e6));
      dbg->target_path_world.push_back(predicted_at(t));
    }
  };

  const auto base_future =
    now + std::chrono::microseconds(static_cast<int>(aim_delay_ * 1e6));

  auto future = base_future;
  double fly_time = 0.0;
  tools::Trajectory trajectory;

  // 迭代“预测时刻 + 飞行时间”：
  //   先预测未来位置 -> 解弹道得到飞行时间 -> 把预测时刻再往后推飞行时间
  //   直到飞行时间收敛。目标越快/越远，迭代越重要。
  for (int iter = 0; iter < 8; ++iter) {
    const cv::Vec3d predicted = predicted_at(future);
    const double horizontal = std::hypot(predicted[0], predicted[1]);
    trajectory = tools::Trajectory(bullet_speed, horizontal, predicted[2], air_resistance_k_);
    if (trajectory.unsolvable) {
      tools::logger()->debug(
        "[Aimer] unsolvable trajectory: d={:.2f} m, h={:.2f} m", horizontal, predicted[2]);
      dbg->status = AimStatus::UnsolvableTrajectory;
      fill_debug_target();
      return {};
    }

    const double new_fly_time = trajectory.fly_time;
    future = base_future + std::chrono::microseconds(static_cast<int>(new_fly_time * 1e6));
    if (std::abs(new_fly_time - fly_time) < 1e-3) {
      fly_time = new_fly_time;
      break;
    }
    fly_time = new_fly_time;
  }

  cv::Vec3d predicted = predicted_at(future);
  const cv::Vec3d predicted_raw = predicted;
  dbg->predicted_raw_xyz = predicted_raw;
  dbg->lead_enabled = lead_enabled;

  // 保护性限幅：预测点相对当前瞄准点的提前量不超过 max_lead_m。
  // 防止坏关联/坏速度把 yaw 命令瞬间甩到很远；<=0 表示不限制。
  // 注意：temp_lost 且 temp_lost_lead=false 时 predicted 保持 last_update 的
  // 瞄准点（不随时间外推），此时不能再拿 predicted_aim_xyz(now) 当基准做
  // 限幅，否则会把陈旧的 now 外推点重新拉回命令里，违背 temp_lost_lead=false。
  dbg->lead_raw_m = cv::norm(predicted_raw - aim_now_xyz);
  if (max_lead_m_ > 0.0 && lead_enabled) {
    const cv::Vec3d lead = predicted - aim_now_xyz;
    const double lead_norm = cv::norm(lead);
    if (lead_norm > max_lead_m_) {
      predicted = aim_now_xyz + lead * (max_lead_m_ / lead_norm);
      dbg->lead_clamped = true;
      tools::logger()->debug(
        "[Aimer] lead clamped {:.2f} -> {:.2f} m (updated={})", lead_norm, max_lead_m_,
        target.updated());
    }
  }
  dbg->lead_clamped_m = cv::norm(predicted - aim_now_xyz);
  const double horizontal = std::hypot(predicted[0], predicted[1]);
  trajectory = tools::Trajectory(bullet_speed, horizontal, predicted[2], air_resistance_k_);
  if (trajectory.unsolvable) {
    dbg->status = AimStatus::UnsolvableTrajectory;
    fill_debug_target();
    return {};
  }
  dbg->fly_time_s = fly_time;
  dbg->lead_from_now_s = aim_delay_ + fly_time;
  dbg->lead_time_s = dbg->target_age_s + dbg->lead_from_now_s;
  dbg->launch_pitch_rad = trajectory.pitch;

  // 期望方向在世界系：
  //   yaw = atan2(y, x)
  //   pitch_down = -trajectory.pitch（弹道抬头角取负变成下正）
  const double desired_yaw = std::atan2(predicted[1], predicted[0]);
  const double desired_pitch_down = -trajectory.pitch;

  // 当前云台姿态：哨兵来自 IMU，步兵来自下位机角度。
  const cv::Vec3d current = transform.ypr();
  const double current_yaw = current[0];
  const double current_pitch = current[1];

  io::Command command;
  command.control = true;

  if (relative_angles_) {
    // 下位机做“当前角 + 命令角”（步兵 SP、WDU 哨兵 Seasky 均如此），命令发相对量。
    // yaw 差值必须用 limit_rad 处理 ±π 跨界。
    const double yaw_error = tools::limit_rad(desired_yaw - current_yaw);
    const double pitch_error = tools::limit_rad(desired_pitch_down - current_pitch);
    command.yaw = yaw_error + yaw_offset_;
    command.pitch = pitch_error + pitch_offset_;
  } else {
    // absolute（仅 SP 下位机）：命令是世界系绝对角，下位机用 IMU 跟踪。
    command.yaw = desired_yaw + yaw_offset_;
    command.pitch = desired_pitch_down + pitch_offset_;
  }

  // 开火误差：
  //   relative：命令本身就是相对当前姿态的增量，所以误差就是 command 本身；
  //   absolute：命令和当前姿态的差。
  // offset 包含在 command 里，因此机械零偏也被纳入开火判定。
  const double command_yaw_error =
    relative_angles_ ? tools::limit_rad(command.yaw) : tools::limit_rad(command.yaw - current_yaw);
  const double command_pitch_error =
    relative_angles_ ? command.pitch : command.pitch - current_pitch;

  // 近距离用较宽容差，远距离用较严容差；judge_distance 是分界。
  // 只有目标本帧有量测（updated）才允许开火，短暂丢失期间只控制。
  const double tolerance =
    target.distance() < judge_distance_ ? first_tolerance_ : second_tolerance_;

  const bool yaw_ok = std::abs(command_yaw_error) < tolerance;
  const bool pitch_ok = std::abs(command_pitch_error) < tolerance;
  if (auto_fire_ && target.updated() && yaw_ok && pitch_ok) {
    command.fire = true;
  }

  // 填写 AimDebug 成功路径（采样/协方差只在外部请求 debug 时计算）。
  dbg->status = AimStatus::Ok;
  dbg->control = command.control;
  dbg->fire_request = command.fire;
  dbg->trajectory_ok = true;
  dbg->yaw_ok = yaw_ok;
  dbg->pitch_ok = pitch_ok;
  dbg->near_distance = target.distance() < judge_distance_;
  dbg->aim_point_world = predicted;
  dbg->lead_world = predicted - aim_now_xyz;
  dbg->gimbal_yaw_rad = current_yaw;
  dbg->gimbal_pitch_rad = current_pitch;
  dbg->command_yaw_rad = command.yaw;
  dbg->command_pitch_rad = command.pitch;
  dbg->yaw_error_rad = command_yaw_error;
  dbg->pitch_error_rad = command_pitch_error;
  dbg->tolerance_rad = tolerance;
  if (lead_enabled) dbg->aim_plate = target.aim_plate_index(future);
  if (debug != nullptr) {
    dbg->cov_now = target.aim_position_covariance(held_or_now);
    dbg->cov_aim = target.aim_position_covariance(lead_enabled ? future : target.last_update());
    // 与 Aimer 完全一致的未来轨迹采样。
    const double horizon =
      std::clamp(std::max(0.4, dbg->lead_from_now_s + 0.30), 0.4, 1.2);
    constexpr int kSamples = 21;
    dbg->target_path_world.clear();
    dbg->target_path_world.reserve(kSamples);
    for (int i = 0; i < kSamples; ++i) {
      const double s = horizon * static_cast<double>(i) / static_cast<double>(kSamples - 1);
      const auto t = now + std::chrono::microseconds(static_cast<int>(s * 1e6));
      dbg->target_path_world.push_back(predicted_at(t));
    }
    // 从云台旋转中心（世界原点）沿实际发射方向采样的弹道弧，末点=最终瞄准点。
    const auto samples =
      tools::sample_ballistic(bullet_speed, trajectory.pitch, air_resistance_k_, fly_time, 25);
    dbg->ballistic_world.clear();
    dbg->ballistic_world.reserve(samples.size());
    for (const auto & sample : samples) {
      dbg->ballistic_world.push_back(cv::Vec3d(
        sample.horizontal * std::cos(desired_yaw), sample.horizontal * std::sin(desired_yaw),
        sample.height));
    }
    if (target.vehicle_mode()) {
      const VehicleState vs = target.predicted_vehicle_state(held_or_now);
      dbg->vehicle_center = vs.center;
      dbg->vehicle_velocity = vs.velocity;
      dbg->vehicle_yaw = vs.yaw;
      dbg->vehicle_yaw_rate = vs.yaw_rate;
    }
  }

  tools::logger()->debug(
    "[Aimer] pred=({:.2f},{:.2f},{:.2f}) m, cmd=({:.2f},{:.2f}) deg, err=({:.2f},{:.2f}) deg, "
    "fire={}",
    predicted[0], predicted[1], predicted[2], tools::rad2deg(command.yaw),
    tools::rad2deg(command.pitch), tools::rad2deg(command_yaw_error),
    tools::rad2deg(command_pitch_error), command.fire);

  return command;
}
}  // namespace auto_aim
