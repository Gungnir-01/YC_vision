#include "tasks/auto_aim/aimer.hpp"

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
    "k_ref={:.4f} -> k={:.4f} 1/s",
    air_temperature_c, air_pressure_kpa, air_density, reference_temperature_c,
    reference_pressure_kpa, reference_air_density, air_resistance_k_ref_, air_resistance_k_);
}

io::Command Aimer::aim(
  const std::list<Target> & targets, const io::GimbalState & state,
  const Transform & transform) const
{
  if (targets.empty()) return {};

  const Target & target = targets.front();
  if (!target.initialized()) return {};

  // 弹速来自下位机；异常值（0、负数、明显不可能）退回 25 m/s。
  // 真实弹速应通过测速仪/弹道试验标定，不能长期用默认值。
  const double bullet_speed = (state.bullet_speed > 10.0 && state.bullet_speed < 40.0)
                                ? state.bullet_speed
                                : 25.0;

  const auto now = std::chrono::steady_clock::now();
  const auto base_future =
    now + std::chrono::microseconds(static_cast<int>(aim_delay_ * 1e6));

  auto future = base_future;
  double fly_time = 0.0;
  tools::Trajectory trajectory;

  // temp_lost 期间默认不做陈旧速度外推（只保持最后有效瞄准点）；
  // 若 temp_lost_lead=true，则允许整车环模型继续预测，但仍受 max_lead_m 限幅。
  const bool lead_enabled = target.updated() || temp_lost_lead_;
  const auto predicted_at = [&](std::chrono::steady_clock::time_point t) {
    if (!lead_enabled) return target.predicted_aim_xyz(target.last_update());
    return target.predicted_aim_xyz(t);
  };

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
  // 保护性限幅：预测点相对当前瞄准点的提前量不超过 max_lead_m。
  // 防止坏关联/坏速度把 yaw 命令瞬间甩到很远；<=0 表示不限制。
  // 注意：temp_lost 且 temp_lost_lead=false 时 predicted 保持 last_update 的
  // 瞄准点（不随时间外推），此时不能再拿 predicted_aim_xyz(now) 当基准做
  // 限幅，否则会把陈旧的 now 外推点重新拉回命令里，违背 temp_lost_lead=false。
  if (max_lead_m_ > 0.0 && lead_enabled) {
    const cv::Vec3d aim_now = target.predicted_aim_xyz(now);
    const cv::Vec3d lead = predicted - aim_now;
    const double lead_norm = cv::norm(lead);
    if (lead_norm > max_lead_m_) {
      predicted = aim_now + lead * (max_lead_m_ / lead_norm);
      tools::logger()->debug(
        "[Aimer] lead clamped {:.2f} -> {:.2f} m (updated={})", lead_norm, max_lead_m_,
        target.updated());
    }
  }
  const double horizontal = std::hypot(predicted[0], predicted[1]);
  trajectory = tools::Trajectory(bullet_speed, horizontal, predicted[2], air_resistance_k_);
  if (trajectory.unsolvable) return {};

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

  if (
    auto_fire_ && target.updated() && std::abs(command_yaw_error) < tolerance &&
    std::abs(command_pitch_error) < tolerance) {
    command.fire = true;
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
