#include "tasks/auto_aim/fire_controller.hpp"

#include <algorithm>
#include <cmath>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

namespace auto_aim
{
namespace
{
double ms_between(
  std::chrono::steady_clock::time_point later,
  std::chrono::steady_clock::time_point earlier)
{
  return std::max(0.0, tools::delta_time(later, earlier) * 1000.0);
}
}  // namespace

const char * fire_reason_name(FireReason reason)
{
  switch (reason) {
    case FireReason::Firing: return "FIRING";
    case FireReason::Holding: return "HOLD";
    case FireReason::AutoFireDisabled: return "AUTO_FIRE_OFF";
    case FireReason::NoTarget: return "NO_TARGET";
    case FireReason::TargetNotInitialized: return "TARGET_NOT_INIT";
    case FireReason::TargetNotUpdated: return "TARGET_NOT_UPDATED";
    case FireReason::UnsolvableTrajectory: return "UNSOLVABLE";
    case FireReason::NotAutoAim: return "NOT_AUTO_AIM";
    case FireReason::NotAiming: return "NOT_AIMING";
    case FireReason::YawErrorTooLarge: return "YAW_ERR";
    case FireReason::PitchErrorTooLarge: return "PITCH_ERR";
    case FireReason::TargetSwitched: return "TARGET_SWITCHED";
    case FireReason::LegacyPassThrough: return "PASSTHROUGH";
    case FireReason::Idle: return "IDLE";
  }
  return "UNKNOWN";
}

FireController::FireController(const std::string & config_path)
{
  const auto yaml = tools::load(config_path);
  const auto gimbal = yaml["gimbal"];
  const auto fire = yaml["fire_controller"];
  const auto aimer = yaml["aimer"];

  const std::string protocol = tools::read<std::string>(gimbal, "protocol", "sp");
  seasky_ = protocol == "seasky";
  auto_fire_ = tools::read<bool>(aimer, "auto_fire", true);

  enabled_ = tools::read<bool>(fire, "enabled", true);
  keep_friction_ = tools::read<bool>(fire, "keep_friction", true);
  min_on_ms_ = tools::read<double>(fire, "min_on_ms", 250.0);
  release_tolerance_deg_ = tools::read<double>(fire, "release_tolerance_deg", 4.0);
  abort_tolerance_deg_ = tools::read<double>(fire, "abort_tolerance_deg", 8.0);
  if (!std::isfinite(min_on_ms_) || min_on_ms_ < 0.0) min_on_ms_ = 0.0;
  if (!std::isfinite(release_tolerance_deg_) || release_tolerance_deg_ < 0.0) {
    release_tolerance_deg_ = 4.0;
  }
  if (!std::isfinite(abort_tolerance_deg_) || abort_tolerance_deg_ < release_tolerance_deg_) {
    abort_tolerance_deg_ = std::max(release_tolerance_deg_, 8.0);
  }

  tools::logger()->info(
    "[Fire] protocol={} enabled={} auto_fire={} keep_friction={} min_on={:.0f}ms "
    "release_tol={:.1f}deg abort_tol={:.1f}deg",
    protocol, enabled_ ? 1 : 0, auto_fire_ ? 1 : 0, keep_friction_ ? 1 : 0, min_on_ms_,
    release_tolerance_deg_, abort_tolerance_deg_);
}

void FireController::reset()
{
  firing_ = false;
  aligned_ = false;
  fire_start_ = {};
  aligned_start_ = {};
  track_id_ = -1;
}

void FireController::fill_status_base(
  FireStatus & status, const io::Command & command, const io::GimbalState & state,
  bool auto_fire, int track_id) const
{
  status = FireStatus{};
  status.fire = command.fire;
  status.eligible = false;
  status.hold_active = false;
  status.keep_friction = command.keep_friction;
  status.auto_fire = auto_fire;
  status.reason = FireReason::Idle;
  status.release_tolerance_deg = release_tolerance_deg_;
  status.abort_tolerance_deg = abort_tolerance_deg_;
  status.track_id = track_id;
  (void)state;
}

io::Command FireController::idle(const io::GimbalState & state, FireStatus * status) const
{
  io::Command command;
  const bool keep = seasky_ && enabled_ && keep_friction_ && state.mode != io::GimbalMode::IDLE;
  command.keep_friction = keep;
  if (status != nullptr) {
    fill_status_base(*status, command, state, auto_fire_, -1);
    status->reason =
      state.mode == io::GimbalMode::IDLE ? FireReason::Idle : FireReason::NotAutoAim;
    status->keep_friction = keep;
    status->fire = false;
  }
  return command;
}

io::Command FireController::apply(
  const io::Command & raw, const AimDebug & aim, const io::GimbalState & state,
  std::chrono::steady_clock::time_point now, FireStatus * status)
{
  FireStatus local_status;
  FireStatus & st = status != nullptr ? *status : local_status;
  fill_status_base(st, raw, state, aim.auto_fire && auto_fire_, aim.track_id);

  // SP 协议或显式禁用：保持旧行为，只做透传（步兵不受 WDU 策略影响）。
  if (!seasky_ || !enabled_) {
    st.reason = FireReason::LegacyPassThrough;
    st.fire = raw.fire;
    st.eligible = raw.fire;
    st.keep_friction = false;
    return raw;
  }

  io::Command command = raw;
  const bool keep = keep_friction_ && state.mode != io::GimbalMode::IDLE;
  command.keep_friction = keep;
  st.keep_friction = keep;
  st.yaw_error_deg = tools::rad2deg(std::abs(aim.yaw_error_rad));
  st.pitch_error_deg = tools::rad2deg(std::abs(aim.pitch_error_rad));

  const auto stop = [&](FireReason reason) {
    firing_ = false;
    aligned_ = false;
    command.fire = false;
    st.fire = false;
    st.eligible = false;
    st.hold_active = false;
    st.held_ms = 0.0;
    st.aligned_ms = 0.0;
    st.reason = reason;
    return command;
  };

  if (state.mode != io::GimbalMode::AUTO_AIM) {
    // 非自瞄模式：即使调用方误把 raw.control=true 传进来，也不得继续控制/开火；
    // 只保留 AUTO_AIM 保活（若配置允许），避免切换到 buff/IDLE 时沿用旧瞄准量。
    command.control = false;
    command.yaw = 0.0;
    command.pitch = 0.0;
    command.fire = false;
    return stop(
      state.mode == io::GimbalMode::IDLE ? FireReason::Idle : FireReason::NotAutoAim);
  }

  // 换目标：立即停火并重置保持；即使新目标本帧也满足容差，也先停一帧再重新启动。
  if (aim.track_id >= 0) {
    if (track_id_ >= 0 && aim.track_id != track_id_) {
      firing_ = false;
      aligned_ = false;
      track_id_ = aim.track_id;
      st.track_id = aim.track_id;
      return stop(FireReason::TargetSwitched);
    }
    if (track_id_ < 0) track_id_ = aim.track_id;
    st.track_id = track_id_;
  }

  const bool auto_ok = aim.auto_fire && auto_fire_;
  const bool target_ok = aim.target_updated && aim.status == AimStatus::Ok && aim.trajectory_ok;
  const bool control_ok = aim.control && raw.control;
  const bool hard_ok = auto_ok && target_ok && control_ok;

  const auto reason_from_gates = [&]() {
    if (!auto_ok) return FireReason::AutoFireDisabled;
    if (aim.status == AimStatus::NoTarget) return FireReason::NoTarget;
    if (aim.status == AimStatus::TargetNotInitialized) return FireReason::TargetNotInitialized;
    if (aim.status == AimStatus::UnsolvableTrajectory || !aim.trajectory_ok) {
      return FireReason::UnsolvableTrajectory;
    }
    if (!aim.target_updated) return FireReason::TargetNotUpdated;
    if (!control_ok) return FireReason::NotAiming;
    return FireReason::NotAiming;
  };

  st.eligible = hard_ok && aim.yaw_ok && aim.pitch_ok;
  const bool aligned_now = hard_ok && raw.fire;
  if (aligned_now) {
    if (!aligned_) {
      aligned_ = true;
      aligned_start_ = now;
    }
  } else {
    aligned_ = false;
  }
  st.aligned_ms = aligned_ ? ms_between(now, aligned_start_) : 0.0;

  if (!hard_ok) {
    return stop(reason_from_gates());
  }

  if (firing_) {
    const double elapsed_ms = ms_between(now, fire_start_);
    const bool hold = elapsed_ms < min_on_ms_;
    const double limit_deg = hold ? abort_tolerance_deg_ : release_tolerance_deg_;
    if (st.yaw_error_deg > limit_deg) return stop(FireReason::YawErrorTooLarge);
    if (st.pitch_error_deg > limit_deg) return stop(FireReason::PitchErrorTooLarge);
    command.fire = true;
    st.fire = true;
    st.hold_active = hold;
    st.held_ms = elapsed_ms;
    st.reason = hold ? FireReason::Holding : FireReason::Firing;
    return command;
  }

  // 未开火：必须由 Aimer 单帧进入容差（raw.fire）触发，不能用迟滞容差启动。
  if (raw.fire) {
    firing_ = true;
    fire_start_ = now;
    const bool hold = min_on_ms_ > 0.0;
    command.fire = true;
    st.fire = true;
    st.hold_active = hold;
    st.held_ms = 0.0;
    st.reason = hold ? FireReason::Holding : FireReason::Firing;
    return command;
  }

  // 未开火且不在进入容差：给出最接近的原因。
  if (st.yaw_error_deg >= st.pitch_error_deg) {
    if (st.yaw_error_deg > release_tolerance_deg_) return stop(FireReason::YawErrorTooLarge);
  } else {
    if (st.pitch_error_deg > release_tolerance_deg_) return stop(FireReason::PitchErrorTooLarge);
  }
  return stop(FireReason::NotAiming);
}
}  // namespace auto_aim
