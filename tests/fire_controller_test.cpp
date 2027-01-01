// tests/fire_controller_test.cpp — FireController 确定性单元测试
//
// 用注入的 steady_clock 时间点驱动 FireController::apply()/idle()（不 sleep），
// 覆盖 WDU Seasky 开火门控：保摩擦轮、auto_fire 关闭、无目标/未初始化/不可解、
// temp_lost 硬停、进入容差启动、min_on_ms 最短保持、保持后 release 迟滞、
// 保持期内 abort 容差、换目标硬停、track_id 传递、IDLE/buff 空闲命令、
// SP / enabled=false 透传，以及输出 Command 经 io::wdu::encode_aim() 后的
// 0x0000 / 0x0002 / 0x0006 / 0x0009 标志位一致性。
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "io/command.hpp"
#include "io/wdu_sentry_protocol.hpp"
#include "tasks/auto_aim/aim_debug.hpp"
#include "tasks/auto_aim/fire_controller.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace
{
int failures = 0;

#define CHECK(condition)                                                       \
  do {                                                                         \
    if (!(condition)) {                                                        \
      std::printf("  [FAIL] %s:%d: %s\n", __FILE__, __LINE__, #condition);     \
      ++failures;                                                              \
    }                                                                          \
  } while (false)

#define CHECK_NEAR(actual, expected, tolerance)                                \
  do {                                                                         \
    const double check_actual = static_cast<double>(actual);                   \
    const double check_expected = static_cast<double>(expected);               \
    if (std::abs(check_actual - check_expected) > (tolerance)) {               \
      std::printf(                                                             \
        "  [FAIL] %s:%d: %s = %.6f, expected %.6f +/- %.6f\n", __FILE__,       \
        __LINE__, #actual, check_actual, check_expected,                       \
        static_cast<double>(tolerance));                                       \
      ++failures;                                                              \
    }                                                                          \
  } while (false)

using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

using auto_aim::AimDebug;
using auto_aim::AimStatus;
using auto_aim::FireController;
using auto_aim::FireReason;
using auto_aim::FireStatus;

// 与 fire_controller.hpp 的 0x0001 flags 约定一一对应：
//   flags = fire_mode | (target_state << 2)
//   0x0000 = NO_FIRE    + NO_TARGET
//   0x0002 = AUTO_AIM   + NO_TARGET      （只保摩擦轮/保链路，不算瞄准）
//   0x0006 = AUTO_AIM   + CONVERGING     （控制云台，但尚未请求开火）
//   0x0009 = AUTO_FIRE  + READY_TO_FIRE  （真正开火）
constexpr std::uint16_t kFlagsNoFireNoTarget = static_cast<std::uint16_t>(
  io::wdu::kFireNoFire | (io::wdu::kTargetNoTarget << 2));
constexpr std::uint16_t kFlagsKeepFriction = static_cast<std::uint16_t>(
  io::wdu::kFireAutoAim | (io::wdu::kTargetNoTarget << 2));
constexpr std::uint16_t kFlagsAimConverging = static_cast<std::uint16_t>(
  io::wdu::kFireAutoAim | (io::wdu::kTargetConverging << 2));
constexpr std::uint16_t kFlagsAutoFire = static_cast<std::uint16_t>(
  io::wdu::kFireAutoFire | (io::wdu::kTargetReadyToFire << 2));
constexpr std::uint16_t kFlagsSafeTracking = static_cast<std::uint16_t>(
  io::wdu::kFireNoFire | (io::wdu::kTargetConverging << 2));  // 0x0004

constexpr double kRadToDeg = 57.2957795130823208768;

struct DecodedAim
{
  bool ok = false;
  std::uint16_t cmd_id = 0;
  std::uint16_t flags = 0;
  std::size_t bytes = 0;
  float pitch_deg = 0.0f;
  float yaw_deg = 0.0f;
};

DecodedAim decode_aim(const io::Command & command)
{
  DecodedAim decoded;
  const auto bytes = io::wdu::encode_aim(command);
  decoded.bytes = bytes.size();

  io::wdu::Decoder decoder;
  decoder.feed(bytes.data(), bytes.size());
  io::wdu::Frame frame;
  decoded.ok = decoder.next(frame);
  if (!decoded.ok) return decoded;
  decoded.cmd_id = frame.cmd_id;
  decoded.flags = frame.flags;
  if (frame.floats.size() >= 2) {
    decoded.pitch_deg = frame.floats[0];
    decoded.yaw_deg = frame.floats[1];
  }
  return decoded;
}

#define CHECK_AIM_FLAGS(command, expected_flags)                                 \
  do {                                                                           \
    const auto check_decoded = decode_aim(command);                              \
    if (!check_decoded.ok || check_decoded.cmd_id != io::wdu::kCmdAim ||         \
        check_decoded.bytes != 18 ||                                             \
        check_decoded.flags != static_cast<std::uint16_t>(expected_flags)) {     \
      std::printf(                                                               \
        "  [FAIL] %s:%d: encode_aim flags=0x%04X cmd=0x%04X bytes=%zu ok=%d, "   \
        "expected flags 0x%04X\n",                                               \
        __FILE__, __LINE__, static_cast<unsigned>(check_decoded.flags),          \
        static_cast<unsigned>(check_decoded.cmd_id), check_decoded.bytes,        \
        check_decoded.ok ? 1 : 0, static_cast<unsigned>(expected_flags));        \
      ++failures;                                                                \
    }                                                                            \
  } while (false)

// ---------------------------------------------------------------------------
// 临时配置与构造辅助
// ---------------------------------------------------------------------------
std::vector<std::string> g_temp_configs;

std::string write_config(const std::string & name, const std::string & text)
{
  const std::string path =
    "/tmp/yc_fire_controller_test_" + std::to_string(::getpid()) + "_" + name + ".yaml";
  {
    std::ofstream out(path);
    out << text;
    if (!out) {
      std::printf("  [FAIL] cannot write temp config: %s\n", path.c_str());
      ++failures;
    }
  }
  g_temp_configs.push_back(path);
  return path;
}

std::string seasky_config(
  bool aimer_auto_fire = true, bool enabled = true, bool keep_friction = true,
  double min_on_ms = 250.0, double release_tol_deg = 4.0, double abort_tol_deg = 8.0,
  const std::string & protocol = "seasky")
{
  std::ostringstream out;
  out << "gimbal:\n"
      << "  protocol: " << protocol << "\n"
      << "aimer:\n"
      << "  auto_fire: " << (aimer_auto_fire ? "true" : "false") << "\n"
      << "fire_controller:\n"
      << "  enabled: " << (enabled ? "true" : "false") << "\n"
      << "  keep_friction: " << (keep_friction ? "true" : "false") << "\n"
      << "  min_on_ms: " << min_on_ms << "\n"
      << "  release_tolerance_deg: " << release_tol_deg << "\n"
      << "  abort_tolerance_deg: " << abort_tol_deg << "\n";
  return out.str();
}

Clock::time_point ms_after(Clock::time_point base, double ms)
{
  return base + std::chrono::duration_cast<Clock::duration>(
                  std::chrono::duration<double, std::milli>(ms));
}

io::GimbalState state_of(io::GimbalMode mode = io::GimbalMode::AUTO_AIM)
{
  io::GimbalState state;
  state.mode = mode;
  state.bullet_speed = 25.0;
  return state;
}

// 与 Aimer 成功路径一致：目标本帧有量测、弹道可解、在容差内、请求开火。
AimDebug aim_ok(int track_id = 5)
{
  AimDebug aim;
  aim.status = AimStatus::Ok;
  aim.control = true;
  aim.fire_request = true;
  aim.auto_fire = true;
  aim.target_updated = true;
  aim.trajectory_ok = true;
  aim.yaw_ok = true;
  aim.pitch_ok = true;
  aim.track_id = track_id;
  aim.yaw_error_rad = 0.0;
  aim.pitch_error_rad = 0.0;
  return aim;
}

// Aimer 返回的相对角命令（control=true；fire 由调用方指定）。
io::Command raw_aim(bool fire, double yaw = 0.1, double pitch = 0.05)
{
  io::Command command;
  command.control = true;
  command.fire = fire;
  command.keep_friction = false;
  command.yaw = yaw;
  command.pitch = pitch;
  return command;
}

void set_in_tolerance(AimDebug & aim, bool in_tolerance)
{
  aim.yaw_ok = in_tolerance;
  aim.pitch_ok = in_tolerance;
}

void set_errors_deg(AimDebug & aim, double yaw_deg, double pitch_deg)
{
  aim.yaw_error_rad = tools::deg2rad(yaw_deg);
  aim.pitch_error_rad = tools::deg2rad(pitch_deg);
}

// temp_lost：tracker/aimer 仍保持控制与瞄准点，但本帧没有新量测（updated=false）。
void set_temp_lost(AimDebug & aim)
{
  aim.target_updated = false;
  aim.fire_request = false;
  set_in_tolerance(aim, false);
}

// Aimer 未进入自身容差（fire_request=false），但仍控制云台并给出误差。
void set_not_in_tolerance(AimDebug & aim, double yaw_deg, double pitch_deg = 0.0)
{
  aim.fire_request = false;
  set_in_tolerance(aim, false);
  set_errors_deg(aim, yaw_deg, pitch_deg);
}

// ---------------------------------------------------------------------------
// 测试用例
// ---------------------------------------------------------------------------

// 默认配置（最小 YAML）+ idle()：IDLE 发 NO_FIRE；buff 模式保摩擦轮。
void test_defaults_and_idle()
{
  FireController fc(write_config("defaults", "gimbal:\n  protocol: seasky\n"));
  fc.set_allow_live_fire(true);  // 测试显式武装；默认闭锁另测
  CHECK(fc.seasky());
  CHECK(fc.enabled());
  CHECK(fc.keep_friction());

  FireStatus st;
  auto cmd = fc.idle(state_of(io::GimbalMode::IDLE), &st);
  CHECK(!cmd.control);
  CHECK(!cmd.fire);
  CHECK(!cmd.keep_friction);
  CHECK(!st.fire);
  CHECK(!st.eligible);
  CHECK(!st.hold_active);
  CHECK(!st.keep_friction);
  CHECK(st.reason == FireReason::Idle);
  CHECK_AIM_FLAGS(cmd, kFlagsNoFireNoTarget);

  for (const auto mode : {io::GimbalMode::SMALL_BUFF, io::GimbalMode::BIG_BUFF}) {
    cmd = fc.idle(state_of(mode), &st);
    CHECK(!cmd.control);
    CHECK(!cmd.fire);
    CHECK(cmd.keep_friction);
    CHECK(!st.fire);
    CHECK(st.keep_friction);
    CHECK(st.reason == FireReason::NotAutoAim);
    CHECK(st.auto_fire);  // aimer.auto_fire 默认 true
    CHECK_NEAR(st.release_tolerance_deg, 4.0, 1e-12);
    CHECK_NEAR(st.abort_tolerance_deg, 8.0, 1e-12);
    CHECK_AIM_FLAGS(cmd, kFlagsKeepFriction);
  }

  // status 可省略（nullptr）。
  cmd = fc.idle(state_of(io::GimbalMode::SMALL_BUFF));
  CHECK(cmd.keep_friction);
  CHECK(!cmd.control);
  CHECK(!cmd.fire);
}

// keep_friction / fire_controller.enabled 配置。
void test_keep_friction_and_enabled_config()
{
  // keep_friction=false：接管时不保摩擦轮；无目标帧退化为 0x0000，但开火不受影响。
  {
    FireController fc(write_config("no_keep", seasky_config(true, true, false)));
  fc.set_allow_live_fire(true);  // 测试显式武装；默认闭锁另测
    CHECK(fc.seasky());
    CHECK(fc.enabled());
    CHECK(!fc.keep_friction());

    FireStatus st;
    AimDebug aim;
    aim.auto_fire = true;
    aim.status = AimStatus::NoTarget;
    aim.track_id = -1;
    auto cmd = fc.apply(io::Command{}, aim, state_of(), Clock::now(), &st);
    CHECK(!cmd.control);
    CHECK(!cmd.fire);
    CHECK(!cmd.keep_friction);
    CHECK(!st.fire);
    CHECK(!st.keep_friction);
    CHECK(st.reason == FireReason::NoTarget);
    CHECK_AIM_FLAGS(cmd, kFlagsNoFireNoTarget);

    // 开火仍为 AUTO_FIRE（keep_friction 只影响非控制/保活帧）。
    aim = aim_ok(5);
    cmd = fc.apply(raw_aim(true), aim, state_of(), Clock::now() + 10ms, &st);
    CHECK(cmd.control);
    CHECK(cmd.fire);
    CHECK(!cmd.keep_friction);
    CHECK(st.fire);
    CHECK(st.reason == FireReason::Holding);
    CHECK_AIM_FLAGS(cmd, kFlagsAutoFire);

    // idle() 的 buff 模式也不再保活。
    cmd = fc.idle(state_of(io::GimbalMode::SMALL_BUFF), &st);
    CHECK(!cmd.keep_friction);
    CHECK(st.reason == FireReason::NotAutoAim);
    CHECK_AIM_FLAGS(cmd, kFlagsNoFireNoTarget);
  }

  // fire_controller.enabled=false：Seaskey 也原样透传，不保摩擦轮。
  {
    FireController fc(write_config("disabled", seasky_config(true, false, true)));
  fc.set_allow_live_fire(true);  // 测试显式武装；默认闭锁另测
    CHECK(fc.seasky());
    CHECK(!fc.enabled());
    CHECK(!fc.keep_friction());

    FireStatus st;
    const auto aim = aim_ok(5);
    const auto raw = raw_aim(true, 0.25, -0.125);
    auto cmd = fc.apply(raw, aim, state_of(), Clock::now(), &st);
    CHECK(st.reason == FireReason::LegacyPassThrough);
    CHECK(cmd.control == raw.control);
    CHECK(cmd.fire == raw.fire);
    CHECK(!cmd.keep_friction);
    CHECK_NEAR(cmd.yaw, raw.yaw, 1e-15);
    CHECK_NEAR(cmd.pitch, raw.pitch, 1e-15);
    CHECK(st.fire);
    CHECK(st.eligible);
    CHECK(!st.keep_friction);
    CHECK(st.track_id == 5);

    cmd = fc.idle(state_of(io::GimbalMode::SMALL_BUFF), &st);
    CHECK(!cmd.keep_friction);
    CHECK(!cmd.fire);
    CHECK(st.reason == FireReason::NotAutoAim);
    CHECK(!st.keep_friction);
  }
}

// SP 协议（步兵）完全透传：不套用 WDU 的保活/保持/迟滞/换目标策略。
void test_sp_pass_through()
{
  FireController fc(
    write_config("sp", seasky_config(true, true, true, 250.0, 4.0, 8.0, "sp")));
  fc.set_allow_live_fire(true);  // 测试显式武装；默认闭锁另测
  CHECK(!fc.seasky());
  CHECK(fc.enabled());
  CHECK(!fc.keep_friction());

  FireStatus st;
  const auto aim = aim_ok(5);

  auto raw = raw_aim(true, 0.25, -0.125);
  auto cmd = fc.apply(raw, aim, state_of(), Clock::now(), &st);
  CHECK(cmd.control);
  CHECK(cmd.fire);
  CHECK(!cmd.keep_friction);
  CHECK_NEAR(cmd.yaw, raw.yaw, 1e-15);
  CHECK_NEAR(cmd.pitch, raw.pitch, 1e-15);
  CHECK(st.reason == FireReason::LegacyPassThrough);
  CHECK(st.fire);
  CHECK(st.eligible);
  CHECK(!st.keep_friction);
  CHECK(st.track_id == 5);
  CHECK(st.auto_fire);

  // raw.fire=false 不被门控改写；IDLE 也不强制 NO_FIRE（仍然原样透传）。
  raw = raw_aim(false, 0.3, 0.0);
  cmd = fc.apply(raw, aim, state_of(io::GimbalMode::IDLE), Clock::now() + 10ms, &st);
  CHECK(cmd.control);
  CHECK(!cmd.fire);
  CHECK(st.reason == FireReason::LegacyPassThrough);
  CHECK(!st.fire);
  CHECK(!st.eligible);
  CHECK(!st.keep_friction);

  // idle() 在 SP 下不发保活：buff 也返回空命令。
  cmd = fc.idle(state_of(io::GimbalMode::SMALL_BUFF), &st);
  CHECK(!cmd.control);
  CHECK(!cmd.fire);
  CHECK(!cmd.keep_friction);
  CHECK(st.reason == FireReason::NotAutoAim);
  CHECK(!st.keep_friction);
  CHECK_AIM_FLAGS(cmd, kFlagsNoFireNoTarget);
}

// auto_fire=false（配置或运行时）：绝不启动 AUTO_FIRE；有目标仍发送 AUTO_AIM/CONVERGING。
void test_auto_fire_disabled()
{
  // aimer.auto_fire=false：Aimer 不会请求开火，raw.fire=false。
  {
    FireController fc(write_config("auto_fire_off", seasky_config(false, true, true)));
  fc.set_allow_live_fire(true);  // 测试显式武装；默认闭锁另测
    FireStatus st;
    auto aim = aim_ok(5);
    aim.auto_fire = false;
    auto cmd = fc.apply(raw_aim(false), aim, state_of(), Clock::now(), &st);
    CHECK(cmd.control);
    CHECK(!cmd.fire);
    CHECK(cmd.keep_friction);
    CHECK(!st.fire);
    CHECK(!st.eligible);
    CHECK(!st.auto_fire);
    CHECK(st.reason == FireReason::AutoFireDisabled);
    CHECK_AIM_FLAGS(cmd, kFlagsAimConverging);

    // 异常输入 raw.fire=true 也必须被拒绝。
    cmd = fc.apply(raw_aim(true), aim, state_of(), Clock::now() + 10ms, &st);
    CHECK(cmd.control);
    CHECK(!cmd.fire);
    CHECK(!st.fire);
    CHECK(st.reason == FireReason::AutoFireDisabled);
    CHECK_AIM_FLAGS(cmd, kFlagsAimConverging);
  }

  // 配置允许开火，但运行时 AimDebug.auto_fire=false（例如调试关闭）：同样不启动。
  {
    FireController fc(write_config("runtime_auto_fire_off", seasky_config(true, true, true)));
  fc.set_allow_live_fire(true);  // 测试显式武装；默认闭锁另测
    FireStatus st;
    auto aim = aim_ok(5);
    aim.auto_fire = false;
    auto cmd = fc.apply(raw_aim(true), aim, state_of(), Clock::now(), &st);
    CHECK(cmd.control);
    CHECK(!cmd.fire);
    CHECK(!st.auto_fire);
    CHECK(st.reason == FireReason::AutoFireDisabled);
    CHECK_AIM_FLAGS(cmd, kFlagsAimConverging);
  }
}

// 无目标 / 目标未初始化 / 弹道无解 / 未更新 / 未控制 / 误差过大：硬门与原因优先级。
void test_no_target_and_gates()
{
  FireController fc(write_config("gates", seasky_config()));
  fc.set_allow_live_fire(true);  // 测试显式武装；默认闭锁另测
  FireStatus st;
  const auto state = state_of();
  const auto t0 = Clock::now();

  // 无目标：Aimer 返回空命令（control=false），FireController 保留 keep_friction -> 0x0002。
  AimDebug aim;
  aim.auto_fire = true;
  aim.status = AimStatus::NoTarget;
  auto cmd = fc.apply(io::Command{}, aim, state, t0, &st);
  CHECK(!cmd.control);
  CHECK(!cmd.fire);
  CHECK(cmd.keep_friction);
  CHECK(!st.fire);
  CHECK(!st.eligible);
  CHECK(st.keep_friction);
  CHECK(st.reason == FireReason::NoTarget);
  CHECK(st.track_id == -1);
  CHECK_AIM_FLAGS(cmd, kFlagsKeepFriction);

  // 目标未初始化。
  aim = AimDebug{};
  aim.auto_fire = true;
  aim.status = AimStatus::TargetNotInitialized;
  cmd = fc.apply(io::Command{}, aim, state, t0 + 10ms, &st);
  CHECK(!cmd.fire);
  CHECK(cmd.keep_friction);
  CHECK(st.reason == FireReason::TargetNotInitialized);
  CHECK_AIM_FLAGS(cmd, kFlagsKeepFriction);

  // 弹道无解：Aimer 返回空命令；即使异常传入 raw.fire=true 也不得开火。
  aim = aim_ok(5);
  aim.status = AimStatus::UnsolvableTrajectory;
  aim.trajectory_ok = false;
  aim.control = false;
  set_in_tolerance(aim, false);
  auto raw = io::Command{};
  raw.fire = true;  // raw.control=false，fire 无意义
  cmd = fc.apply(raw, aim, state, t0 + 20ms, &st);
  CHECK(!cmd.control);
  CHECK(!cmd.fire);
  CHECK(cmd.keep_friction);
  CHECK(st.reason == FireReason::UnsolvableTrajectory);
  CHECK_AIM_FLAGS(cmd, kFlagsKeepFriction);

  // temp_lost：target_updated=false，但 Aimer 仍控制云台（raw.control=true, fire=false）。
  aim = aim_ok(5);
  set_temp_lost(aim);
  raw = raw_aim(false);
  cmd = fc.apply(raw, aim, state, t0 + 30ms, &st);
  CHECK(cmd.control);
  CHECK(!cmd.fire);
  CHECK(cmd.keep_friction);
  CHECK(st.reason == FireReason::TargetNotUpdated);
  CHECK_AIM_FLAGS(cmd, kFlagsAimConverging);

  // trajectory_ok=false（status 仍 Ok）-> UNSOLVABLE。
  aim = aim_ok(5);
  aim.trajectory_ok = false;
  raw = raw_aim(true);
  cmd = fc.apply(raw, aim, state, t0 + 40ms, &st);
  CHECK(cmd.control);
  CHECK(!cmd.fire);
  CHECK(st.reason == FireReason::UnsolvableTrajectory);
  CHECK_AIM_FLAGS(cmd, kFlagsAimConverging);

  // aim.control=false（目标/轨迹有效）-> NOT_AIMING；raw.control 仍为 true。
  aim = aim_ok(5);
  aim.control = false;
  raw = raw_aim(true);
  cmd = fc.apply(raw, aim, state, t0 + 50ms, &st);
  CHECK(cmd.control);
  CHECK(!cmd.fire);
  CHECK(st.reason == FireReason::NotAiming);
  CHECK_AIM_FLAGS(cmd, kFlagsAimConverging);

  // raw.control=false -> NOT_AIMING；命令退化为保活帧 0x0002。
  aim = aim_ok(5);
  raw = raw_aim(true);
  raw.control = false;
  cmd = fc.apply(raw, aim, state, t0 + 60ms, &st);
  CHECK(!cmd.control);
  CHECK(!cmd.fire);
  CHECK(cmd.keep_friction);
  CHECK(st.reason == FireReason::NotAiming);
  CHECK_AIM_FLAGS(cmd, kFlagsKeepFriction);

  // 未开火且已超过 release 容差：按轴报告 YAW_ERR / PITCH_ERR。
  aim = aim_ok(5);
  set_not_in_tolerance(aim, 4.5, 0.0);
  cmd = fc.apply(raw_aim(false), aim, state, t0 + 70ms, &st);
  CHECK(!cmd.fire);
  CHECK(st.reason == FireReason::YawErrorTooLarge);
  CHECK_AIM_FLAGS(cmd, kFlagsAimConverging);

  aim = aim_ok(5);
  set_not_in_tolerance(aim, 0.0, 4.5);
  cmd = fc.apply(raw_aim(false), aim, state, t0 + 80ms, &st);
  CHECK(!cmd.fire);
  CHECK(st.reason == FireReason::PitchErrorTooLarge);

  // 未开火 + 误差在 release 容差内但 raw.fire=false（Aimer 未进入其更严容差）：
  // 不能用迟滞容差启动，只能等 Aimer 的 raw.fire。
  aim = aim_ok(5);
  set_not_in_tolerance(aim, 3.5, 3.5);
  cmd = fc.apply(raw_aim(false), aim, state, t0 + 90ms, &st);
  CHECK(cmd.control);
  CHECK(!cmd.fire);
  CHECK(!st.eligible);
  CHECK(st.reason == FireReason::NotAiming);
  CHECK_AIM_FLAGS(cmd, kFlagsAimConverging);
}

// 进入容差启动、min_on=250ms 保持、之后 4° release 迟滞（pitch 轴同样）。
void test_start_min_on_and_release_hysteresis()
{
  FireController fc(write_config("default_hysteresis", seasky_config()));
  fc.set_allow_live_fire(true);  // 测试显式武装；默认闭锁另测
  FireStatus st;
  const auto state = state_of();
  const auto t0 = Clock::now();

  // 进入容差的那一帧（raw.fire=true）立刻启动 AUTO_FIRE，并进入 min_on 保持窗口。
  auto aim = aim_ok(5);
  auto raw = raw_aim(true);
  auto cmd = fc.apply(raw, aim, state, t0, &st);
  CHECK(cmd.control);
  CHECK(cmd.fire);
  CHECK(cmd.keep_friction);
  CHECK_NEAR(cmd.yaw, raw.yaw, 1e-15);
  CHECK_NEAR(cmd.pitch, raw.pitch, 1e-15);
  CHECK(st.fire);
  CHECK(st.eligible);
  CHECK(st.hold_active);
  CHECK(st.reason == FireReason::Holding);
  CHECK_NEAR(st.held_ms, 0.0, 1e-9);
  CHECK(st.track_id == 5);
  CHECK_AIM_FLAGS(cmd, kFlagsAutoFire);

  // 保持期内：Aimer 本帧退出容差（raw.fire=false, yaw_ok=false），但误差 5° <= abort 8°，
  // 仍继续 AUTO_FIRE；eligible 仍按 Aimer 的 yaw_ok/pitch_ok 为 false。
  aim = aim_ok(5);
  set_not_in_tolerance(aim, 5.0, 0.0);
  cmd = fc.apply(raw_aim(false), aim, state, ms_after(t0, 100.0), &st);
  CHECK(cmd.fire);
  CHECK(!st.eligible);
  CHECK(st.hold_active);
  CHECK(st.reason == FireReason::Holding);
  CHECK_NEAR(st.held_ms, 100.0, 1e-6);
  CHECK_AIM_FLAGS(cmd, kFlagsAutoFire);

  // 保持窗口边界：249 ms 仍处于保持（5° <= abort 8°）。
  cmd = fc.apply(raw_aim(false), aim, state, ms_after(t0, 249.0), &st);
  CHECK(cmd.fire);
  CHECK(st.hold_active);
  CHECK(st.reason == FireReason::Holding);
  CHECK_NEAR(st.held_ms, 249.0, 1e-6);

  // 250 ms 边界：hold 结束，改用 release 4°；误差 3.9° <= 4° 继续开火。
  aim = aim_ok(5);
  set_not_in_tolerance(aim, 3.9, 0.0);
  cmd = fc.apply(raw_aim(false), aim, state, ms_after(t0, 250.0), &st);
  CHECK(cmd.fire);
  CHECK(!st.hold_active);
  CHECK(st.reason == FireReason::Firing);
  CHECK_NEAR(st.held_ms, 250.0, 1e-6);
  CHECK_AIM_FLAGS(cmd, kFlagsAutoFire);

  // 释放迟滞：3.9° 继续。
  cmd = fc.apply(raw_aim(false), aim, state, ms_after(t0, 280.0), &st);
  CHECK(cmd.fire);
  CHECK(st.reason == FireReason::Firing);

  // 释放迟滞：4.1° 立即停火（4° 上限）；控制角仍发送 -> 0x0006 AUTO_AIM/CONVERGING。
  aim = aim_ok(5);
  set_not_in_tolerance(aim, 4.1, 0.0);
  cmd = fc.apply(raw_aim(false), aim, state, ms_after(t0, 300.0), &st);
  CHECK(cmd.control);
  CHECK(!cmd.fire);
  CHECK(cmd.keep_friction);
  CHECK(!st.fire);
  CHECK(!st.hold_active);
  CHECK(st.reason == FireReason::YawErrorTooLarge);
  CHECK_AIM_FLAGS(cmd, kFlagsAimConverging);

  // 停火后不能仅凭 3.9°（在 release 容差内）重新启动；必须重新收到 raw.fire=true。
  aim = aim_ok(5);
  set_not_in_tolerance(aim, 3.9, 0.0);
  cmd = fc.apply(raw_aim(false), aim, state, ms_after(t0, 310.0), &st);
  CHECK(!cmd.fire);
  CHECK(st.reason == FireReason::NotAiming);
  CHECK_AIM_FLAGS(cmd, kFlagsAimConverging);

  // 重新进入容差：立即重新开始，min_on 从 0 重新计时。
  aim = aim_ok(5);
  cmd = fc.apply(raw_aim(true), aim, state, ms_after(t0, 320.0), &st);
  CHECK(cmd.fire);
  CHECK(st.hold_active);
  CHECK(st.reason == FireReason::Holding);
  CHECK_NEAR(st.held_ms, 0.0, 1e-9);
  CHECK_AIM_FLAGS(cmd, kFlagsAutoFire);

  // pitch 轴：保持结束后 3.9° 继续、4.1° 停火（320 + 250 = 570ms 处 hold 恰好结束）。
  aim = aim_ok(5);
  set_not_in_tolerance(aim, 0.0, 3.9);
  cmd = fc.apply(raw_aim(false), aim, state, ms_after(t0, 570.0), &st);
  CHECK(cmd.fire);
  CHECK(!st.hold_active);
  CHECK(st.reason == FireReason::Firing);

  aim = aim_ok(5);
  set_not_in_tolerance(aim, 0.0, 4.1);
  cmd = fc.apply(raw_aim(false), aim, state, ms_after(t0, 580.0), &st);
  CHECK(!cmd.fire);
  CHECK(st.reason == FireReason::PitchErrorTooLarge);
  CHECK_AIM_FLAGS(cmd, kFlagsAimConverging);
}

// 保持期内 abort 8°：7.9° 允许，8.1° 立即硬停（不能等 min_on 结束）。
void test_abort_during_hold()
{
  FireController fc(write_config("abort", seasky_config()));
  fc.set_allow_live_fire(true);  // 测试显式武装；默认闭锁另测
  FireStatus st;
  const auto state = state_of();
  const auto t0 = Clock::now();

  auto aim = aim_ok(5);
  auto cmd = fc.apply(raw_aim(true), aim, state, t0, &st);
  CHECK(cmd.fire);
  CHECK(st.hold_active);
  CHECK(st.reason == FireReason::Holding);

  // 50 ms 时 yaw 误差 7.9° <= abort 8°：保持期内继续开火。
  aim = aim_ok(5);
  set_not_in_tolerance(aim, 7.9, 0.0);
  cmd = fc.apply(raw_aim(false), aim, state, ms_after(t0, 50.0), &st);
  CHECK(cmd.fire);
  CHECK(st.hold_active);
  CHECK(st.reason == FireReason::Holding);
  CHECK_NEAR(st.held_ms, 50.0, 1e-6);
  CHECK_AIM_FLAGS(cmd, kFlagsAutoFire);

  // 60 ms 时 yaw 误差 8.1° > abort 8°：立即停火（此时远未到 250ms）。
  aim = aim_ok(5);
  set_not_in_tolerance(aim, 8.1, 0.0);
  cmd = fc.apply(raw_aim(false), aim, state, ms_after(t0, 60.0), &st);
  CHECK(cmd.control);
  CHECK(!cmd.fire);
  CHECK(cmd.keep_friction);
  CHECK(!st.fire);
  CHECK(!st.hold_active);
  CHECK(st.reason == FireReason::YawErrorTooLarge);
  CHECK_AIM_FLAGS(cmd, kFlagsAimConverging);

  // 重新启动后，保持期内 pitch 8.1° 同样硬停。
  aim = aim_ok(5);
  cmd = fc.apply(raw_aim(true), aim, state, ms_after(t0, 70.0), &st);
  CHECK(cmd.fire);
  CHECK(st.hold_active);

  aim = aim_ok(5);
  set_not_in_tolerance(aim, 0.0, 8.1);
  cmd = fc.apply(raw_aim(false), aim, state, ms_after(t0, 80.0), &st);
  CHECK(!cmd.fire);
  CHECK(!st.hold_active);
  CHECK(st.reason == FireReason::PitchErrorTooLarge);
  CHECK_AIM_FLAGS(cmd, kFlagsAimConverging);
}

// temp_lost 硬停 / track_id 传递 / 换目标硬停一帧 / 完全丢失后新目标仍需先停一帧。
void test_temp_lost_and_target_switch()
{
  FireController fc(write_config("targets", seasky_config()));
  fc.set_allow_live_fire(true);  // 测试显式武装；默认闭锁另测
  FireStatus st;
  const auto state = state_of();
  const auto t0 = Clock::now();

  // 启动并记录 track_id。
  auto aim = aim_ok(5);
  auto cmd = fc.apply(raw_aim(true), aim, state, t0, &st);
  CHECK(cmd.fire);
  CHECK(st.hold_active);
  CHECK(st.track_id == 5);
  CHECK_AIM_FLAGS(cmd, kFlagsAutoFire);

  // temp_lost：仍控制云台，但 target_updated=false；保持期内也立即硬停。
  aim = aim_ok(5);
  set_temp_lost(aim);
  cmd = fc.apply(raw_aim(false), aim, state, ms_after(t0, 60.0), &st);
  CHECK(cmd.control);
  CHECK(!cmd.fire);
  CHECK(cmd.keep_friction);
  CHECK(!st.fire);
  CHECK(!st.eligible);
  CHECK(!st.hold_active);
  CHECK(st.reason == FireReason::TargetNotUpdated);
  CHECK(st.track_id == 5);
  CHECK_AIM_FLAGS(cmd, kFlagsAimConverging);

  // 同一目标恢复（本帧更新且重新进入容差）：可立即重新启动。
  aim = aim_ok(5);
  cmd = fc.apply(raw_aim(true), aim, state, ms_after(t0, 70.0), &st);
  CHECK(cmd.fire);
  CHECK(st.hold_active);
  CHECK(st.reason == FireReason::Holding);
  CHECK(st.track_id == 5);
  CHECK_AIM_FLAGS(cmd, kFlagsAutoFire);

  // 换目标：即使新目标本帧完全满足容差 + raw.fire=true，也先停一帧（TARGET_SWITCHED），
  // 不把旧目标的保持窗口/开火状态带过去。
  aim = aim_ok(6);
  cmd = fc.apply(raw_aim(true), aim, state, ms_after(t0, 90.0), &st);
  CHECK(cmd.control);
  CHECK(!cmd.fire);
  CHECK(cmd.keep_friction);
  CHECK(!st.fire);
  CHECK(!st.hold_active);
  CHECK(st.reason == FireReason::TargetSwitched);
  CHECK(st.track_id == 6);
  CHECK_AIM_FLAGS(cmd, kFlagsAimConverging);

  // 下一帧同 track_id 才重新启动，min_on 重新计时。
  aim = aim_ok(6);
  cmd = fc.apply(raw_aim(true), aim, state, ms_after(t0, 100.0), &st);
  CHECK(cmd.fire);
  CHECK(st.hold_active);
  CHECK(st.reason == FireReason::Holding);
  CHECK_NEAR(st.held_ms, 0.0, 1e-9);
  CHECK(st.track_id == 6);
  CHECK_AIM_FLAGS(cmd, kFlagsAutoFire);

  // 完全丢失（Aimer 空命令，status=NoTarget）：保摩擦轮 0x0002，清空开火状态。
  aim = AimDebug{};
  aim.auto_fire = true;
  aim.status = AimStatus::NoTarget;
  cmd = fc.apply(io::Command{}, aim, state, ms_after(t0, 110.0), &st);
  CHECK(!cmd.control);
  CHECK(!cmd.fire);
  CHECK(cmd.keep_friction);
  CHECK(!st.hold_active);
  CHECK(st.reason == FireReason::NoTarget);
  CHECK(st.track_id == -1);
  CHECK_AIM_FLAGS(cmd, kFlagsKeepFriction);

  // 丢失后出现不同 track_id 的新目标：仍先报 TARGET_SWITCHED 停一帧，再启动。
  aim = aim_ok(7);
  cmd = fc.apply(raw_aim(true), aim, state, ms_after(t0, 120.0), &st);
  CHECK(!cmd.fire);
  CHECK(st.reason == FireReason::TargetSwitched);
  CHECK(st.track_id == 7);
  CHECK_AIM_FLAGS(cmd, kFlagsAimConverging);

  aim = aim_ok(7);
  cmd = fc.apply(raw_aim(true), aim, state, ms_after(t0, 130.0), &st);
  CHECK(cmd.fire);
  CHECK(st.reason == FireReason::Holding);
  CHECK(st.track_id == 7);
  CHECK_AIM_FLAGS(cmd, kFlagsAutoFire);
}

// 自定义 min_on/release/abort 真正生效；非法/负配置回退安全值；min_on=0 立即 Firing。
void test_custom_config_and_min_on_zero()
{
  // 自定义 100ms / 5° / 9°。
  {
    FireController fc(
      write_config("custom", seasky_config(true, true, true, 100.0, 5.0, 9.0)));
  fc.set_allow_live_fire(true);  // 测试显式武装；默认闭锁另测
    FireStatus st;
    const auto t0 = Clock::now();
    auto aim = aim_ok(5);
    auto cmd = fc.apply(raw_aim(true), aim, state_of(), t0, &st);
    CHECK(cmd.fire);
    CHECK(st.hold_active);
    CHECK_NEAR(st.release_tolerance_deg, 5.0, 1e-12);
    CHECK_NEAR(st.abort_tolerance_deg, 9.0, 1e-12);
    CHECK_AIM_FLAGS(cmd, kFlagsAutoFire);

    // 99 ms 且 8.5° <= abort 9°：仍在保持。
    aim = aim_ok(5);
    set_not_in_tolerance(aim, 8.5, 0.0);
    cmd = fc.apply(raw_aim(false), aim, state_of(), ms_after(t0, 99.0), &st);
    CHECK(cmd.fire);
    CHECK(st.hold_active);
    CHECK(st.reason == FireReason::Holding);

    // 100 ms 边界后改用 release 5°；8.5° > 5° 停火。
    cmd = fc.apply(raw_aim(false), aim, state_of(), ms_after(t0, 100.0), &st);
    CHECK(!cmd.fire);
    CHECK(st.reason == FireReason::YawErrorTooLarge);
    CHECK_AIM_FLAGS(cmd, kFlagsAimConverging);
  }

  // 非法/负配置：min_on_ms=-5 -> 0（启动即 Firing，无保持）；
  // release=-1 -> 4；abort=2 (< release) -> max(release, 8) = 8。
  {
    const std::string text =
      "gimbal:\n  protocol: seasky\n"
      "aimer:\n  auto_fire: true\n"
      "fire_controller:\n"
      "  enabled: true\n"
      "  keep_friction: true\n"
      "  min_on_ms: -5\n"
      "  release_tolerance_deg: -1\n"
      "  abort_tolerance_deg: 2\n";
    FireController fc(write_config("clamps", text));
  fc.set_allow_live_fire(true);  // 测试显式武装；默认闭锁另测
    FireStatus st;
    auto aim = aim_ok(5);
    auto cmd = fc.apply(raw_aim(true), aim, state_of(), Clock::now(), &st);
    CHECK(cmd.fire);
    CHECK(!st.hold_active);
    CHECK(st.reason == FireReason::Firing);
    CHECK_NEAR(st.held_ms, 0.0, 1e-9);
    CHECK_NEAR(st.release_tolerance_deg, 4.0, 1e-12);
    CHECK_NEAR(st.abort_tolerance_deg, 8.0, 1e-12);
    CHECK_AIM_FLAGS(cmd, kFlagsAutoFire);
  }

  // 非有限配置值回退安全默认：min_on->0、release->4、abort->8。
  {
    const std::string text =
      "gimbal:\n  protocol: seasky\n"
      "aimer:\n  auto_fire: true\n"
      "fire_controller:\n"
      "  min_on_ms: nan\n"
      "  release_tolerance_deg: nan\n"
      "  abort_tolerance_deg: nan\n";
    FireController fc(write_config("nan_cfg", text));
  fc.set_allow_live_fire(true);  // 测试显式武装；默认闭锁另测
    FireStatus st;
    auto aim = aim_ok(5);
    auto cmd = fc.apply(raw_aim(true), aim, state_of(), Clock::now(), &st);
    CHECK(cmd.fire);
    CHECK(!st.hold_active);
    CHECK(st.reason == FireReason::Firing);
    CHECK_NEAR(st.release_tolerance_deg, 4.0, 1e-12);
    CHECK_NEAR(st.abort_tolerance_deg, 8.0, 1e-12);
    CHECK_AIM_FLAGS(cmd, kFlagsAutoFire);
  }
}

// 安全闸：默认闭锁（无 --allow-fire 绝不发 AUTO_FIRE）；--tracking-only 只发 NO_FIRE。
void test_live_fire_interlock_and_safe_tracking()
{
  {
    FireController fc(write_config("interlock_default", seasky_config()));
    // 默认未武装：即使 aimer.auto_fire=true、目标/容差都满足，也不得开火。
    CHECK(!fc.allow_live_fire());
    CHECK(!fc.safe_tracking());
    auto aim = aim_ok(5);
    FireStatus st;
    auto cmd = fc.apply(raw_aim(true), aim, state_of(), Clock::now(), &st);
    CHECK(!cmd.fire);
    CHECK(st.reason == FireReason::LiveFireNotArmed);
    CHECK_AIM_FLAGS(cmd, kFlagsAimConverging);
    CHECK(st.keep_friction);

    // 显式武装后才允许 AUTO_FIRE。
    fc.set_allow_live_fire(true);
    CHECK(fc.allow_live_fire());
    cmd = fc.apply(raw_aim(true), aim, state_of(), Clock::now(), &st);
    CHECK(cmd.fire);
    CHECK(st.reason == FireReason::Holding || st.reason == FireReason::Firing);
    CHECK_AIM_FLAGS(cmd, kFlagsAutoFire);

    // 撤防后立即停火。
    fc.set_allow_live_fire(false);
    cmd = fc.apply(raw_aim(true), aim, state_of(), Clock::now(), &st);
    CHECK(!cmd.fire);
    CHECK(st.reason == FireReason::LiveFireNotArmed);
  }

  {
    FireController fc(write_config("safe_tracking", seasky_config()));
    fc.set_allow_live_fire(true);
    fc.set_safe_tracking(true);
    CHECK(fc.safe_tracking());
    CHECK(!fc.keep_friction());

    auto aim = aim_ok(5);
    FireStatus st;
    // 即使 Aimer 请求开火，安全跟踪也强制 NO_FIRE + CONVERGING（云台仍跟踪）。
    auto cmd = fc.apply(raw_aim(true), aim, state_of(), Clock::now(), &st);
    CHECK(cmd.control);
    CHECK(!cmd.fire);
    CHECK(cmd.safe_no_fire);
    CHECK(!cmd.keep_friction);
    CHECK(!st.fire);
    CHECK(st.safe_tracking);
    CHECK(st.reason == FireReason::SafeTracking);
    CHECK_AIM_FLAGS(cmd, kFlagsSafeTracking);
    // 安全跟踪下 idle() 也不保摩擦轮。
    cmd = fc.idle(state_of(io::GimbalMode::SMALL_BUFF), &st);
    CHECK(!cmd.keep_friction);
    CHECK_AIM_FLAGS(cmd, kFlagsNoFireNoTarget);
  }
}

// 距离自适应容差上限：FireController 的固定 release/abort 不得比 Aimer 容差更宽松。
void test_tolerance_cap_from_aimer()
{
  FireController fc(write_config("tol_cap_abort", seasky_config()));
  fc.set_allow_live_fire(true);
  FireStatus st;
  const auto t0 = Clock::now();
  auto aim = aim_ok(5);
  aim.tolerance_rad = tools::deg2rad(0.8);
  auto cmd = fc.apply(raw_aim(true), aim, state_of(), t0, &st);
  CHECK(cmd.fire);
  CHECK_NEAR(st.release_tolerance_deg, 1.0, 1e-6);  // min(4, 1.25*0.8)
  CHECK_NEAR(st.abort_tolerance_deg, 1.6, 1e-6);    // min(8, 2.0*0.8)

  // 保持期内：1.4° <= 1.6° 仍可开火；1.8° > 1.6° 立即停火。
  aim = aim_ok(5);
  aim.tolerance_rad = tools::deg2rad(0.8);
  set_errors_deg(aim, 1.4, 0.0);
  cmd = fc.apply(raw_aim(false), aim, state_of(), ms_after(t0, 50.0), &st);
  CHECK(cmd.fire);
  aim = aim_ok(5);
  aim.tolerance_rad = tools::deg2rad(0.8);
  set_errors_deg(aim, 1.8, 0.0);
  cmd = fc.apply(raw_aim(false), aim, state_of(), ms_after(t0, 60.0), &st);
  CHECK(!cmd.fire);
  CHECK(st.reason == FireReason::YawErrorTooLarge);

  // 最短保持后：1.1° > 1.0° 停火；0.9° <= 1.0° 继续。
  FireController fc2(write_config("tol_cap_release", seasky_config()));
  fc2.set_allow_live_fire(true);
  aim = aim_ok(5);
  aim.tolerance_rad = tools::deg2rad(0.8);
  cmd = fc2.apply(raw_aim(true), aim, state_of(), t0, &st);
  CHECK(cmd.fire);
  aim = aim_ok(5);
  aim.tolerance_rad = tools::deg2rad(0.8);
  set_errors_deg(aim, 0.0, 1.1);
  cmd = fc2.apply(raw_aim(false), aim, state_of(), ms_after(t0, 260.0), &st);
  CHECK(!cmd.fire);
  CHECK(st.reason == FireReason::PitchErrorTooLarge);

  FireController fc3(write_config("tol_cap_release_ok", seasky_config()));
  fc3.set_allow_live_fire(true);
  aim = aim_ok(5);
  aim.tolerance_rad = tools::deg2rad(0.8);
  cmd = fc3.apply(raw_aim(true), aim, state_of(), t0, &st);
  CHECK(cmd.fire);
  aim = aim_ok(5);
  aim.tolerance_rad = tools::deg2rad(0.8);
  set_errors_deg(aim, 0.0, 0.9);
  cmd = fc3.apply(raw_aim(false), aim, state_of(), ms_after(t0, 260.0), &st);
  CHECK(cmd.fire);
  CHECK(st.reason == FireReason::Firing);
}

// FireController 输出与 io::wdu::encode_aim 的 0x0000/0x0002/0x0006/0x0009 一致性。
void test_encode_aim_consistency()
{
  FireController fc(write_config("encode", seasky_config()));
  fc.set_allow_live_fire(true);  // 测试显式武装；默认闭锁另测
  FireStatus st;
  const auto state = state_of();
  const auto t0 = Clock::now();

  // 0x0000：IDLE 空闲，不控制也不保活。
  auto cmd = fc.idle(state_of(io::GimbalMode::IDLE), &st);
  CHECK_AIM_FLAGS(cmd, kFlagsNoFireNoTarget);

  // 0x0002：buff 保活，以及 AUTO_AIM 接管但无目标。
  cmd = fc.idle(state_of(io::GimbalMode::SMALL_BUFF), &st);
  CHECK_AIM_FLAGS(cmd, kFlagsKeepFriction);
  AimDebug aim;
  aim.auto_fire = true;
  aim.status = AimStatus::NoTarget;
  cmd = fc.apply(io::Command{}, aim, state, t0, &st);
  CHECK_AIM_FLAGS(cmd, kFlagsKeepFriction);

  // 0x0006：有目标、在控制云台，但本帧未请求开火。
  aim = aim_ok(5);
  cmd = fc.apply(raw_aim(false), aim, state, ms_after(t0, 10.0), &st);
  CHECK(cmd.control);
  CHECK(!cmd.fire);
  CHECK_AIM_FLAGS(cmd, kFlagsAimConverging);

  // 0x0009：进入容差并开火。
  aim = aim_ok(5);
  cmd = fc.apply(raw_aim(true), aim, state, ms_after(t0, 20.0), &st);
  CHECK(cmd.control);
  CHECK(cmd.fire);
  CHECK_AIM_FLAGS(cmd, kFlagsAutoFire);

  // 保持期内 Aimer 退出容差（raw.fire=false）但误差 3.5° <= abort 8°：仍为 0x0009。
  aim = aim_ok(5);
  set_not_in_tolerance(aim, 3.5, 0.0);
  cmd = fc.apply(raw_aim(false), aim, state, ms_after(t0, 100.0), &st);
  CHECK_AIM_FLAGS(cmd, kFlagsAutoFire);

  // temp_lost：停火但继续控制云台 -> 0x0006（既不是 0x0009 也不是 0x0002）。
  aim = aim_ok(5);
  set_temp_lost(aim);
  cmd = fc.apply(raw_aim(false), aim, state, ms_after(t0, 120.0), &st);
  CHECK_AIM_FLAGS(cmd, kFlagsAimConverging);

  // 完全丢失 -> 0x0002。
  aim = AimDebug{};
  aim.auto_fire = true;
  aim.status = AimStatus::NoTarget;
  cmd = fc.apply(io::Command{}, aim, state, ms_after(t0, 130.0), &st);
  CHECK_AIM_FLAGS(cmd, kFlagsKeepFriction);

  // keep_friction=false 时，无目标退回 0x0000 NO_FIRE/NO_TARGET。
  {
    FireController fc_no_keep(write_config("encode_no_keep", seasky_config(true, true, false)));
  fc.set_allow_live_fire(true);  // 测试显式武装；默认闭锁另测
    AimDebug no_target;
    no_target.auto_fire = true;
    no_target.status = AimStatus::NoTarget;
    auto cmd2 = fc_no_keep.apply(io::Command{}, no_target, state, t0, &st);
    CHECK(!cmd2.control);
    CHECK(!cmd2.fire);
    CHECK(!cmd2.keep_friction);
    CHECK_AIM_FLAGS(cmd2, kFlagsNoFireNoTarget);
  }
}

}  // namespace

int main()
{
  tools::logger()->set_level(tools::LogLevel::warn);

  std::printf("=== fire_controller_test ===\n");
  test_defaults_and_idle();
  test_keep_friction_and_enabled_config();
  test_sp_pass_through();
  test_auto_fire_disabled();
  test_no_target_and_gates();
  test_start_min_on_and_release_hysteresis();
  test_abort_during_hold();
  test_temp_lost_and_target_switch();
  test_custom_config_and_min_on_zero();
  test_live_fire_interlock_and_safe_tracking();
  test_tolerance_cap_from_aimer();
  test_encode_aim_consistency();

  for (const auto & path : g_temp_configs) std::remove(path.c_str());

  if (failures == 0) {
    std::printf("=== fire_controller_test PASS ===\n");
    return 0;
  }
  std::printf("=== fire_controller_test FAIL: %d checks failed ===\n", failures);
  return 1;
}
