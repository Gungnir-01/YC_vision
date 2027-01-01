// tasks/auto_aim/fire_controller.hpp — WDU 哨兵开火门控与摩擦轮保活策略
//
// Aimer 只做“瞄准 + 单帧开火请求”；本控制器把请求变成适合下位机拨弹机构的
// 电平命令：
//   - 接管期间（AUTO_AIM/SMALL_BUFF/BIG_BUFF）始终保留 keep_friction，发送
//     AUTO_AIM 保摩擦轮（无目标也不发 NO_FIRE）；
//   - 仅在目标本帧有效、弹道可解、进入容差时启动 AUTO_FIRE；
//   - 启动后至少保持 min_on_ms（默认 250 ms，覆盖下位机 10 发/s 拨弹与启动余量）；
//     保持期内允许角误差 <= abort_tolerance_deg，之后按 release_tolerance_deg 迟滞；
//   - temp_lost / 不可解 / 丢控制 / 切目标 / 退出 AUTO_AIM 立即硬停，不跨越；
//   - SP 协议或 fire_controller.enabled=false 时原样透传，不改变步兵行为。
//
// 下位机无弹量/热量/发数/摩擦轮就绪反馈，本控制器仅开环控制；HUD 需分开展示
// “上行决策 / TX 帧 / 下位机按协议预期动作”。
#ifndef AUTO_AIM__FIRE_CONTROLLER_HPP
#define AUTO_AIM__FIRE_CONTROLLER_HPP

#include <chrono>
#include <string>

#include "io/command.hpp"
#include "tasks/auto_aim/aim_debug.hpp"

namespace auto_aim
{
enum class FireReason
{
  Firing,
  Holding,
  AutoFireDisabled,
  LiveFireNotArmed,
  SafeTracking,
  TxDisabled,  // 预览发送标志不存在/被撤防：决策仅供参考，未发任何 0x0001
  NoTarget,
  TargetNotInitialized,
  TargetNotUpdated,
  UnsolvableTrajectory,
  NotAutoAim,
  NotAiming,
  YawErrorTooLarge,
  PitchErrorTooLarge,
  TargetSwitched,
  LegacyPassThrough,
  Idle
};

const char * fire_reason_name(FireReason reason);

struct FireContext
{
  bool auto_aim_mode = false;
  int track_id = -1;
};

struct FireStatus
{
  bool fire = false;              // 最终是否发送 AUTO_FIRE
  bool eligible = false;          // 本帧是否满足启动/保持的硬门
  bool hold_active = false;       // 处于 min_on_ms 最短保持窗口
  bool keep_friction = false;     // 是否请求 AUTO_AIM 保摩擦轮
  bool auto_fire = false;         // 配置中的总开关
  bool live_fire_armed = false;   // 是否显式 --allow-fire（默认 false，AUTO_FIRE 永不发送）
  bool safe_tracking = false;     // --tracking-only：仅 NO_FIRE 安全跟踪，摩擦轮/拨弹停
  FireReason reason = FireReason::Idle;
  double held_ms = 0.0;
  double aligned_ms = 0.0;
  double yaw_error_deg = 0.0;
  double pitch_error_deg = 0.0;
  double release_tolerance_deg = 4.0;
  double abort_tolerance_deg = 8.0;
  int track_id = -1;
};

class FireController
{
public:
  explicit FireController(const std::string & config_path);

  // 非 AUTO_AIM 状态使用：IDLE 发 NO_FIRE；buff 模式（若 keep_friction）发 AUTO_AIM 保活。
  io::Command idle(const io::GimbalState & state, FireStatus * status = nullptr) const;

  // AUTO_AIM 路径：输入 Aimer 原始命令与 AimDebug，输出最终 Command。
  io::Command apply(
    const io::Command & raw, const AimDebug & aim, const io::GimbalState & state,
    std::chrono::steady_clock::time_point now, FireStatus * status = nullptr);

  bool seasky() const { return seasky_; }
  bool enabled() const { return enabled_; }
  bool keep_friction() const { return enabled_ && seasky_ && keep_friction_ && !safe_tracking_; }
  bool allow_live_fire() const { return allow_live_fire_; }
  bool safe_tracking() const { return safe_tracking_; }

  // 安全闸：默认不允许 AUTO_FIRE；必须显式 --allow-fire 且配置 auto_fire=true 才可开火。
  // safe_tracking=true 时即使 --allow-fire 也强制 NO_FIRE（云台仍跟踪）。
  void set_allow_live_fire(bool allow);
  void set_safe_tracking(bool safe);

  void reset();

private:
  void fill_status_base(
    FireStatus & status, const io::Command & command, const io::GimbalState & state,
    bool auto_fire, int track_id) const;

  bool seasky_ = false;
  bool enabled_ = true;
  bool auto_fire_ = true;
  bool allow_live_fire_ = false;  // 默认闭锁：没有显式 --allow-fire 绝不发 AUTO_FIRE
  bool safe_tracking_ = false;    // 安全跟踪：仅 NO_FIRE，云台仍跟踪
  bool keep_friction_ = true;
  double min_on_ms_ = 250.0;
  double release_tolerance_deg_ = 4.0;
  double abort_tolerance_deg_ = 8.0;

  bool firing_ = false;
  std::chrono::steady_clock::time_point fire_start_{};
  std::chrono::steady_clock::time_point aligned_start_{};
  bool aligned_ = false;
  int track_id_ = -1;
};
}  // namespace auto_aim

#endif  // AUTO_AIM__FIRE_CONTROLLER_HPP
