// io/command.hpp — 视觉与下位机之间的命令/状态定义（不依赖串口实现）
#ifndef IO__COMMAND_HPP
#define IO__COMMAND_HPP

#include <cstdint>

namespace io
{
enum class GimbalMode
{
  IDLE = 0,       // 空闲，下位机手动
  AUTO_AIM = 1,   // 自瞄
  SMALL_BUFF = 2, // 小能量机关（预留）
  BIG_BUFF = 3    // 大能量机关（预留）
};

struct GimbalState
{
  GimbalMode mode = GimbalMode::IDLE;
  double yaw = 0.0;          // rad, 左正
  double pitch = 0.0;        // rad, 下正
  double yaw_vel = 0.0;      // rad/s
  double pitch_vel = 0.0;    // rad/s
  double bullet_speed = 25.0; // m/s
  std::uint16_t bullet_count = 0;
};

// control=false 时下位机切手动；fire 只在 control=true 时有意义
struct Command
{
  bool control = false;
  bool fire = false;
  // 仅 WDU Seasky 使用：control=false 时仍请求下位机保持摩擦轮旋转
  // （编码为 AUTO_AIM + NO_TARGET，即“保活不算瞄准”）。SP 协议忽略该字段。
  bool keep_friction = false;
  // 仅 WDU Seasky 使用：安全跟踪模式。control=true 时仍下发 yaw/pitch 让云台跟踪，
  // 但 fire_mode 强制 NO_FIRE（下位机摩擦轮 OFF、拨弹停），target_state=CONVERGING。
  // 用于无弹/无开火 bench，杜绝 AUTO_AIM/AUTO_FIRE 路径；SP 协议忽略。
  bool safe_no_fire = false;
  double yaw = 0.0;    // rad，含义由 gimbal.angle_mode 决定（absolute/relative）
  double pitch = 0.0;  // rad，下正
};
}  // namespace io

#endif  // IO__COMMAND_HPP
