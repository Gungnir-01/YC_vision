// io/gimbal.hpp — 下位机云台串口协议（SP / WDU Seasky）与 Mock
#ifndef IO__GIMBAL_HPP
#define IO__GIMBAL_HPP

#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <thread>

#include "io/command.hpp"
#include "io/serial.hpp"
#include "io/wdu_sentry_protocol.hpp"
#include "tools/math_tools.hpp"

namespace io
{
// 与同济 sp_vision_25 对齐的收发结构，改协议时务必同步修改 README 和电控。
#pragma pack(push, 1)

// 下位机 -> 视觉。与同济 sp_vision_25 的 SP 协议保持字段兼容；
// 小端、packed、CRC16 覆盖除 crc16 外的全部字节。
// mode：0 空闲 / 1 自瞄 / 2 小符 / 3 大符。
struct GimbalToVision
{
  std::uint8_t head[2] = {'S', 'P'};
  std::uint8_t mode = 0;  // 0 空闲, 1 自瞄, 2 小符, 3 大符
  float q[4] = {1.0f, 0.0f, 0.0f, 0.0f};  // wxyz, body -> world
  float yaw = 0.0f;
  float yaw_vel = 0.0f;
  float pitch = 0.0f;
  float pitch_vel = 0.0f;
  float bullet_speed = 25.0f;
  std::uint16_t bullet_count = 0;
  std::uint16_t crc16 = 0;
};

// 视觉 -> 下位机。mode 0=不控制（下位机手动），1=控制云台，2=控制云台并开火。
// yaw/pitch 的绝对/相对含义由 configs/gimbal.angle_mode 决定，见 README。
struct VisionToGimbal
{
  std::uint8_t head[2] = {'S', 'P'};
  std::uint8_t mode = 0;
  float yaw = 0.0f;
  float yaw_vel = 0.0f;
  float yaw_acc = 0.0f;
  float pitch = 0.0f;
  float pitch_vel = 0.0f;
  float pitch_acc = 0.0f;
  std::uint16_t crc16 = 0;
};

#pragma pack(pop)

static_assert(sizeof(GimbalToVision) <= 64, "GimbalToVision too large");
static_assert(sizeof(VisionToGimbal) <= 64, "VisionToGimbal too large");

class Gimbal
{
public:
  explicit Gimbal(const std::string & config_path);
  ~Gimbal();

  Gimbal(const Gimbal &) = delete;
  Gimbal & operator=(const Gimbal &) = delete;

  GimbalState state() const;

  // Seasky 下位机 0x0002 的 C 板 IMU 姿态，已转换为上位机云台系
  // （ROS REP-103：x 前、y 左、z 上）的 body(gimbal) -> world 四元数。
  // 使用接收时间戳做 slerp 插值；Mock 模式下固定返回单位阵。
  tools::Quaterniond quaternion_at(std::chrono::steady_clock::time_point timestamp) const;

  // 当前协议/模式是否能提供上述姿态（Mock 或 Seasky 协议）。
  bool supports_attitude() const;

  // yaw/pitch 的坐标系与符号约定见 README/command.hpp。
  // Seasky 下位机按相对增量消费 yaw/pitch（度），因此 gimbal.angle_mode 必须是 relative。
  void send(const Command & command);

  // Seasky 链路保活：主循环超过 heartbeat_after_ms 未发 0x0001 时，后台发送
  // AUTO_AIM + NO_TARGET（停拨弹、保摩擦轮、保链路）。只读预览/未接管时应关闭。
  // 仅在 protocol=seasky 且非 mock 时实际生效；SP/mock 为 no-op。
  void set_heartbeat_enabled(bool enabled);
  bool heartbeat_enabled() const { return heartbeat_enabled_.load(); }
  bool heartbeat_active() const { return heartbeat_active_.load(); }

private:
  enum class Protocol
  {
    SP,
    Seasky
  };

  struct AttitudeSample
  {
    tools::Quaterniond q;
    std::chrono::steady_clock::time_point timestamp;
  };

  void read_thread();
  void heartbeat_thread();
  void read_thread_sp();
  void read_thread_seasky();
  void push_attitude(
    const tools::Quaterniond & q, std::chrono::steady_clock::time_point timestamp);

  Serial serial_;
  std::thread thread_;
  std::thread heartbeat_thread_;
  std::atomic<bool> quit_{false};

  mutable std::mutex mutex_;
  GimbalState state_;
  Command last_command_;
  GimbalToVision rx_{};

  mutable std::mutex attitude_mutex_;
  std::deque<AttitudeSample> attitude_samples_;
  mutable bool attitude_warned_ = false;

  Protocol protocol_ = Protocol::SP;
  int link_timeout_ms_ = 500;
  wdu::Decoder wdu_decoder_;

  bool mock_ = false;
  unsigned long long send_count_ = 0;

  // ---- Seasky 链路保活 ----
  std::mutex write_mutex_;
  int heartbeat_after_ms_ = 60;
  int heartbeat_interval_ms_ = 40;
  std::atomic<bool> heartbeat_enabled_{false};
  std::atomic<bool> heartbeat_active_{false};
  std::chrono::steady_clock::time_point last_send_time_{};
};
}  // namespace io

#endif  // IO__GIMBAL_HPP
