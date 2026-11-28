// io/gimbal.hpp — 下位机云台串口协议（SP）与 Mock
#ifndef IO__GIMBAL_HPP
#define IO__GIMBAL_HPP

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

#include "io/command.hpp"
#include "io/serial.hpp"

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

  // yaw/pitch 的坐标系与符号约定见 README/command.hpp
  void send(const Command & command);

private:
  void read_thread();

  Serial serial_;
  std::thread thread_;
  std::atomic<bool> quit_{false};

  mutable std::mutex mutex_;
  GimbalState state_;
  Command last_command_;
  GimbalToVision rx_{};

  bool mock_ = false;
  unsigned long long send_count_ = 0;
};
}  // namespace io

#endif  // IO__GIMBAL_HPP
