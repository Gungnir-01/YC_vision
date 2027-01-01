#include "io/wdu_sentry_protocol.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <utility>

#include "tools/crc.hpp"

namespace io::wdu
{
namespace
{
constexpr double kRadToDeg = 57.2957795130823208768;
constexpr double kHalfPi = 1.57079632679489661923;

tools::Quaterniond quat_about_x(double angle_rad)
{
  return tools::Quaterniond(
    std::cos(angle_rad * 0.5), std::sin(angle_rad * 0.5), 0.0, 0.0);
}

tools::Quaterniond quat_about_y(double angle_rad)
{
  return tools::Quaterniond(
    std::cos(angle_rad * 0.5), 0.0, std::sin(angle_rad * 0.5), 0.0);
}

tools::Quaterniond quat_about_z(double angle_rad)
{
  return tools::Quaterniond(
    std::cos(angle_rad * 0.5), 0.0, 0.0, std::sin(angle_rad * 0.5));
}

void put_u16_le(std::uint8_t * dst, std::uint16_t value)
{
  dst[0] = static_cast<std::uint8_t>(value & 0xFFu);
  dst[1] = static_cast<std::uint8_t>((value >> 8) & 0xFFu);
}

std::uint16_t get_u16_le(const std::uint8_t * src)
{
  return static_cast<std::uint16_t>(
    static_cast<std::uint16_t>(src[0]) | (static_cast<std::uint16_t>(src[1]) << 8));
}

void put_u32_le(std::uint8_t * dst, std::uint32_t value)
{
  dst[0] = static_cast<std::uint8_t>(value & 0xFFu);
  dst[1] = static_cast<std::uint8_t>((value >> 8) & 0xFFu);
  dst[2] = static_cast<std::uint8_t>((value >> 16) & 0xFFu);
  dst[3] = static_cast<std::uint8_t>((value >> 24) & 0xFFu);
}

std::uint32_t get_u32_le(const std::uint8_t * src)
{
  return static_cast<std::uint32_t>(src[0]) |
         (static_cast<std::uint32_t>(src[1]) << 8) |
         (static_cast<std::uint32_t>(src[2]) << 16) |
         (static_cast<std::uint32_t>(src[3]) << 24);
}

void put_float_le(std::uint8_t * dst, float value)
{
  std::uint32_t bits = 0;
  std::memcpy(&bits, &value, sizeof(bits));
  put_u32_le(dst, bits);
}

float get_float_le(const std::uint8_t * src)
{
  const std::uint32_t bits = get_u32_le(src);
  float value = 0.0f;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

GimbalMode mode_from_flags(std::uint16_t flags)
{
  const bool ros_ctrl_active = ((flags >> 4) & 0x01u) != 0;
  if (!ros_ctrl_active) return GimbalMode::IDLE;

  switch ((flags >> 2) & 0x03u) {
    case kWorkModeAim:
      return GimbalMode::AUTO_AIM;
    case kWorkModeSmallBuff:
      return GimbalMode::SMALL_BUFF;
    case kWorkModeBigBuff:
      return GimbalMode::BIG_BUFF;
    default:
      return GimbalMode::IDLE;
  }
}
}  // namespace

std::vector<std::uint8_t> encode_frame(
  std::uint16_t cmd_id, std::uint16_t flags, const std::vector<float> & floats)
{
  if (floats.size() > kMaxFloats) {
    throw std::invalid_argument("[wdu] too many floats in one frame");
  }

  const std::size_t data_length = 2 + floats.size() * sizeof(float);
  const std::size_t total = 8 + data_length;
  std::vector<std::uint8_t> frame(total, 0);

  frame[0] = kSof;
  put_u16_le(frame.data() + 1, static_cast<std::uint16_t>(data_length));
  frame[3] = tools::get_crc8(frame.data(), 3);

  put_u16_le(frame.data() + 4, cmd_id);
  put_u16_le(frame.data() + 6, flags);
  for (std::size_t i = 0; i < floats.size(); ++i) {
    put_float_le(frame.data() + 8 + i * sizeof(float), floats[i]);
  }

  const std::uint16_t crc =
    tools::get_crc16_modbus(frame.data(), static_cast<std::uint32_t>(total - 2));
  put_u16_le(frame.data() + total - 2, crc);
  return frame;
}

std::uint16_t aim_flags(const Command & command)
{
  const bool control =
    command.control && std::isfinite(command.yaw) && std::isfinite(command.pitch);

  std::uint16_t fire_mode = kFireNoFire;
  std::uint16_t target_state = kTargetNoTarget;
  if (control) {
    if (command.fire) {
      fire_mode = kFireAutoFire;
      target_state = kTargetReadyToFire;
    } else if (command.safe_no_fire) {
      // 安全跟踪：云台照常接收目标角（target_state=CONVERGING），但火控明确置
      // NO_FIRE（下位机摩擦轮 OFF、拨弹停），不依赖 AUTO_AIM 的“只保摩擦轮”语义。
      fire_mode = kFireNoFire;
      target_state = kTargetConverging;
    } else {
      fire_mode = kFireAutoAim;
      target_state = kTargetConverging;
    }
  } else if (command.keep_friction && !command.safe_no_fire) {
    // WDU 下位机只有 AUTO_AIM/AUTO_FIRE 才保持摩擦轮；无有效瞄准时用
    // AUTO_AIM + NO_TARGET 保摩擦轮，同时让下位机冻结云台目标角。
    fire_mode = kFireAutoAim;
    target_state = kTargetNoTarget;
  }

  // target_type = 0（当前 Command 不携带目标类型）。
  return static_cast<std::uint16_t>((fire_mode & 0x03u) | ((target_state & 0x03u) << 2));
}

std::vector<std::uint8_t> encode_aim(const Command & command)
{
  const bool control =
    command.control && std::isfinite(command.yaw) && std::isfinite(command.pitch);
  const std::uint16_t flags = aim_flags(command);

  const float pitch_deg =
    control ? static_cast<float>(command.pitch * kRadToDeg) : 0.0f;
  const float yaw_deg = control ? static_cast<float>(command.yaw * kRadToDeg) : 0.0f;

  // 下位机解析顺序：rx_floats[0] = pitch, rx_floats[1] = yaw。
  return encode_frame(kCmdAim, flags, {pitch_deg, yaw_deg});
}

void Decoder::feed(const std::uint8_t * data, std::size_t size)
{
  if (data == nullptr || size == 0) return;
  buffer_.insert(buffer_.end(), data, data + size);
}

bool Decoder::next(Frame & frame)
{
  while (true) {
    if (buffer_.empty()) return false;

    const auto sof = std::find(buffer_.begin(), buffer_.end(), kSof);
    if (sof == buffer_.end()) {
      buffer_.clear();
      return false;
    }
    if (sof != buffer_.begin()) buffer_.erase(buffer_.begin(), sof);

    if (buffer_.size() < 4) return false;

    const std::uint16_t data_length = get_u16_le(buffer_.data() + 1);
    const bool valid_length =
      data_length >= 2 && data_length <= kMaxDataLength &&
      ((data_length - 2) % sizeof(float)) == 0;
    if (!valid_length || tools::get_crc8(buffer_.data(), 3) != buffer_[3]) {
      // 误同步到数据里的 0xA5：丢掉当前首字节，继续寻找下一个帧头。
      buffer_.erase(buffer_.begin());
      continue;
    }

    const std::size_t total = 8 + static_cast<std::size_t>(data_length);
    if (buffer_.size() < total) return false;

    const std::uint16_t expected_crc = get_u16_le(buffer_.data() + total - 2);
    if (tools::get_crc16_modbus(buffer_.data(), static_cast<std::uint32_t>(total - 2)) !=
        expected_crc) {
      buffer_.erase(buffer_.begin());
      continue;
    }

    Frame decoded;
    decoded.cmd_id = get_u16_le(buffer_.data() + 4);
    decoded.flags = get_u16_le(buffer_.data() + 6);
    const std::size_t float_count = (data_length - 2) / sizeof(float);
    decoded.floats.resize(float_count);
    for (std::size_t i = 0; i < float_count; ++i) {
      decoded.floats[i] = get_float_le(buffer_.data() + 8 + i * sizeof(float));
    }

    buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(total));
    frame = std::move(decoded);
    return true;
  }
}

void Decoder::clear() { buffer_.clear(); }

std::size_t Decoder::buffered() const { return buffer_.size(); }

bool decode_status(const Frame & frame, GimbalState & state)
{
  if (frame.cmd_id != kCmdStatus || frame.floats.size() < 6) return false;

  state.mode = mode_from_flags(frame.flags);
  const std::uint16_t bullet_speed = static_cast<std::uint16_t>((frame.flags >> 8) & 0xFFu);
  if (bullet_speed > 0) state.bullet_speed = static_cast<double>(bullet_speed);
  return true;
}

bool decode_attitude(const Frame & frame, tools::Quaterniond & q_gimbal2world)
{
  if (frame.cmd_id != kCmdStatus || frame.floats.size() < 6) return false;

  // 下位机字段顺序：yaw、pitch(绕 C 板 X)、roll(绕 C 板 Y)，单位度。
  // 注意下位机代码里这两个轴名是在 C 板 RFU 坐标系下的含义：
  //   q_C = Rz(yaw) * Ry(roll) * Rx(pitch)
  const double yaw = tools::deg2rad(static_cast<double>(frame.floats[0]));
  const double pitch = tools::deg2rad(static_cast<double>(frame.floats[1]));
  const double roll = tools::deg2rad(static_cast<double>(frame.floats[2]));

  const tools::Quaterniond q_c =
    (quat_about_z(yaw) * quat_about_y(roll) * quat_about_x(pitch)).normalized();

  // C 板 RFU -> 云台/ROS REP-103 的 q_ros = Rz(-90°) * q_C * Rz(+90°)。
  const tools::Quaterniond q_ros =
    (quat_about_z(-kHalfPi) * q_c * quat_about_z(kHalfPi)).normalized();

  q_gimbal2world = q_ros;
  return true;
}
}  // namespace io::wdu
