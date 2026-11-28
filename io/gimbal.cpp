#include "io/gimbal.hpp"

#include <chrono>
#include <stdexcept>

#include "tools/crc.hpp"
#include "tools/logger.hpp"
#include "tools/yaml.hpp"

namespace io
{
Gimbal::Gimbal(const std::string & config_path)
{
  const auto yaml = tools::load(config_path);
  const auto gimbal = yaml["gimbal"];

  mock_ = tools::read<bool>(gimbal, "mock", true);
  const double mock_bullet_speed = tools::read<double>(gimbal, "mock_bullet_speed", 25.0);

  state_.mode = GimbalMode::IDLE;
  state_.bullet_speed = mock_bullet_speed;

  if (mock_) {
    state_.mode = GimbalMode::AUTO_AIM;
    tools::logger()->info(
      "[Gimbal] mock mode, state fixed at yaw=0, pitch=0, bullet_speed={:.1f} m/s",
      mock_bullet_speed);
    return;
  }

  const std::string port = tools::read<std::string>(gimbal, "port", "/dev/ttyUSB0");
  const int baud = tools::read<int>(gimbal, "baud", 921600);
  try {
    serial_.open(port, baud);
  } catch (const std::exception & e) {
    throw std::runtime_error(std::string("[Gimbal] serial open failed: ") + e.what());
  }

  thread_ = std::thread(&Gimbal::read_thread, this);
  tools::logger()->info("[Gimbal] serial {} opened at {} baud", port, baud);
}

Gimbal::~Gimbal()
{
  quit_ = true;
  if (thread_.joinable()) thread_.join();
  serial_.close();
}

GimbalState Gimbal::state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

void Gimbal::send(const Command & command)
{
  // mode 语义（和电控对齐）：
  //   0 = 不控制，下位机手动
  //   1 = 控制云台但不允许开火
  //   2 = 控制云台并允许开火
  // control=false 时即使 fire=true 也只发 mode=0，避免误开火。
  VisionToGimbal tx{};
  tx.mode = command.control ? (command.fire ? 2 : 1) : 0;
  tx.yaw = static_cast<float>(command.yaw);
  tx.pitch = static_cast<float>(command.pitch);
  // CRC16 覆盖除末尾 crc16 外的所有字节；下位机必须用同一算法校验。
  // 结构体是 packed/little-endian；换平台/换协议时先确认字节序。
  tx.crc16 = tools::get_crc16(
    reinterpret_cast<const std::uint8_t *>(&tx), sizeof(tx) - sizeof(tx.crc16));

  {
    std::lock_guard<std::mutex> lock(mutex_);
    last_command_ = command;
    ++send_count_;
  }

  const bool write_ok =
    mock_ ? true : serial_.write(reinterpret_cast<const std::uint8_t *>(&tx), sizeof(tx));

  if (!write_ok) tools::logger()->warn("[Gimbal] failed to write serial frame");
}

void Gimbal::read_thread()
{
  tools::logger()->info("[Gimbal] read thread started");

  std::uint8_t header[2] = {0, 0};
  int timeouts = 0;

  while (!quit_) {
    if (!serial_.read_exact(header, sizeof(header), 200)) {
      ++timeouts;
      if (timeouts % 500 == 0) {
        tools::logger()->warn("[Gimbal] no serial data ({} timeouts)", timeouts);
      }
      continue;
    }

    // 帧头 'S','P'。如果先读到无关字节，丢掉继续找帧头；
    // CRC 失败也继续下一帧，避免一次干扰导致线程退出。
    if (header[0] != 'S' || header[1] != 'P') continue;

    std::uint8_t * buffer = reinterpret_cast<std::uint8_t *>(&rx_);
    buffer[0] = header[0];
    buffer[1] = header[1];

    if (!serial_.read_exact(buffer + 2, sizeof(rx_) - 2, 200)) {
      ++timeouts;
      continue;
    }

    if (!tools::check_crc16(buffer, sizeof(rx_))) {
      tools::logger()->debug("[Gimbal] CRC16 check failed");
      continue;
    }

    GimbalState next;
    next.yaw = rx_.yaw;
    next.yaw_vel = rx_.yaw_vel;
    next.pitch = rx_.pitch;
    next.pitch_vel = rx_.pitch_vel;
    next.bullet_speed = rx_.bullet_speed > 1.0f ? rx_.bullet_speed : 25.0;
    next.bullet_count = rx_.bullet_count;
    switch (rx_.mode) {
      case 0:
        next.mode = GimbalMode::IDLE;
        break;
      case 1:
        next.mode = GimbalMode::AUTO_AIM;
        break;
      case 2:
        next.mode = GimbalMode::SMALL_BUFF;
        break;
      case 3:
        next.mode = GimbalMode::BIG_BUFF;
        break;
      default:
        next.mode = GimbalMode::IDLE;
        break;
    }

    timeouts = 0;
    std::lock_guard<std::mutex> lock(mutex_);
    state_ = next;
  }

  tools::logger()->info("[Gimbal] read thread stopped");
}
}  // namespace io
