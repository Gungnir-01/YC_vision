#include "io/imu.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <cstring>
#include <mutex>
#include <stdexcept>
#include <thread>

#include "io/gimbal.hpp"
#include "io/serial.hpp"
#include "tools/crc.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

namespace io
{
namespace
{
class MockImu : public ImuBase
{
public:
  explicit MockImu(double yaw_speed) : yaw_speed_(yaw_speed), start_(std::chrono::steady_clock::now())
  {
  }

  tools::Quaterniond imu_at(std::chrono::steady_clock::time_point timestamp) override
  {
    if (std::abs(yaw_speed_) < 1e-9) return tools::Quaterniond{};

    const double angle = yaw_speed_ * tools::delta_time(timestamp, start_);
    return tools::Quaterniond(std::cos(angle * 0.5), 0.0, 0.0, std::sin(angle * 0.5));
  }

private:
  double yaw_speed_ = 0.0;
  std::chrono::steady_clock::time_point start_;
};

class GimbalImu : public ImuBase
{
public:
  explicit GimbalImu(Gimbal & gimbal) : gimbal_(gimbal) {}

  tools::Quaterniond imu_at(std::chrono::steady_clock::time_point timestamp) override
  {
    return gimbal_.quaternion_at(timestamp);
  }

private:
  Gimbal & gimbal_;
};

#pragma pack(push, 1)
struct IMU_Receive_Frame
{
  std::uint8_t FrameHeader1;
  std::uint8_t flag1;
  std::uint8_t slave_id1;
  std::uint8_t reg_acc;
  std::uint32_t accx_u32;
  std::uint32_t accy_u32;
  std::uint32_t accz_u32;
  std::uint16_t crc1;
  std::uint8_t FrameEnd1;

  std::uint8_t FrameHeader2;
  std::uint8_t flag2;
  std::uint8_t slave_id2;
  std::uint8_t reg_gyro;
  std::uint32_t gyrox_u32;
  std::uint32_t gyroy_u32;
  std::uint32_t gyroz_u32;
  std::uint16_t crc2;
  std::uint8_t FrameEnd2;

  std::uint8_t FrameHeader3;
  std::uint8_t flag3;
  std::uint8_t slave_id3;
  std::uint8_t reg_euler;  // roll-pitch-yaw
  std::uint32_t roll_u32;
  std::uint32_t pitch_u32;
  std::uint32_t yaw_u32;
  std::uint16_t crc3;
  std::uint8_t FrameEnd3;
};
#pragma pack(pop)

static_assert(sizeof(IMU_Receive_Frame) == 57, "unexpected DM IMU frame size");

class DmImu : public ImuBase
{
public:
  explicit DmImu(const std::string & config_path)
  {
    const auto yaml = tools::load(config_path);
    const auto imu = yaml["imu"];
    const std::string port = tools::read<std::string>(imu, "port", "/dev/ttyACM0");
    const int baud = tools::read<int>(imu, "baud", 921600);

    serial_.open(port, baud);
    thread_ = std::thread(&DmImu::read_thread, this);
    tools::logger()->info("[DmImu] serial {} opened at {} baud", port, baud);
  }

  ~DmImu() override
  {
    quit_ = true;
    if (thread_.joinable()) thread_.join();
    serial_.close();
  }

  tools::Quaterniond imu_at(std::chrono::steady_clock::time_point timestamp) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (samples_.empty()) {
      if (!warned_) {
        tools::logger()->warn("[DmImu] no sample yet, fallback to identity");
        warned_ = true;
      }
      return tools::Quaterniond{};
    }
    if (samples_.size() == 1) return samples_.front().q;

    const auto & first = samples_.front();
    const auto & last = samples_.back();
    if (timestamp <= first.timestamp) return first.q;
    if (timestamp >= last.timestamp) return last.q;

    for (std::size_t i = samples_.size() - 1; i > 0; --i) {
      const auto & b = samples_[i];
      const auto & a = samples_[i - 1];
      if (timestamp >= a.timestamp && timestamp <= b.timestamp) {
        const double dt = tools::delta_time(b.timestamp, a.timestamp);
        const double alpha = dt > 1e-9 ? tools::delta_time(timestamp, a.timestamp) / dt : 0.0;
        return tools::Quaterniond::slerp(a.q, b.q, alpha);
      }
    }
    return last.q;
  }

private:
  struct Sample
  {
    tools::Quaterniond q;
    std::chrono::steady_clock::time_point timestamp;
  };

  void read_thread()
  {
    tools::logger()->info("[DmImu] read thread started");
    int timeouts = 0;

    while (!quit_) {
      std::uint8_t header[4] = {0, 0, 0, 0};
      if (!serial_.read_exact(header, sizeof(header), 100)) {
        ++timeouts;
        if (timeouts % 500 == 0) {
          tools::logger()->warn("[DmImu] no serial data ({} timeouts)", timeouts);
        }
        continue;
      }

      std::uint8_t * buffer = reinterpret_cast<std::uint8_t *>(&receive_);
      for (std::size_t i = 0; i < sizeof(header); ++i) buffer[i] = header[i];

      if (receive_.FrameHeader1 != 0x55 || receive_.flag1 != 0xAA ||
          receive_.slave_id1 != 0x01 || receive_.reg_acc != 0x01) {
        continue;
      }

      if (!serial_.read_exact(buffer + sizeof(header), sizeof(receive_) - sizeof(header), 100)) {
        ++timeouts;
        continue;
      }

      const std::uint16_t crc1 =
        tools::get_crc16(reinterpret_cast<const std::uint8_t *>(&receive_), 16);
      const std::uint16_t crc2 =
        tools::get_crc16(reinterpret_cast<const std::uint8_t *>(&receive_.FrameHeader2), 16);
      const std::uint16_t crc3 =
        tools::get_crc16(reinterpret_cast<const std::uint8_t *>(&receive_.FrameHeader3), 16);

      if (crc1 != receive_.crc1 || crc2 != receive_.crc2 || crc3 != receive_.crc3) {
        tools::logger()->debug("[DmImu] CRC mismatch");
        continue;
      }

      float yaw_deg = 0.0f;
      float pitch_deg = 0.0f;
      float roll_deg = 0.0f;
      std::memcpy(&yaw_deg, &receive_.yaw_u32, sizeof(float));
      std::memcpy(&pitch_deg, &receive_.pitch_u32, sizeof(float));
      std::memcpy(&roll_deg, &receive_.roll_u32, sizeof(float));

      const double yaw = tools::deg2rad(yaw_deg);
      const double pitch = tools::deg2rad(pitch_deg);
      const double roll = tools::deg2rad(roll_deg);

      const tools::Quaterniond qz(std::cos(yaw * 0.5), 0.0, 0.0, std::sin(yaw * 0.5));
      const tools::Quaterniond qy(std::cos(pitch * 0.5), 0.0, std::sin(pitch * 0.5), 0.0);
      const tools::Quaterniond qx(std::cos(roll * 0.5), std::sin(roll * 0.5), 0.0, 0.0);
      const tools::Quaterniond q = (qz * qy * qx).normalized();

      {
        std::lock_guard<std::mutex> lock(mutex_);
        samples_.push_back({q, std::chrono::steady_clock::now()});
        while (samples_.size() > 5000) samples_.pop_front();
      }
      timeouts = 0;
    }

    tools::logger()->info("[DmImu] read thread stopped");
  }

  Serial serial_;
  std::thread thread_;
  std::atomic<bool> quit_{false};
  std::mutex mutex_;
  std::deque<Sample> samples_;
  IMU_Receive_Frame receive_{};
  bool warned_ = false;
};
}  // namespace

Imu::Imu(const std::string & config_path, Gimbal * gimbal)
{
  const auto yaml = tools::load(config_path);
  const auto imu = yaml["imu"];
  const std::string name = tools::read<std::string>(imu, "name", "mock");

  if (name == "mock") {
    const double yaw_speed = tools::read<double>(imu, "mock_yaw_speed", 0.0);
    imu_ = std::make_unique<MockImu>(yaw_speed);
    tools::logger()->info("[Imu] mock mode, yaw_speed={:.3f} rad/s", yaw_speed);
  } else if (name == "dm") {
    imu_ = std::make_unique<DmImu>(config_path);
  } else if (name == "seasky") {
    if (gimbal == nullptr) {
      throw std::runtime_error(
        "imu.name=seasky 需要传入 io::Gimbal（由 sentry_main 构造并共享下位机串口）");
    }
    if (!gimbal->supports_attitude()) {
      throw std::runtime_error(
        "imu.name=seasky 需要 gimbal.protocol=seasky（或 mock 云台），当前 Gimbal 没有可用的 0x0002 姿态");
    }
    imu_ = std::make_unique<GimbalImu>(*gimbal);
    tools::logger()->info(
      "[Imu] WDU lower IMU source: 0x0002 EKF attitude, arrival-time slerp interpolation");
  } else {
    throw std::runtime_error("未知 imu.name: " + name);
  }
}

Imu::~Imu() = default;

tools::Quaterniond Imu::imu_at(std::chrono::steady_clock::time_point timestamp)
{
  return imu_->imu_at(timestamp);
}
}  // namespace io
