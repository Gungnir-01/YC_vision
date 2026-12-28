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

  const std::string protocol = tools::read<std::string>(gimbal, "protocol", "sp");
  if (protocol == "sp") {
    protocol_ = Protocol::SP;
  } else if (protocol == "seasky") {
    protocol_ = Protocol::Seasky;
  } else {
    throw std::runtime_error(
      "[Gimbal] unknown gimbal.protocol '" + protocol + "' (expected sp or seasky)");
  }

  // 下位机只接受相对 Yaw 增量；若配置成绝对角，会在运行时被当成巨大增量累加。
  const std::string angle_mode = tools::read<std::string>(gimbal, "angle_mode", "absolute");
  if (protocol_ == Protocol::Seasky && angle_mode != "relative") {
    throw std::runtime_error(
      "[Gimbal] gimbal.protocol=seasky requires gimbal.angle_mode=relative; "
      "the WDU lower adds the received yaw as a delta");
  }

  link_timeout_ms_ = tools::read<int>(gimbal, "link_timeout_ms", 500);
  if (link_timeout_ms_ <= 0) {
    tools::logger()->warn("[Gimbal] invalid link_timeout_ms, fallback to 500 ms");
    link_timeout_ms_ = 500;
  }

  heartbeat_after_ms_ = tools::read<int>(gimbal, "heartbeat_after_ms", 60);
  heartbeat_interval_ms_ = tools::read<int>(gimbal, "heartbeat_interval_ms", 40);
  if (heartbeat_after_ms_ < 0) heartbeat_after_ms_ = 0;
  if (heartbeat_after_ms_ > 90) {
    tools::logger()->warn(
      "[Gimbal] heartbeat_after_ms={} >= lower ~100 ms watchdog; clamp to 90 ms",
      heartbeat_after_ms_);
    heartbeat_after_ms_ = 90;
  }
  if (heartbeat_interval_ms_ < 5) heartbeat_interval_ms_ = 5;
  if (heartbeat_after_ms_ > 0 && heartbeat_interval_ms_ > heartbeat_after_ms_) {
    heartbeat_interval_ms_ = heartbeat_after_ms_;
  }

  mock_ = tools::read<bool>(gimbal, "mock", true);
  const double mock_bullet_speed = tools::read<double>(gimbal, "mock_bullet_speed", 25.0);
  last_send_time_ = std::chrono::steady_clock::now();

  state_.mode = GimbalMode::IDLE;
  state_.bullet_speed = mock_bullet_speed;

  if (mock_) {
    state_.mode = GimbalMode::AUTO_AIM;
    tools::logger()->info(
      "[Gimbal] mock mode (protocol={}), state fixed at yaw=0, pitch=0, bullet_speed={:.1f} m/s",
      protocol, mock_bullet_speed);
    return;
  }

  const std::string default_port = protocol_ == Protocol::Seasky ? "/dev/ttyACM0" : "/dev/ttyUSB0";
  const std::string port = tools::read<std::string>(gimbal, "port", default_port);
  const int baud = tools::read<int>(gimbal, "baud", 921600);
  try {
    serial_.open(port, baud);
  } catch (const std::exception & e) {
    throw std::runtime_error(std::string("[Gimbal] serial open failed: ") + e.what());
  }

  thread_ = std::thread(&Gimbal::read_thread, this);
  if (protocol_ == Protocol::Seasky && !mock_ && heartbeat_after_ms_ > 0) {
    heartbeat_thread_ = std::thread(&Gimbal::heartbeat_thread, this);
  }
  tools::logger()->info(
    "[Gimbal] protocol={} serial {} opened at {} baud, link_timeout={} ms, "
    "heartbeat_after={}ms interval={}ms",
    protocol, port, baud, link_timeout_ms_, heartbeat_after_ms_, heartbeat_interval_ms_);
}

Gimbal::~Gimbal()
{
  heartbeat_enabled_ = false;
  quit_ = true;
  if (heartbeat_thread_.joinable()) heartbeat_thread_.join();
  if (thread_.joinable()) thread_.join();
  serial_.close();
}

GimbalState Gimbal::state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

bool Gimbal::supports_attitude() const
{
  return mock_ || protocol_ == Protocol::Seasky;
}

tools::Quaterniond Gimbal::quaternion_at(std::chrono::steady_clock::time_point timestamp) const
{
  if (mock_) return tools::Quaterniond{};

  std::lock_guard<std::mutex> lock(attitude_mutex_);
  if (attitude_samples_.empty()) {
    if (!attitude_warned_) {
      tools::logger()->warn("[Gimbal] no attitude sample yet, fallback to identity");
      attitude_warned_ = true;
    }
    return tools::Quaterniond{};
  }
  if (attitude_samples_.size() == 1) return attitude_samples_.front().q;

  const auto & first = attitude_samples_.front();
  const auto & last = attitude_samples_.back();
  if (timestamp <= first.timestamp) return first.q;
  if (timestamp >= last.timestamp) return last.q;

  for (std::size_t i = attitude_samples_.size() - 1; i > 0; --i) {
    const auto & b = attitude_samples_[i];
    const auto & a = attitude_samples_[i - 1];
    if (timestamp >= a.timestamp && timestamp <= b.timestamp) {
      const double dt = tools::delta_time(b.timestamp, a.timestamp);
      const double alpha =
        dt > 1e-9 ? tools::delta_time(timestamp, a.timestamp) / dt : 0.0;
      return tools::Quaterniond::slerp(a.q, b.q, alpha);
    }
  }
  return last.q;
}

void Gimbal::push_attitude(
  const tools::Quaterniond & q, std::chrono::steady_clock::time_point timestamp)
{
  std::lock_guard<std::mutex> lock(attitude_mutex_);
  attitude_samples_.push_back({q, timestamp});
  constexpr std::size_t kMaxAttitudeSamples = 2000;
  while (attitude_samples_.size() > kMaxAttitudeSamples) attitude_samples_.pop_front();
  attitude_warned_ = false;
}

void Gimbal::set_heartbeat_enabled(bool enabled)
{
  if (protocol_ != Protocol::Seasky || mock_) {
    heartbeat_enabled_ = false;
    return;
  }
  heartbeat_enabled_ = enabled;
  if (!enabled) heartbeat_active_ = false;
}

void Gimbal::heartbeat_thread()
{
  using Clock = std::chrono::steady_clock;
  Clock::time_point last_heartbeat = Clock::time_point::min();
  bool warned = false;
  while (!quit_) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    if (quit_) break;
    if (!heartbeat_enabled_) {
      heartbeat_active_ = false;
      continue;
    }

    GimbalState state;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      state = state_;
    }
    if (state.mode == GimbalMode::IDLE) {
      heartbeat_active_ = false;
      continue;
    }

    Clock::time_point last_main;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      last_main = last_send_time_;
    }
    const Clock::time_point now = Clock::now();
    const double since_main_ms =
      last_main == Clock::time_point::min()
        ? 1e9
        : std::chrono::duration<double, std::milli>(now - last_main).count();
    if (since_main_ms < static_cast<double>(heartbeat_after_ms_)) {
      heartbeat_active_ = false;
      continue;
    }
    if (
      last_heartbeat != Clock::time_point::min() &&
      std::chrono::duration<double, std::milli>(now - last_heartbeat).count() <
        static_cast<double>(heartbeat_interval_ms_)) {
      continue;
    }

    // 安全保活帧：AUTO_AIM + NO_TARGET（绝不复用 AUTO_FIRE，也不重发 yaw/pitch 增量）。
    Command keepalive;
    keepalive.control = false;
    keepalive.fire = false;
    keepalive.keep_friction = true;
    const auto frame = wdu::encode_aim(keepalive);
    bool write_ok = false;
    {
      std::lock_guard<std::mutex> write_lock(write_mutex_);
      write_ok = serial_.write(frame.data(), frame.size());
    }
    last_heartbeat = now;
    if (!heartbeat_active_.exchange(true)) {
      tools::logger()->warn(
        "[Gimbal] main loop stalled {:.0f} ms; sent AUTO_AIM link keepalive "
        "(fire stops, friction stays on)",
        since_main_ms);
    }
    if (!write_ok && !warned) {
      tools::logger()->warn("[Gimbal] failed to write heartbeat frame");
      warned = true;
    }
  }
}

void Gimbal::send(const Command & command)
{
  if (protocol_ == Protocol::Seasky) {
    // WDU 下位机：0x0001，yaw/pitch 为相对增量（度）。
    // 每次调用只写一帧；不要重发同一个增量，下位机每消费一帧就叠加一次。
    const auto frame = wdu::encode_aim(command);

    bool write_ok = true;
    if (!mock_) {
      std::lock_guard<std::mutex> write_lock(write_mutex_);
      write_ok = serial_.write(frame.data(), frame.size());
    }

    {
      std::lock_guard<std::mutex> lock(mutex_);
      last_command_ = command;
      ++send_count_;
      last_send_time_ = std::chrono::steady_clock::now();
    }
    heartbeat_active_ = false;
    if (!write_ok) tools::logger()->warn("[Gimbal] failed to write Seasky aim frame");
    return;
  }

  // 同济 SP 协议（步兵）：mode 0=不控制，1=控制云台，2=控制云台并允许开火。
  // control=false 时即使 fire=true 也只发 mode=0，避免误开火。
  VisionToGimbal tx{};
  tx.mode = command.control ? (command.fire ? 2 : 1) : 0;
  tx.yaw = static_cast<float>(command.yaw);
  tx.pitch = static_cast<float>(command.pitch);
  // CRC16 覆盖除末尾 crc16 外的所有字节；下位机必须用同一算法校验。
  // 结构体是 packed/little-endian；换平台/换协议时先确认字节序。
  tx.crc16 = tools::get_crc16(
    reinterpret_cast<const std::uint8_t *>(&tx), sizeof(tx) - sizeof(tx.crc16));

  bool write_ok = true;
  if (!mock_) {
    std::lock_guard<std::mutex> write_lock(write_mutex_);
    write_ok = serial_.write(reinterpret_cast<const std::uint8_t *>(&tx), sizeof(tx));
  }

  {
    std::lock_guard<std::mutex> lock(mutex_);
    last_command_ = command;
    ++send_count_;
    last_send_time_ = std::chrono::steady_clock::now();
  }

  if (!write_ok) tools::logger()->warn("[Gimbal] failed to write serial frame");
}

void Gimbal::read_thread()
{
  if (protocol_ == Protocol::Seasky) {
    read_thread_seasky();
  } else {
    read_thread_sp();
  }
}

void Gimbal::read_thread_sp()
{
  tools::logger()->info("[Gimbal] SP read thread started");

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

  tools::logger()->info("[Gimbal] SP read thread stopped");
}

void Gimbal::read_thread_seasky()
{
  tools::logger()->info("[Gimbal] Seasky read thread started");

  std::uint8_t buffer[64] = {0};
  int timeouts = 0;
  const auto link_timeout = std::chrono::milliseconds(link_timeout_ms_);
  auto last_status = std::chrono::steady_clock::now();

  while (!quit_) {
    const int received = serial_.read(buffer, sizeof(buffer));
    if (received < 0) {
      tools::logger()->error("[Gimbal] serial read failed, mark lower link idle");
      std::lock_guard<std::mutex> lock(mutex_);
      state_.mode = GimbalMode::IDLE;
      break;
    }

    const auto now = std::chrono::steady_clock::now();
    if (received > 0) {
      timeouts = 0;
      wdu_decoder_.feed(buffer, static_cast<std::size_t>(received));

      wdu::Frame frame;
      while (wdu_decoder_.next(frame)) {
        if (frame.cmd_id != wdu::kCmdStatus) continue; // 0x0004 等当前不使用

        // 姿态与连接状态来自同一帧；先解析好再分别入队/加锁。
        tools::Quaterniond q;
        const bool has_attitude = wdu::decode_attitude(frame, q);

        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (wdu::decode_status(frame, state_)) last_status = now;
        }
        if (has_attitude) push_attitude(q, now);
      }
    } else {
      ++timeouts;
      if (timeouts % 500 == 0) {
        tools::logger()->warn("[Gimbal] no serial data ({} timeouts)", timeouts);
      }
    }

    if (now - last_status > link_timeout) {
      bool timed_out = false;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (state_.mode != GimbalMode::IDLE) {
          state_.mode = GimbalMode::IDLE;
          timed_out = true;
        }
      }
      if (timed_out) {
        tools::logger()->warn(
          "[Gimbal] lower link timeout (>{} ms), mode -> IDLE", link_timeout_ms_);
      }
    }
  }

  tools::logger()->info("[Gimbal] Seasky read thread stopped");
}
}  // namespace io
