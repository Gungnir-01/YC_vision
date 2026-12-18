// tests/wdu_sentry_link_test.cpp — WDU Seasky 协议与 io::Gimbal 链路测试
//
// 1) 用下位机源码实际生成的字节做基准，校验 CRC 与帧编解码；
// 2) 用 POSIX 伪终端模拟下位机，驱动真实 io::Gimbal 走一遍收/发/超时/重连。
#ifndef _XOPEN_SOURCE
#define _XOPEN_SOURCE 700
#endif

#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "io/gimbal.hpp"
#include "io/imu.hpp"
#include "io/wdu_sentry_protocol.hpp"
#include "tools/logger.hpp"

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

// 下位机 get_protocol_send_data() 实机输出（cmd=0x0001, flags=0x0009,
// pitch=1.5, yaw=-2.25）。
const std::vector<std::uint8_t> kLowerAimGolden = {
  0xA5, 0x0A, 0x00, 0x2D, 0x01, 0x00, 0x09, 0x00, 0x00,
  0x00, 0xC0, 0x3F, 0x00, 0x00, 0x10, 0xC0, 0xC6, 0x88};

// 下位机实际生成的 0x0002 状态帧（flags=0x1E15, 6 个 float）。
const std::vector<std::uint8_t> kLowerStatusGolden = {
  0xA5, 0x1A, 0x00, 0x43, 0x02, 0x00, 0x15, 0x1E, 0x00, 0x00, 0x20, 0x41,
  0x00, 0x00, 0xA0, 0xC0, 0x00, 0x00, 0x40, 0x40, 0x00, 0x00, 0x80, 0x3F,
  0x00, 0x00, 0x80, 0xBF, 0x00, 0x00, 0x00, 0x3F, 0xDC, 0xC2};

// 下位机实际生成的 0x0004 云台相对角帧（flags=0x0001, yaw=0.25）。
const std::vector<std::uint8_t> kLowerRelYawGolden = {
  0xA5, 0x06, 0x00, 0x99, 0x04, 0x00, 0x01, 0x00,
  0x00, 0x00, 0x80, 0x3E, 0xD3, 0x23};

void test_codec_golden()
{
  const auto aim = io::wdu::encode_frame(0x0001, 0x0009, {1.5f, -2.25f});
  CHECK(aim == kLowerAimGolden);

  const auto status = io::wdu::encode_frame(
    0x0002, 0x1E15, {10.0f, -5.0f, 3.0f, 1.0f, -1.0f, 0.5f});
  CHECK(status == kLowerStatusGolden);

  const auto rel = io::wdu::encode_frame(0x0004, 0x0001, {0.25f});
  CHECK(rel == kLowerRelYawGolden);
}

void test_decoder_stream()
{
  io::wdu::Decoder decoder;

  // 半包 + 粘包：先给 0x0002 的前 10 字节，再给剩余部分和紧随的 0x0004。
  decoder.feed(kLowerStatusGolden.data(), 10);
  io::wdu::Frame frame;
  CHECK(!decoder.next(frame));

  decoder.feed(kLowerStatusGolden.data() + 10, kLowerStatusGolden.size() - 10);
  decoder.feed(kLowerRelYawGolden.data(), kLowerRelYawGolden.size());

  CHECK(decoder.next(frame));
  CHECK(frame.cmd_id == 0x0002);
  CHECK(frame.flags == 0x1E15);
  CHECK(frame.floats.size() == 6);
  if (frame.floats.size() == 6) {
    CHECK_NEAR(frame.floats[0], 10.0f, 1e-5);
    CHECK_NEAR(frame.floats[1], -5.0f, 1e-5);
    CHECK_NEAR(frame.floats[5], 0.5f, 1e-5);
  }

  CHECK(decoder.next(frame));
  CHECK(frame.cmd_id == 0x0004);
  CHECK(frame.flags == 0x0001);
  CHECK(frame.floats.size() == 1);
  if (frame.floats.size() == 1) CHECK_NEAR(frame.floats[0], 0.25f, 1e-6);
  CHECK(!decoder.next(frame));

  // 帧前垃圾中带一个假 0xA5，应能重新同步到真实帧。
  std::vector<std::uint8_t> noisy = {0x00, 0xA5, 0x55};
  noisy.insert(noisy.end(), kLowerRelYawGolden.begin(), kLowerRelYawGolden.end());
  decoder.feed(noisy.data(), noisy.size());
  CHECK(decoder.next(frame));
  CHECK(frame.cmd_id == 0x0004);

  // CRC16 错误：本帧丢弃；随后写入合法帧仍能恢复。
  std::vector<std::uint8_t> corrupt = kLowerStatusGolden;
  corrupt[10] ^= 0x01;
  decoder.feed(corrupt.data(), corrupt.size());
  CHECK(!decoder.next(frame));
  decoder.feed(kLowerStatusGolden.data(), kLowerStatusGolden.size());
  CHECK(decoder.next(frame));
  CHECK(frame.cmd_id == 0x0002);

  // 帧头长度非法（但 CRC8 正确）时不能卡死。
  // 手工构造一个 CRC8 正确但 data_length 非法的帧头，只用于测试长度校验。
  std::vector<std::uint8_t> bad_len = {0xA5, 0xFF, 0xFF, 0x00};
  {
    std::uint8_t crc = 0;
    for (std::size_t i = 0; i < 3; ++i) {
      crc ^= bad_len[i];
      for (int bit = 0; bit < 8; ++bit) {
        crc = (crc & 0x80u) ? static_cast<std::uint8_t>((crc << 1) ^ 0x31u)
                            : static_cast<std::uint8_t>(crc << 1);
      }
    }
    bad_len[3] = crc;
  }
  decoder.feed(bad_len.data(), bad_len.size());
  decoder.feed(kLowerAimGolden.data(), kLowerAimGolden.size());
  CHECK(decoder.next(frame));
  CHECK(frame.cmd_id == 0x0001);

  // 未知 cmd_id 的合法帧应被消费，不阻塞后续帧。
  const auto unknown = io::wdu::encode_frame(0x0009, 0, {1.0f});
  decoder.feed(unknown.data(), unknown.size());
  decoder.feed(kLowerStatusGolden.data(), kLowerStatusGolden.size());
  CHECK(decoder.next(frame));
  CHECK(frame.cmd_id == 0x0009);
  CHECK(decoder.next(frame));
  CHECK(frame.cmd_id == 0x0002);
}

io::wdu::Frame make_status(std::uint16_t flags, std::size_t float_count = 6)
{
  io::wdu::Frame frame;
  frame.cmd_id = io::wdu::kCmdStatus;
  frame.flags = flags;
  frame.floats.assign(float_count, 0.0f);
  return frame;
}

io::wdu::Frame make_attitude_status(float yaw, float pitch, float roll)
{
  io::wdu::Frame frame = make_status(0x1E01);
  frame.floats = {yaw, pitch, roll, 0.0f, 0.0f, 0.0f};
  return frame;
}

double quaternion_yaw_deg(const tools::Quaterniond & q)
{
  return tools::rad2deg(tools::eulers(q.to_rotation_matrix())[0]);
}

void test_attitude_conversion()
{
  tools::Quaterniond q;

  // README 约定：C 板 yaw 左转为正；左转 30° -> 上位机云台系 yaw +30°。
  CHECK(io::wdu::decode_attitude(make_attitude_status(30.0f, 0.0f, 0.0f), q));
  auto ypr = tools::eulers(q.to_rotation_matrix());
  CHECK_NEAR(tools::rad2deg(ypr[0]), 30.0, 1e-6);
  CHECK_NEAR(tools::rad2deg(ypr[1]), 0.0, 1e-6);
  CHECK_NEAR(tools::rad2deg(ypr[2]), 0.0, 1e-6);

  // C 板 pitch 绕 +X，枪管抬头为正；上位机 pitch 下正，因此抬头 10° -> 下正 -10°。
  CHECK(io::wdu::decode_attitude(make_attitude_status(0.0f, 10.0f, 0.0f), q));
  ypr = tools::eulers(q.to_rotation_matrix());
  CHECK_NEAR(tools::rad2deg(ypr[0]), 0.0, 1e-6);
  CHECK_NEAR(tools::rad2deg(ypr[1]), -10.0, 1e-6);
  CHECK_NEAR(tools::rad2deg(ypr[2]), 0.0, 1e-6);

  // C 板 roll 绕 +Y（前向轴），右倾为正；转换后为云台系绕前向 X 的 roll。
  CHECK(io::wdu::decode_attitude(make_attitude_status(0.0f, 0.0f, 20.0f), q));
  ypr = tools::eulers(q.to_rotation_matrix());
  CHECK_NEAR(tools::rad2deg(ypr[0]), 0.0, 1e-6);
  CHECK_NEAR(tools::rad2deg(ypr[1]), 0.0, 1e-6);
  CHECK_NEAR(tools::rad2deg(ypr[2]), 20.0, 1e-6);

  // 右转 30° -> yaw -30°。
  CHECK(io::wdu::decode_attitude(make_attitude_status(-30.0f, 0.0f, 0.0f), q));
  CHECK_NEAR(quaternion_yaw_deg(q), -30.0, 1e-6);

  // 组合角验证内旋顺序：Rz(yaw)*Ry(roll)*Rx(pitch) 再转换到 ROS。
  CHECK(io::wdu::decode_attitude(make_attitude_status(30.0f, 10.0f, 20.0f), q));
  ypr = tools::eulers(q.to_rotation_matrix());
  CHECK_NEAR(tools::rad2deg(ypr[0]), 26.549, 0.01);
  CHECK_NEAR(tools::rad2deg(ypr[1]), -9.391, 0.01);
  CHECK_NEAR(tools::rad2deg(ypr[2]), 20.284, 0.01);

  // 非法帧不更新 q。
  auto bad = make_attitude_status(0.0f, 0.0f, 0.0f);
  bad.cmd_id = io::wdu::kCmdAim;
  CHECK(!io::wdu::decode_attitude(bad, q));
  bad = make_status(0x1E01, 5);
  CHECK(!io::wdu::decode_attitude(bad, q));
}

void test_status_mapping()
{
  io::GimbalState state;
  state.mode = io::GimbalMode::AUTO_AIM;
  state.bullet_speed = 25.0;

  // 下位机 flags: bit4=ros_ctrl_active, bits3:2=work_mode, bits15:8=bullet_speed.
  // 未接管时必须是 IDLE，即使 work_mode=AIM。
  CHECK(io::wdu::decode_status(make_status((30u << 8) | (0u << 2)), state));
  CHECK(state.mode == io::GimbalMode::IDLE);
  CHECK_NEAR(state.bullet_speed, 30.0, 1e-9);

  CHECK(io::wdu::decode_status(make_status((30u << 8) | (1u << 4)), state));
  CHECK(state.mode == io::GimbalMode::AUTO_AIM);

  CHECK(io::wdu::decode_status(make_status((30u << 8) | (1u << 4) | (1u << 2)), state));
  CHECK(state.mode == io::GimbalMode::SMALL_BUFF);

  CHECK(io::wdu::decode_status(make_status((30u << 8) | (1u << 4) | (2u << 2)), state));
  CHECK(state.mode == io::GimbalMode::BIG_BUFF);

  CHECK(io::wdu::decode_status(make_status((30u << 8) | (1u << 4) | (3u << 2)), state));
  CHECK(state.mode == io::GimbalMode::IDLE);

  // 弹速字段为 0 时保留旧值。
  state.bullet_speed = 30.0;
  CHECK(io::wdu::decode_status(make_status((1u << 4)), state));
  CHECK(state.mode == io::GimbalMode::AUTO_AIM);
  CHECK_NEAR(state.bullet_speed, 30.0, 1e-9);

  CHECK(!io::wdu::decode_status(make_status((1u << 4), 5), state));
  auto wrong_cmd = make_status((1u << 4));
  wrong_cmd.cmd_id = io::wdu::kCmdGimbalRelYaw;
  CHECK(!io::wdu::decode_status(wrong_cmd, state));
}

void test_aim_mapping()
{
  io::Command command;
  command.control = true;
  command.fire = false;
  command.yaw = 0.5;
  command.pitch = -0.25;

  auto single = [](const std::vector<std::uint8_t> & bytes) {
    io::wdu::Decoder decoder;
    decoder.feed(bytes.data(), bytes.size());
    io::wdu::Frame frame;
    const bool ok = decoder.next(frame);
    return std::pair<bool, io::wdu::Frame>{ok, frame};
  };

  auto frame = io::wdu::encode_aim(command);
  CHECK(frame.size() == 18);
  auto [ok, decoded] = single(frame);
  CHECK(ok);
  CHECK(decoded.cmd_id == io::wdu::kCmdAim);
  CHECK((decoded.flags & 0x03u) == io::wdu::kFireAutoAim);
  CHECK(((decoded.flags >> 2) & 0x03u) == io::wdu::kTargetConverging);
  CHECK(decoded.floats.size() == 2);
  if (decoded.floats.size() == 2) {
    CHECK_NEAR(decoded.floats[0], -0.25 * 57.29577951308232, 1e-3); // pitch 在前
    CHECK_NEAR(decoded.floats[1], 0.5 * 57.29577951308232, 1e-3);
  }

  command.fire = true;
  frame = io::wdu::encode_aim(command);
  std::tie(ok, decoded) = single(frame);
  CHECK(ok);
  CHECK((decoded.flags & 0x03u) == io::wdu::kFireAutoFire);
  CHECK(((decoded.flags >> 2) & 0x03u) == io::wdu::kTargetReadyToFire);

  command.control = false; // 即使 fire=true 也只能发空命令
  command.fire = true;
  command.yaw = 1.0;
  command.pitch = 1.0;
  frame = io::wdu::encode_aim(command);
  std::tie(ok, decoded) = single(frame);
  CHECK(ok);
  CHECK(decoded.flags == 0);
  CHECK(decoded.floats.size() == 2);
  if (decoded.floats.size() == 2) {
    CHECK_NEAR(decoded.floats[0], 0.0, 1e-9);
    CHECK_NEAR(decoded.floats[1], 0.0, 1e-9);
  }
}

// ---------------------------------------------------------------------------
// 伪终端端到端测试
// ---------------------------------------------------------------------------
bool write_all(int fd, const std::uint8_t * data, std::size_t size)
{
  std::size_t done = 0;
  while (done < size) {
    const ssize_t n = ::write(fd, data + done, size - done);
    if (n < 0) {
      if (errno == EINTR) continue;
      return false;
    }
    if (n == 0) return false;
    done += static_cast<std::size_t>(n);
  }
  return true;
}

bool read_exact(int fd, std::uint8_t * data, std::size_t size, int timeout_ms)
{
  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  std::size_t got = 0;
  while (got < size) {
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) return false;
    const int remaining = static_cast<int>(
      std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
    pollfd pfd{fd, POLLIN, 0};
    const int ready = ::poll(&pfd, 1, remaining);
    if (ready < 0) {
      if (errno == EINTR) continue;
      return false;
    }
    if (ready == 0) return false;
    const ssize_t n = ::read(fd, data + got, size - got);
    if (n < 0) {
      if (errno == EINTR) continue;
      return false;
    }
    if (n == 0) return false;
    got += static_cast<std::size_t>(n);
  }
  return true;
}

bool wait_until(const std::function<bool()> & predicate, int timeout_ms)
{
  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < deadline) {
    if (predicate()) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return predicate();
}

struct FdGuard
{
  int fd = -1;
  ~FdGuard()
  {
    if (fd >= 0) ::close(fd);
  }
};

struct FileGuard
{
  std::string path;
  ~FileGuard()
  {
    if (!path.empty()) std::remove(path.c_str());
  }
};

bool create_pty(int & master, std::string & slave)
{
  master = ::posix_openpt(O_RDWR | O_NOCTTY);
  if (master < 0) return false;
  if (::grantpt(master) != 0 || ::unlockpt(master) != 0) {
    ::close(master);
    master = -1;
    return false;
  }
  const char * name = ::ptsname(master);
  if (name == nullptr) {
    ::close(master);
    master = -1;
    return false;
  }
  slave = name;
  return true;
}

void test_config_validation()
{
  FileGuard config_guard{
    "/tmp/yc_vision_seasky_badcfg_" + std::to_string(::getpid()) + ".yaml"};
  {
    std::ofstream out(config_guard.path);
    out << "gimbal:\n"
        << "  mock: true\n"
        << "  protocol: seasky\n"
        << "  angle_mode: absolute\n";
  }

  bool threw = false;
  try {
    io::Gimbal gimbal(config_guard.path);
  } catch (const std::exception &) {
    threw = true;
  }
  CHECK(threw);
}

void test_gimbal_pty()
{
  int master = -1;
  std::string slave;
  if (!create_pty(master, slave)) {
    std::printf("[SKIP] PTY unavailable, skip end-to-end Gimbal test\n");
    return;
  }
  FdGuard master_guard{master};

  FileGuard config_guard{"/tmp/yc_vision_seasky_test_" + std::to_string(::getpid()) + ".yaml"};
  {
    std::ofstream out(config_guard.path);
    out << "gimbal:\n"
        << "  mock: false\n"
        << "  protocol: seasky\n"
        << "  port: \"" << slave << "\"\n"
        << "  baud: 921600\n"
        << "  angle_mode: relative\n"
        << "  link_timeout_ms: 200\n"
        << "  mock_bullet_speed: 25.0\n"
        << "imu:\n"
        << "  name: seasky\n";
  }

  std::unique_ptr<io::Gimbal> gimbal;
  std::unique_ptr<io::Imu> imu;
  try {
    gimbal = std::make_unique<io::Gimbal>(config_guard.path);
    imu = std::make_unique<io::Imu>(config_guard.path, gimbal.get());
  } catch (const std::exception & e) {
    std::printf("[FAIL] Gimbal/Imu construction failed: %s\n", e.what());
    ++failures;
    return;
  }

  CHECK(gimbal->state().mode == io::GimbalMode::IDLE);

  // 下位机主动上报：active + work_mode=AIM + bullet_speed=30，并紧跟 0x0004。
  const std::uint16_t status_flags = static_cast<std::uint16_t>((30u << 8) | (1u << 4));
  const auto status = io::wdu::encode_frame(0x0002, status_flags, {30, 0, 0, 0, 0, 0});
  const auto rel = io::wdu::encode_frame(0x0004, 1, {0.25f});
  std::vector<std::uint8_t> stream = status;
  stream.insert(stream.end(), rel.begin(), rel.end());

  // 故意拆成两次写，覆盖半包接收。
  CHECK(write_all(master, stream.data(), 20));
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  CHECK(write_all(master, stream.data() + 20, stream.size() - 20));

  const bool got_active = wait_until(
    [&] {
      const auto state = gimbal->state();
      return state.mode == io::GimbalMode::AUTO_AIM &&
             std::abs(state.bullet_speed - 30.0) < 1e-9;
    },
    2000);
  CHECK(got_active);

  // 下位机 0x0002 的 C 板姿态应通过 Imu(seasky) 读到：初始 yaw=30°。
  const auto future = [] { return std::chrono::steady_clock::now() + std::chrono::seconds(1); };
  const bool got_attitude = wait_until(
    [&] { return std::abs(quaternion_yaw_deg(imu->imu_at(future())) - 30.0) < 1e-4; }, 2000);
  CHECK(got_attitude);

  // 再喂一帧 yaw=60°，验证按接收时间戳在 30° 与 60° 之间做插值。
  const auto t_mid = std::chrono::steady_clock::now();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const auto status_b = io::wdu::encode_frame(0x0002, status_flags, {60, 0, 0, 0, 0, 0});
  CHECK(write_all(master, status_b.data(), status_b.size()));
  const bool got_b = wait_until(
    [&] { return std::abs(quaternion_yaw_deg(imu->imu_at(future())) - 60.0) < 1e-4; }, 2000);
  CHECK(got_b);
  const double interpolated_yaw = quaternion_yaw_deg(imu->imu_at(t_mid));
  CHECK(interpolated_yaw > 30.0 && interpolated_yaw < 60.0);

  // 发送一帧开火命令，从 PTY 主端读回并核对字节。
  io::Command command;
  command.control = true;
  command.fire = true;
  command.yaw = 0.5;
  command.pitch = -0.25;
  gimbal->send(command);

  std::uint8_t received[18] = {0};
  const bool got_cmd = read_exact(master, received, sizeof(received), 2000);
  CHECK(got_cmd);
  if (got_cmd) {
    const auto expected = io::wdu::encode_aim(command);
    CHECK(std::equal(expected.begin(), expected.end(), received));
  }

  // control=false 时 flags 必须全 0，避免下位机误认为有新目标。
  io::Command idle;
  idle.control = false;
  idle.fire = true;
  gimbal->send(idle);
  std::memset(received, 0, sizeof(received));
  const bool got_idle = read_exact(master, received, sizeof(received), 2000);
  CHECK(got_idle);
  if (got_idle) {
    const auto expected = io::wdu::encode_aim(idle);
    CHECK(std::equal(expected.begin(), expected.end(), received));
  }

  // 无 0x0002 帧超过 link_timeout_ms 后状态回落 IDLE。
  const bool timed_out = wait_until(
    [&] { return gimbal->state().mode == io::GimbalMode::IDLE; }, 2000);
  CHECK(timed_out);

  // 重新收到状态后恢复 AUTO_AIM。
  CHECK(write_all(master, status.data(), status.size()));
  const bool recovered = wait_until(
    [&] { return gimbal->state().mode == io::GimbalMode::AUTO_AIM; }, 2000);
  CHECK(recovered);

  imu.reset();    // Imu 持有 Gimbal 指针，必须先释放
  gimbal.reset(); // 先停线程并关闭 slave，再让 master_guard 关闭
}

}  // namespace

int main()
{
  tools::logger()->set_level(tools::LogLevel::warn);

  std::printf("=== wdu_sentry_link_test ===\n");
  test_codec_golden();
  test_decoder_stream();
  test_status_mapping();
  test_attitude_conversion();
  test_aim_mapping();
  test_config_validation();
  test_gimbal_pty();

  if (failures == 0) {
    std::printf("=== wdu_sentry_link_test PASS ===\n");
    return 0;
  }
  std::printf("=== wdu_sentry_link_test FAIL: %d checks failed ===\n", failures);
  return 1;
}
