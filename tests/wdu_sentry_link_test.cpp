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
#include <limits>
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

std::pair<bool, io::wdu::Frame> decode_single_frame(const std::vector<std::uint8_t> & bytes)
{
  io::wdu::Decoder decoder;
  decoder.feed(bytes.data(), bytes.size());
  io::wdu::Frame frame;
  const bool ok = decoder.next(frame);
  return std::pair<bool, io::wdu::Frame>{ok, frame};
}

// 检查 Command 编码成 0x0001 后的 flags（只比对协议字段，不限制浮点值）。
#define CHECK_AIM_FLAGS(command, expected_flags)                                  \
  do {                                                                            \
    const auto check_bytes = io::wdu::encode_aim(command);                        \
    const auto check_decoded = decode_single_frame(check_bytes);                  \
    if (                                                                          \
      !check_decoded.first || check_decoded.second.cmd_id != io::wdu::kCmdAim ||  \
      check_decoded.second.flags != static_cast<std::uint16_t>(expected_flags)) { \
      std::printf(                                                                \
        "  [FAIL] %s:%d: encode_aim flags=0x%04X (cmd=0x%04X, ok=%d), expected "  \
        "0x%04X\n",                                                               \
        __FILE__, __LINE__, static_cast<unsigned>(check_decoded.second.flags),    \
        static_cast<unsigned>(check_decoded.second.cmd_id),                       \
        check_decoded.first ? 1 : 0, static_cast<unsigned>(expected_flags));      \
      ++failures;                                                                 \
    }                                                                             \
  } while (false)

// 无有效控制时 yaw/pitch 必须编码为 0，且整帧字节应与 encode_frame 的零角度帧一致。
#define CHECK_AIM_ZERO_ANGLES(command, expected_flags)                           \
  do {                                                                           \
    const auto check_bytes = io::wdu::encode_aim(command);                       \
    const auto check_expected = io::wdu::encode_frame(                           \
      io::wdu::kCmdAim, static_cast<std::uint16_t>(expected_flags),              \
      {0.0f, 0.0f});                                                             \
    if (check_bytes != check_expected) {                                         \
      std::printf(                                                               \
        "  [FAIL] %s:%d: encode_aim bytes differ from flags=0x%04X zero-angle "  \
        "frame\n",                                                               \
        __FILE__, __LINE__, static_cast<unsigned>(expected_flags));              \
      ++failures;                                                                \
    }                                                                            \
  } while (false)

void test_aim_mapping()
{
  io::Command command;
  command.control = true;
  command.fire = false;
  command.yaw = 0.5;
  command.pitch = -0.25;

  auto single = [](const std::vector<std::uint8_t> & bytes) {
    return decode_single_frame(bytes);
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

// keep_friction / 非法角度与 0x0000 / 0x0002 / 0x0006 / 0x0009 完整映射矩阵。
void test_aim_mapping_matrix()
{
  constexpr double kRadToDeg = 57.2957795130823208768;

  // 0x0000 NO_FIRE + NO_TARGET：无控制、无保活；即使误带 fire=true 也不能让下位机开火。
  {
    io::Command command;
    CHECK_AIM_FLAGS(command, 0x0000);
    CHECK_AIM_ZERO_ANGLES(command, 0x0000);

    command.fire = true;  // control=false 时 fire 无意义
    CHECK_AIM_FLAGS(command, 0x0000);
    CHECK_AIM_ZERO_ANGLES(command, 0x0000);
  }

  // 0x0002 AUTO_AIM + NO_TARGET：保摩擦轮/保链路；不带瞄准角、不开火。
  {
    io::Command command;
    command.keep_friction = true;
    CHECK_AIM_FLAGS(command, 0x0002);
    CHECK_AIM_ZERO_ANGLES(command, 0x0002);
    const auto bytes = io::wdu::encode_aim(command);
    CHECK(bytes.size() == 18);
    const auto decoded = decode_single_frame(bytes);
    CHECK(decoded.first);
    CHECK(decoded.second.cmd_id == io::wdu::kCmdAim);
    CHECK(decoded.second.floats.size() == 2);
    if (decoded.second.floats.size() == 2) {
      CHECK_NEAR(decoded.second.floats[0], 0.0, 1e-9);
      CHECK_NEAR(decoded.second.floats[1], 0.0, 1e-9);
    }

    // control=false + fire=true + keep_friction=true：只允许保活（AUTO_AIM+NO_TARGET），
    // 绝不能因为 fire=true 变成 AUTO_FIRE。
    command.fire = true;
    CHECK_AIM_FLAGS(command, 0x0002);
    CHECK_AIM_ZERO_ANGLES(command, 0x0002);
  }

  // 0x0006 AUTO_AIM + CONVERGING：控制云台但不开火；keep_friction=true 不改变瞄准帧。
  {
    io::Command command;
    command.control = true;
    command.fire = false;
    command.yaw = 0.5;
    command.pitch = -0.25;
    CHECK_AIM_FLAGS(command, 0x0006);
    const auto decoded = decode_single_frame(io::wdu::encode_aim(command));
    CHECK(decoded.first);
    CHECK(decoded.second.floats.size() == 2);
    if (decoded.second.floats.size() == 2) {
      CHECK_NEAR(decoded.second.floats[0], -0.25 * kRadToDeg, 1e-3);
      CHECK_NEAR(decoded.second.floats[1], 0.5 * kRadToDeg, 1e-3);
    }

    command.keep_friction = true;
    CHECK_AIM_FLAGS(command, 0x0006);
  }

  // 0x0009 AUTO_FIRE + READY_TO_FIRE：控制 + 开火；keep_friction 不影响开火帧。
  {
    io::Command command;
    command.control = true;
    command.fire = true;
    command.yaw = 0.5;
    command.pitch = -0.25;
    CHECK_AIM_FLAGS(command, 0x0009);
    const auto decoded = decode_single_frame(io::wdu::encode_aim(command));
    CHECK(decoded.first);
    CHECK(decoded.second.floats.size() == 2);
    if (decoded.second.floats.size() == 2) {
      CHECK_NEAR(decoded.second.floats[0], -0.25 * kRadToDeg, 1e-3);
      CHECK_NEAR(decoded.second.floats[1], 0.5 * kRadToDeg, 1e-3);
    }

    command.keep_friction = true;
    CHECK_AIM_FLAGS(command, 0x0009);
  }

  // 非法角度（NaN / ±Inf）视为无有效控制；即使 fire=true 也不得开火。
  // keep_friction=true 时仍应编码为 0x0002（保活），且不能把 NaN/Inf 写进角度；
  // keep_friction=false 时退化为 0x0000。
  const double invalid_angles[] = {
    std::numeric_limits<double>::quiet_NaN(),
    std::numeric_limits<double>::infinity(),
    -std::numeric_limits<double>::infinity()};
  for (const double bad : invalid_angles) {
    {
      io::Command command;
      command.control = true;
      command.fire = true;
      command.keep_friction = true;
      command.yaw = bad;
      command.pitch = 0.25;
      CHECK_AIM_FLAGS(command, 0x0002);
      CHECK_AIM_ZERO_ANGLES(command, 0x0002);

      command.fire = false;
      CHECK_AIM_FLAGS(command, 0x0002);
      CHECK_AIM_ZERO_ANGLES(command, 0x0002);
    }
    {
      io::Command command;
      command.control = true;
      command.fire = false;
      command.keep_friction = true;
      command.yaw = 0.5;
      command.pitch = bad;
      CHECK_AIM_FLAGS(command, 0x0002);
      CHECK_AIM_ZERO_ANGLES(command, 0x0002);

      // 无保活时非法控制退化为 0x0000。
      command.keep_friction = false;
      CHECK_AIM_FLAGS(command, 0x0000);
      CHECK_AIM_ZERO_ANGLES(command, 0x0000);

      // 无控制时非法角度同样不得影响保活帧/空帧。
      command.control = false;
      command.fire = true;
      command.keep_friction = true;
      CHECK_AIM_FLAGS(command, 0x0002);
      CHECK_AIM_ZERO_ANGLES(command, 0x0002);
    }
  }

  // 两个轴同时非法 + fire=true + keep_friction=true：只能是 0x0002。
  {
    io::Command command;
    command.control = true;
    command.fire = true;
    command.keep_friction = true;
    command.yaw = std::numeric_limits<double>::quiet_NaN();
    command.pitch = std::numeric_limits<double>::quiet_NaN();
    CHECK_AIM_FLAGS(command, 0x0002);
    CHECK_AIM_ZERO_ANGLES(command, 0x0002);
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

// 从 PTY 主端读一帧 18 字节的 0x0001 自瞄帧；超时或字节无法解码时返回 false。
bool read_aim_frame(int fd, io::wdu::Frame & frame, int timeout_ms)
{
  std::uint8_t buf[18] = {0};
  if (!read_exact(fd, buf, sizeof(buf), timeout_ms)) return false;
  const auto decoded =
    decode_single_frame(std::vector<std::uint8_t>(buf, buf + sizeof(buf)));
  if (!decoded.first) return false;
  frame = decoded.second;
  return true;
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

  // 完整链路序列：保活(0x0002) -> 瞄准未开火(0x0006) -> 开火(0x0009) -> 目标丢失保活(0x0002)。
  auto exchange = [&](const io::Command & tx, io::wdu::Frame & out) {
    gimbal->send(tx);
    std::uint8_t buf[18] = {0};
    if (!read_exact(master, buf, sizeof(buf), 2000)) return false;
    const auto expected = io::wdu::encode_aim(tx);
    if (!std::equal(expected.begin(), expected.end(), buf)) return false;
    const auto decoded =
      decode_single_frame(std::vector<std::uint8_t>(buf, buf + sizeof(buf)));
    if (!decoded.first) return false;
    out = decoded.second;
    return true;
  };

  io::wdu::Frame seq_frame;
  io::Command keepalive;
  keepalive.control = false;
  keepalive.fire = false;
  keepalive.keep_friction = true;
  CHECK(exchange(keepalive, seq_frame));
  CHECK(seq_frame.cmd_id == io::wdu::kCmdAim);
  CHECK(seq_frame.flags == 0x0002);
  CHECK((seq_frame.flags & 0x03u) != io::wdu::kFireAutoFire);
  CHECK(seq_frame.floats.size() == 2);
  if (seq_frame.floats.size() == 2) {
    CHECK_NEAR(seq_frame.floats[0], 0.0, 1e-9);
    CHECK_NEAR(seq_frame.floats[1], 0.0, 1e-9);
  }

  io::Command aiming;
  aiming.control = true;
  aiming.fire = false;
  aiming.keep_friction = true;
  aiming.yaw = 0.5;
  aiming.pitch = -0.25;
  CHECK(exchange(aiming, seq_frame));
  CHECK(seq_frame.cmd_id == io::wdu::kCmdAim);
  CHECK(seq_frame.flags == 0x0006);
  CHECK_NEAR(seq_frame.floats[0], -0.25 * 57.29577951308232, 1e-3);
  CHECK_NEAR(seq_frame.floats[1], 0.5 * 57.29577951308232, 1e-3);

  io::Command firing = aiming;
  firing.fire = true;
  CHECK(exchange(firing, seq_frame));
  CHECK(seq_frame.cmd_id == io::wdu::kCmdAim);
  CHECK(seq_frame.flags == 0x0009);
  CHECK((seq_frame.flags & 0x03u) == io::wdu::kFireAutoFire);
  CHECK(((seq_frame.flags >> 2) & 0x03u) == io::wdu::kTargetReadyToFire);

  // 目标丢失：FireController 发 control=false + keep_friction=true 的保活帧。
  // 即使误带 fire=true，映射也必须是 AUTO_AIM + NO_TARGET (0x0002)，不能是 AUTO_FIRE。
  io::Command target_lost;
  target_lost.control = false;
  target_lost.fire = true;
  target_lost.keep_friction = true;
  CHECK(exchange(target_lost, seq_frame));
  CHECK(seq_frame.cmd_id == io::wdu::kCmdAim);
  CHECK(seq_frame.flags == 0x0002);
  CHECK((seq_frame.flags & 0x03u) != io::wdu::kFireAutoFire);
  CHECK(seq_frame.floats.size() == 2);
  if (seq_frame.floats.size() == 2) {
    CHECK_NEAR(seq_frame.floats[0], 0.0, 1e-9);
    CHECK_NEAR(seq_frame.floats[1], 0.0, 1e-9);
  }

  // 无保活且无控制：退回 NO_FIRE + NO_TARGET (0x0000)。
  io::Command blank;
  blank.control = false;
  blank.fire = true;
  blank.keep_friction = false;
  CHECK(exchange(blank, seq_frame));
  CHECK(seq_frame.cmd_id == io::wdu::kCmdAim);
  CHECK(seq_frame.flags == 0x0000);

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

// 保活只在 protocol=seasky 且非 mock 时可能启动；SP / mock 下显式开启必须 no-op。
void test_heartbeat_guards()
{
  {
    FileGuard config_guard{
      "/tmp/yc_vision_seasky_hb_mock_" + std::to_string(::getpid()) + ".yaml"};
    {
      std::ofstream out(config_guard.path);
      out << "gimbal:\n"
          << "  mock: true\n"
          << "  protocol: seasky\n"
          << "  angle_mode: relative\n";
    }
    io::Gimbal gimbal(config_guard.path);
    CHECK(!gimbal.heartbeat_enabled());
    gimbal.set_heartbeat_enabled(true);
    CHECK(!gimbal.heartbeat_enabled());
  }
  {
    FileGuard config_guard{
      "/tmp/yc_vision_sp_hb_mock_" + std::to_string(::getpid()) + ".yaml"};
    {
      std::ofstream out(config_guard.path);
      out << "gimbal:\n"
          << "  mock: true\n"
          << "  protocol: sp\n";
    }
    io::Gimbal gimbal(config_guard.path);
    gimbal.set_heartbeat_enabled(true);
    CHECK(!gimbal.heartbeat_enabled());
  }
}

// Seasky 链路保活：显式启用后主循环静默 > heartbeat_after_ms 发 0x0002 安全帧，
// 恢复发送后停止保活；关闭后不再发送。
void test_gimbal_heartbeat_pty()
{
  int master = -1;
  std::string slave;
  if (!create_pty(master, slave)) {
    std::printf("[SKIP] PTY unavailable, skip Gimbal heartbeat test\n");
    return;
  }
  FdGuard master_guard{master};

  FileGuard config_guard{
    "/tmp/yc_vision_seasky_heartbeat_" + std::to_string(::getpid()) + ".yaml"};
  {
    std::ofstream out(config_guard.path);
    out << "gimbal:\n"
        << "  mock: false\n"
        << "  protocol: seasky\n"
        << "  port: \"" << slave << "\"\n"
        << "  baud: 921600\n"
        << "  angle_mode: relative\n"
        << "  link_timeout_ms: 5000\n"
        << "  heartbeat_after_ms: 90\n"
        << "  heartbeat_interval_ms: 45\n"
        << "  mock_bullet_speed: 25.0\n"
        << "imu:\n"
        << "  name: seasky\n";
  }

  std::unique_ptr<io::Gimbal> gimbal;
  try {
    gimbal = std::make_unique<io::Gimbal>(config_guard.path);
  } catch (const std::exception & e) {
    std::printf("[FAIL] Gimbal construction failed: %s\n", e.what());
    ++failures;
    return;
  }

  // 默认不启用：心跳必须显式开启。
  CHECK(!gimbal->heartbeat_enabled());

  // 下位机上报 AUTO_AIM。
  const std::uint16_t status_flags = static_cast<std::uint16_t>((30u << 8) | (1u << 4));
  const auto status = io::wdu::encode_frame(0x0002, status_flags, {30, 0, 0, 0, 0, 0});
  CHECK(write_all(master, status.data(), status.size()));
  const bool got_active = wait_until(
    [&] { return gimbal->state().mode == io::GimbalMode::AUTO_AIM; }, 2000);
  CHECK(got_active);

  // 未显式启用：即使主循环静默 > heartbeat_after_ms 也不得发保活帧。
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  {
    io::wdu::Frame unexpected;
    CHECK(!read_aim_frame(master, unexpected, 100));
  }

  // 显式开启：静默 > heartbeat_after_ms 后收到 AUTO_AIM + NO_TARGET (0x0002) 安全帧。
  gimbal->set_heartbeat_enabled(true);
  CHECK(gimbal->heartbeat_enabled());

  io::wdu::Frame heartbeat;
  const bool got_hb1 = read_aim_frame(master, heartbeat, 2000);
  CHECK(got_hb1);
  if (got_hb1) {
    CHECK(heartbeat.cmd_id == io::wdu::kCmdAim);
    CHECK(heartbeat.flags == 0x0002);
    CHECK((heartbeat.flags & 0x03u) != io::wdu::kFireAutoFire);
    CHECK(((heartbeat.flags >> 2) & 0x03u) == io::wdu::kTargetNoTarget);
    CHECK(heartbeat.floats.size() == 2);
    if (heartbeat.floats.size() == 2) {
      CHECK_NEAR(heartbeat.floats[0], 0.0, 1e-9);
      CHECK_NEAR(heartbeat.floats[1], 0.0, 1e-9);
    }
  }

  // 继续静默：按 heartbeat_interval_ms 重复发送安全帧（不是一次性帧）。
  const auto hb1_received = std::chrono::steady_clock::now();
  io::wdu::Frame heartbeat2;
  const bool got_hb2 = read_aim_frame(master, heartbeat2, 2000);
  const auto hb2_received = std::chrono::steady_clock::now();
  CHECK(got_hb2);
  if (got_hb2) {
    CHECK(heartbeat2.cmd_id == io::wdu::kCmdAim);
    CHECK(heartbeat2.flags == 0x0002);
  }
  const double hb_interval_ms =
    std::chrono::duration<double, std::milli>(hb2_received - hb1_received).count();
  CHECK(hb_interval_ms >= 20.0);  // 约定 45 ms；宽松下界，避免调度抖动误报

  // 主循环恢复发送：持续每 10 ms 发一帧期间不得再插入心跳帧（最多允许发送前已在途的 1 帧）。
  io::Command marker;
  marker.control = true;
  marker.fire = false;
  marker.keep_friction = true;
  marker.yaw = 0.5;
  marker.pitch = -0.25;

  constexpr int kMarkerFrames = 12;
  int marker_count = 0;
  int stray_heartbeats = 0;
  bool saw_marker = false;
  for (int i = 0; i < kMarkerFrames; ++i) {
    gimbal->send(marker);
    for (int tries = 0; tries < 3; ++tries) {
      io::wdu::Frame frame;
      const bool got = read_aim_frame(master, frame, 500);
      CHECK(got);
      if (!got) break;
      if (frame.cmd_id == io::wdu::kCmdAim && frame.flags == 0x0002) {
        // 恢复发送前已在途的最后一帧心跳；只允许最开始出现。
        ++stray_heartbeats;
        continue;
      }
      saw_marker = true;
      ++marker_count;
      CHECK(frame.cmd_id == io::wdu::kCmdAim);
      CHECK(frame.flags == 0x0006);
      CHECK(frame.floats.size() == 2);
      if (frame.floats.size() == 2) {
        CHECK_NEAR(frame.floats[0], -0.25 * 57.29577951308232, 1e-3);
        CHECK_NEAR(frame.floats[1], 0.5 * 57.29577951308232, 1e-3);
      }
      break;
    }
    if (i + 1 < kMarkerFrames) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
  CHECK(saw_marker);
  CHECK(marker_count == kMarkerFrames);
  CHECK(stray_heartbeats <= 1);

  // 关闭后即使再次静默也不发保活。
  gimbal->set_heartbeat_enabled(false);
  CHECK(!gimbal->heartbeat_enabled());
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  {
    io::wdu::Frame unexpected;
    CHECK(!read_aim_frame(master, unexpected, 150));
  }

  gimbal.reset();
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
  test_aim_mapping_matrix();
  test_config_validation();
  test_gimbal_pty();
  test_heartbeat_guards();
  test_gimbal_heartbeat_pty();

  if (failures == 0) {
    std::printf("=== wdu_sentry_link_test PASS ===\n");
    return 0;
  }
  std::printf("=== wdu_sentry_link_test FAIL: %d checks failed ===\n", failures);
  return 1;
}
