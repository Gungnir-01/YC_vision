// io/wdu_sentry_protocol.hpp — WDU-Y-Crane-Sentry 下位机 Seasky 串口协议
//
// 与下位机 modules/master_machine 中的协议字节级对应：
//   - 帧头：0xA5 + uint16 data_length + CRC8(SHT75, poly 0x31, init 0x00)
//   - 数据：uint16 cmd_id + uint16 flags_register + N * float (小端)
//   - 帧尾：CRC16(Modbus, poly 0xA001, init 0xFFFF)，覆盖 CRC 之前的全部字节
// 注意：这里的 CRC16 与同济 SP 协议使用的 CCITT CRC16 不同。
#ifndef IO__WDU_SENTRY_PROTOCOL_HPP
#define IO__WDU_SENTRY_PROTOCOL_HPP

#include <cstddef>
#include <cstdint>
#include <vector>

#include "io/command.hpp"
#include "tools/math_tools.hpp"

namespace io::wdu
{
constexpr std::uint8_t kSof = 0xA5;
constexpr std::uint16_t kCmdAim = 0x0001;          // 上位机 -> 下位机：自瞄
constexpr std::uint16_t kCmdStatus = 0x0002;       // 下位机 -> 上位机：姿态/速度/状态
constexpr std::uint16_t kCmdChassis = 0x0003;      // 上位机 -> 下位机：底盘速度（本仓库不使用）
constexpr std::uint16_t kCmdGimbalRelYaw = 0x0004; // 下位机 -> 上位机：云台相对底盘 yaw

constexpr std::size_t kMaxDataLength = 66; // 2B flags + 16 * 4B float
constexpr std::size_t kMaxFloats = 16;

// 下位机 Fire_Mode_e
constexpr std::uint16_t kFireNoFire = 0;
constexpr std::uint16_t kFireAutoFire = 1;
constexpr std::uint16_t kFireAutoAim = 2;

// 下位机 Target_State_e
constexpr std::uint16_t kTargetNoTarget = 0;
constexpr std::uint16_t kTargetConverging = 1;
constexpr std::uint16_t kTargetReadyToFire = 2;

// 下位机 Work_Mode_e（注意与上位机 GimbalMode 编号不同）
constexpr std::uint16_t kWorkModeAim = 0;
constexpr std::uint16_t kWorkModeSmallBuff = 1;
constexpr std::uint16_t kWorkModeBigBuff = 2;

struct Frame
{
  std::uint16_t cmd_id = 0;
  std::uint16_t flags = 0;
  std::vector<float> floats;
};

// 组一帧 Seasky 数据。调用方负责按各 cmd_id 的字段顺序传 floats。
std::vector<std::uint8_t> encode_frame(
  std::uint16_t cmd_id, std::uint16_t flags, const std::vector<float> & floats);

// 将上位机 Command 编码为 18 字节 0x0001 自瞄帧：
//   floats[0] = pitch（度），floats[1] = yaw（度）；下位机按“相对当前姿态的增量”消费。
std::vector<std::uint8_t> encode_aim(const Command & command);

// 仅计算 0x0001 的 flags（fire_mode | target_state<<2），供 HUD/测试与 encode_aim 共用。
std::uint16_t aim_flags(const Command & command);

// 流式解帧器：支持半包、粘包、任意切片与错包后的重新同步。
class Decoder
{
public:
  void feed(const std::uint8_t * data, std::size_t size);

  // 取出一个完整且 CRC 正确的帧；缓冲中暂无可解析帧时返回 false。
  bool next(Frame & frame);

  void clear();
  std::size_t buffered() const;

private:
  std::vector<std::uint8_t> buffer_;
};

// 将 0x0002 状态帧映射进 GimbalState。只更新 mode 和 bullet_speed：
//   - bullet_speed 为 0 时保留 state 中的旧值。
// 返回 false 表示该帧不是合法的 6-float 状态帧。
bool decode_status(const Frame & frame, GimbalState & state);

// 解码 0x0002 的 C 板 IMU 姿态，并转换成上位机云台系（ROS REP-103：x 前、y 左、z 上）
// 的四元数 body(gimbal) -> world。
//
// 下位机 README 约定（C 板 RFU：x 右、y 前、z 上）：
//   - yaw  绕 +Z，左转/逆时针为正；
//   - pitch 绕 +X，枪管抬头为正；
//   - roll  绕 +Y，车体右倾为正；
//   - C 板原生 q_C = Rz(yaw) * Ry(roll) * Rx(pitch)；
//   - 对齐到 ROS 云台系：q_ros = Rz(-pi/2) * q_C * Rz(+pi/2)
//     （等价于字段重排 (w, +y, -x, +z)）。
// 若 C 板相对云台还另有物理安装旋转，则通过 transform.R_gimbal2imubody 补偿。
bool decode_attitude(const Frame & frame, tools::Quaterniond & q_gimbal2world);
}  // namespace io::wdu

#endif  // IO__WDU_SENTRY_PROTOCOL_HPP
