// tools/crc.hpp — CRC 校验
#ifndef TOOLS__CRC_HPP
#define TOOLS__CRC_HPP

#include <cstdint>

namespace tools
{
// 与同济 sp_vision_25 的 CRC16 一致：
//   polynomial 0x8408 (reflected CCITT), init 0xFFFF, no final xor
// len 不包括末尾的 2 字节 CRC
uint16_t get_crc16(const uint8_t * data, uint32_t len);

// len 包括末尾的 2 字节 CRC（小端）
bool check_crc16(const uint8_t * data, uint32_t len);

// WDU 哨兵下位机 Seasky 协议帧头 CRC8（SHT75）：
//   polynomial 0x31, init 0x00, MSB first, no final xor
uint8_t get_crc8(const uint8_t * data, uint32_t len);

// Seasky 协议整包 CRC16（Modbus）：
//   reflected polynomial 0xA001, init 0xFFFF, no final xor
// 注意与上面的 get_crc16(CCITT) 不是同一种算法。
uint16_t get_crc16_modbus(const uint8_t * data, uint32_t len);
}  // namespace tools

#endif  // TOOLS__CRC_HPP
