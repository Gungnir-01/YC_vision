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
}  // namespace tools

#endif  // TOOLS__CRC_HPP
