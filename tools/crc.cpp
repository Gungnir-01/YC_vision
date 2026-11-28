#include "tools/crc.hpp"

namespace tools
{
namespace
{
constexpr uint16_t CRC16_INIT = 0xFFFF;
constexpr uint16_t CRC16_POLY = 0x8408;
}

// 逐位算法：多项式 0x8408（CCITT 反射），初值 0xFFFF，无最终异或。
// 与同济 sp_vision_25 的查表法等价；单测用 "123456789" -> 0x6F91 校验。
uint16_t get_crc16(const uint8_t * data, uint32_t len)
{
  uint16_t crc = CRC16_INIT;
  for (uint32_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      if ((crc & 0x0001U) != 0U) {
        crc = static_cast<uint16_t>((crc >> 1) ^ CRC16_POLY);
      } else {
        crc = static_cast<uint16_t>(crc >> 1);
      }
    }
  }
  return crc;
}

bool check_crc16(const uint8_t * data, uint32_t len)
{
  if (data == nullptr || len < 2) return false;
  const uint16_t expected =
    static_cast<uint16_t>(static_cast<uint16_t>(data[len - 2]) |
                          static_cast<uint16_t>(static_cast<uint16_t>(data[len - 1]) << 8));
  return get_crc16(data, len - 2) == expected;
}
}  // namespace tools
