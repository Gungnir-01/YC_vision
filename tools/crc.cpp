#include "tools/crc.hpp"

namespace tools
{
namespace
{
constexpr uint16_t CRC16_INIT = 0xFFFF;
constexpr uint16_t CRC16_POLY = 0x8408;
constexpr uint16_t CRC16_MODBUS_POLY = 0xA001;
constexpr uint8_t CRC8_POLY = 0x31;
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

// 与下位机 modules/algorithm/crc8.c 的 SHT75 查表法等价。
uint8_t get_crc8(const uint8_t * data, uint32_t len)
{
  uint8_t crc = 0x00;
  for (uint32_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      if ((crc & 0x80U) != 0U) {
        crc = static_cast<uint8_t>((crc << 1) ^ CRC8_POLY);
      } else {
        crc = static_cast<uint8_t>(crc << 1);
      }
    }
  }
  return crc;
}

// 与下位机 modules/algorithm/crc16.c 的 crc_16() 等价（CRC-16/Modbus）。
uint16_t get_crc16_modbus(const uint8_t * data, uint32_t len)
{
  uint16_t crc = CRC16_INIT;
  for (uint32_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      if ((crc & 0x0001U) != 0U) {
        crc = static_cast<uint16_t>((crc >> 1) ^ CRC16_MODBUS_POLY);
      } else {
        crc = static_cast<uint16_t>(crc >> 1);
      }
    }
  }
  return crc;
}
}  // namespace tools
