// CRC16-CCITT-FALSE (0x1021, 初值 0xFFFF) —— 串口协议 v1.0 唯一校验算法
// 与 docs/serial_protocol.md 中的伪代码逐字节一致。
#pragma once

#include <cstddef>
#include <cstdint>

namespace serial_driver
{

// 计算 CRC16-CCITT-FALSE, 覆盖 buf[0..len-1]
inline std::uint16_t crc16(const std::uint8_t * buf, std::size_t len)
{
  std::uint16_t crc = 0xFFFF;
  for (std::size_t i = 0; i < len; ++i) {
    crc ^= static_cast<std::uint16_t>(buf[i]) << 8;
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 0x8000) ? static_cast<std::uint16_t>((crc << 1) ^ 0x1021)
                           : static_cast<std::uint16_t>(crc << 1);
    }
  }
  return crc;
}

}  // namespace serial_driver
