#pragma once
#include <array>
#include <cstdint>

namespace motor {
enum class Mode : uint8_t { speed = 0x06, pwm = 0x07 };
using Packet = std::array<uint8_t, 9>;

// 原廠範例：暫存器 + 四通道大端序有號 16 位元值。
// 超限拒絕整包，不做截斷；呼叫者不可忽略 false。
inline bool encode(Mode mode, const std::array<int, 4>& values, Packet& packet) {
  const int limit = mode == Mode::speed ? 1000 : 3600;
  for (int v : values) {
    if (v < -limit || v > limit) return false;
  }
  packet[0] = static_cast<uint8_t>(mode);
  for (unsigned i = 0; i < values.size(); ++i) {
    const uint16_t bits = static_cast<uint16_t>(values[i]);
    packet[1 + i * 2] = static_cast<uint8_t>(bits >> 8);
    packet[2 + i * 2] = static_cast<uint8_t>(bits);
  }
  return true;
}

// 讀取 0x10～0x13 的 10 ms 計數，不能把抽樣值當成累計里程。
inline int decode_sample(uint8_t high, uint8_t low) {
  const int bits = (static_cast<int>(high) << 8) | low;
  return bits >= 32768 ? bits - 65536 : bits;
}
}  // namespace motor
