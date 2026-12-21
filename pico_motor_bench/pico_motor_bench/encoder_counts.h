#pragma once
#include <array>
#include <cstdint>

namespace motor {

// 依 IIC.py 的 0x20～0x27 暫存器配置讀取。高字在讀低字前後須一致，
// 以降低跨越低字進位時拼出錯誤讀數的風險。
template<class ReadWord>
bool read_count(ReadWord&& read_word, unsigned channel, uint32_t& output) {
  const uint8_t high_reg = static_cast<uint8_t>(0x20 + 2 * channel);
  for (unsigned attempt = 0; attempt < 2; ++attempt) {
    uint16_t before, low, after;
    if (!read_word(high_reg, before) || !read_word(high_reg + 1, low) ||
        !read_word(high_reg, after)) return false;
    if (before == after) {
      output = (static_cast<uint32_t>(before) << 16) | low;
      return true;
    }
  }
  return false;
}

// 四通道齊全才交付。
template<class ReadWord>
bool read_counts(ReadWord read_word, std::array<uint32_t, 4>& output) {
  std::array<uint32_t, 4> pending{};
  for (unsigned channel = 0; channel < pending.size(); ++channel) {
    if (!read_count(read_word, channel, pending[channel])) return false;
  }
  output = pending;
  return true;
}

}  // namespace motor
