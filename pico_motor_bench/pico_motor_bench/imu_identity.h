#pragma once
#include <array>
#include <cstdint>

namespace imu {
struct Identity {
  uint8_t address;
  uint8_t value = 0;
  bool received = false;
  bool matches() const { return received && value == 0x68; }
};

// AD0 選擇匯流排位址，兩個位址的 WHO_AM_I 預期值相同。
template<class ReadByte>
std::array<Identity, 2> identify(ReadByte read_byte) {
  std::array<Identity, 2> results{{{0x68}, {0x69}}};
  for (auto& result : results)
    result.received = read_byte(result.address, 0x75, result.value);
  return results;
}
}  // namespace imu
