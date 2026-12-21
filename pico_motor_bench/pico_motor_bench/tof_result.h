#pragma once
#include <cstdint>

namespace tof {
// 僅消費一筆已產生的結果。量測初始化、校正與啟動交由上一層負責。
enum class ResultState { sample, not_ready, other_interrupt, bus_error };
struct RangeFrame {
  ResultState state;
  uint8_t device_status = 0;
  uint16_t raw_mm = 0;
};

template<class Read, class Write>
RangeFrame read_result(uint8_t address, Read read, Write write) {
  uint8_t interrupt{};
  if (!read(address, 0x13, &interrupt, 1)) return {ResultState::bus_error};
  if ((interrupt & 7) == 0) return {ResultState::not_ready};
  if ((interrupt & 7) != 4) return {ResultState::other_interrupt};
  uint8_t data[12]{};
  if (!read(address, 0x14, data, 12)) return {ResultState::bus_error};
  if (!write(address, 0x0b, 1)) return {ResultState::bus_error};
  return {ResultState::sample, static_cast<uint8_t>((data[0] >> 3) & 15),
          static_cast<uint16_t>((static_cast<uint16_t>(data[10]) << 8) | data[11])};
}
}  // namespace tof
