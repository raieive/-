#pragma once
#include <cstdint>
#include <cstring>

// Pico 專案的暫存器介面。保留第一個錯誤，防止後續成功讀寫掩蓋失敗。
struct RangeBus {
  bool (*read_bytes)(uint8_t, uint8_t, uint8_t*, int);
  bool (*write_bytes)(uint8_t, uint8_t, const uint8_t*, int);
  uint64_t (*clock_ms)();
  bool (*allowed)();
  uint64_t started = 0;
  bool failed = false;

  bool ready() {
    if (!allowed() || clock_ms() - started >= 300) failed = true;
    return !failed;
  }
  void read(uint8_t addr, uint8_t reg, uint8_t* data, int count) {
    if (ready() && read_bytes(addr, reg, data, count)) return;
    failed = true;
    std::memset(data, 0, count);
  }
  void write(uint8_t addr, uint8_t reg, const uint8_t* data, int count) {
    if (!ready() || !write_bytes(addr, reg, data, count)) failed = true;
  }
};
