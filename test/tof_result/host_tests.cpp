#include <cassert>
#include <cstdio>
#include "tof_result.h"

int main() {
  for (int scenario = 0; scenario < 6; ++scenario) {
    unsigned reads = 0, clears = 0;
    auto read = [&](uint8_t addr,uint8_t reg,uint8_t* data,int count) {
      assert(addr == 0x31);
      ++reads;
      if (reg == 0x13) {
        assert(count == 1 && reads == 1);
        *data = scenario == 1 ? 0 : scenario == 2 ? 2 : 4;
        return scenario != 3;
      }
      assert(reg == 0x14 && count == 12 && reads == 2);
      data[0] = 0xd9; data[10] = 0x01; data[11] = 0x23;
      return scenario != 4;
    };
    auto write = [&](uint8_t addr,uint8_t reg,uint8_t value) {
      assert(addr == 0x31 && reg == 0x0b && value == 1 && reads == 2);
      ++clears;
      return scenario != 5;
    };
    auto frame = tof::read_result(0x31, read, write);
    assert(clears == (scenario == 0 || scenario == 5 ? 1u : 0u));
    if (scenario == 0) {
      assert(frame.state == tof::ResultState::sample && frame.raw_mm == 291 && frame.device_status == 11);
    } else {
      assert(frame.raw_mm == 0 && frame.state == (scenario == 1 ? tof::ResultState::not_ready :
             scenario == 2 ? tof::ResultState::other_interrupt : tof::ResultState::bus_error));
    }
  }
  puts("PASS: ToF result readiness, status, raw range, interrupt clear and bus errors");
}
