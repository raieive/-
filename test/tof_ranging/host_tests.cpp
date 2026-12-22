#include <cassert>
#include <cstdio>
#include <cstring>
#include "tof_ranging.h"
#include "tof_result.h"

namespace {
uint8_t regs[4][8][256]{}, page[4]{};
unsigned started, checks, clock_ticks, fault;
unsigned group_size = 4;
uint64_t clock_ms() { return clock_ticks++ / 16; }
bool allowed() { return fault != 4; }
bool read(uint8_t addr,uint8_t reg,uint8_t* bytes,int n) {
  assert(addr >= 0x30 && addr < 0x30 + group_size);
  unsigned i = addr-0x30;
  assert(reg+n <= 256);
  if (fault == 2 && i == 1 && reg == 0x92) return false;
  std::memcpy(bytes,regs[i][page[i]]+reg,n);
  if (reg == 0xc0) bytes[0] = fault == 1 && i == 2 ? 0 : 0xee;
  if (reg == 0x83) bytes[0] = fault == 5 && i == 1 ? 0 : 1;
  if (reg == 0x92) bytes[0] = 0x85;
  if (reg == 0x13) bytes[0] = 4;
  return true;
}
bool write(uint8_t addr,uint8_t reg,const uint8_t* data,int n) {
  assert(addr >= 0x30 && addr < 0x30 + group_size);
  unsigned i = addr-0x30;
  if (reg == 0xff) { page[i] = data[0]; assert(page[i]<8); return true; }
  if (page[i] == 0 && reg == 0 && data[0] == 2) {
    assert(checks >= group_size + 1 && started == i);
    if (fault == 3 && i == 2) return false;
    ++started;
    regs[i][0][0x14] = 11 << 3;
    regs[i][0][0x1e] = 1; regs[i][0][0x1f] = 44;
  }
  assert(reg+n <= 256);
  std::memcpy(regs[i][page[i]]+reg,data,n);
  return true;
}
}  // namespace

int main() {
  for (fault=0; fault<=5; ++fault) {
    std::memset(regs,0,sizeof(regs)); std::memset(page,0,sizeof(page));
    started = checks = clock_ticks = 0;
    RangeBus bus{read,write,clock_ms,allowed};
    bool shut = false;
    const auto result = tof::start_group(bus,[&]{shut=true;},[]{++checks;});
    if (fault) {
      assert(shut && result.error && started == (fault == 3 ? 2u : 0u));
    } else {
      assert(!shut && !result.error && started == 4);
      for (auto addr : tof::addresses) {
        const auto frame = tof::read_result(addr,read,[](uint8_t a,uint8_t r,uint8_t v) {
          return write(a,r,&v,1);
        });
        assert(frame.state == tof::ResultState::sample && frame.raw_mm == 300);
      }
    }
  }
  puts("PASS: four ToF init/calibration/start, result read, failure cleanup and timeout");
  group_size = 1;
  fault = started = checks = clock_ticks = 0;
  std::memset(regs, 0, sizeof(regs));
  std::memset(page, 0, sizeof(page));
  RangeBus bus{read,write,clock_ms,allowed};
  bool shut = false;
  const auto one = tof::start_group<1>(bus,[&]{shut=true;},[]{++checks;});
  assert(!one.error && !shut && started == 1);
  const auto front = tof::read_result(0x30,read,[](uint8_t a,uint8_t r,uint8_t v) {
    return write(a,r,&v,1);
  });
  assert(front.state == tof::ResultState::sample && front.raw_mm == 300);
  puts("PASS: front-only ToF initialized and read without other devices");
}
