#include <cassert>
#include <cstdio>
#include "tof_addresses.h"

int main() {
  // 模擬僅有前方模組；任何其他 XSHUT 的釋放、或查詢其他地址都會失敗。
  uint8_t front = 0;
  const auto one = tof::assign_addresses<1>(
      [&](unsigned i, bool on) {
        assert(!on || i == 0);
        if (i == 0) front = on ? 0x29 : 0;
      },
      [&](uint8_t addr, uint8_t& id) {
        assert(addr == 0x29 || addr == 0x30);
        id = 0xee;
        return addr == front;
      },
      [&](uint8_t addr, uint8_t reg, uint8_t value) {
        assert(addr == front && reg == 0x8a && value == 0x30);
        front = value;
        return true;
      }, []{});
  assert(!one.error && front == 0x30);
  std::array<uint8_t, 4> selected{};
  bool unexpected_responder = false;
  const auto enable_selected = [&](unsigned i, bool on) { selected.at(i) = on ? 0x29 : 0; };
  const auto read_selected = [&](uint8_t addr, uint8_t& id) {
    id = 0xee;
    if (unexpected_responder && addr == 0x29) return true;
    for (auto address : selected) if (address == addr) return true;
    return false;
  };
  const auto write_selected = [&](uint8_t addr, uint8_t reg, uint8_t target) {
    assert(addr == 0x29 && reg == 0x8a);
    for (auto& address : selected) {
      if (address != addr) continue;
      address = target;
      return true;
    }
    return false;
  };
  assert(!tof::assign_selected(0b1010, enable_selected, read_selected, write_selected, []{}).error);
  assert((selected == std::array<uint8_t, 4>{0, 0x31, 0, 0x33}));
  unexpected_responder = true;
  assert(tof::assign_selected(0b1111, enable_selected, read_selected, write_selected, []{}).error);
  for (auto address : selected) assert(address == 0);

  for (int fault=0; fault<5; ++fault) {
    std::array<uint8_t,4> active{0x29,0x29,0x29,0x29};
    unsigned writes = 0;
    auto enable = [&](unsigned i,bool on) { active.at(i) = on ? 0x29 : 0; };
    auto read = [&](uint8_t addr,uint8_t& id) {
      id = 0xee;
      if (fault == 1 && addr == 0x31) return true;
      for (unsigned i=0; i<4; ++i) {
        if (active[i] != addr) continue;
        if (fault == 2 && i == 2) id = 0;
        if (fault == 4 && addr == 0x33) return false;
        return true;
      }
      return false;
    };
    auto write = [&](uint8_t addr,uint8_t reg,uint8_t target) {
      assert(addr == 0x29 && reg == 0x8a && target == 0x30+writes);
      assert(active[writes] == 0x29);
      if (fault == 3 && writes == 2) return false;
      active[writes++] = target;
      return true;
    };
    for (unsigned repeat=0; repeat<2; ++repeat) {
      writes=0;
      const auto r = tof::assign_addresses(enable,read,write,[]{});
      assert((r.error != nullptr) == (fault != 0));
      if (fault) { for (auto address : active) assert(address == 0); }
      else assert(active == tof::addresses && writes == 4);
    }
  }
  puts("PASS: four ToF addresses, direction order, reinitialization and shutdown on failure");
}
