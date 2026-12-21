#pragma once
#include <array>
#include <cstdint>

namespace tof {
// 前、後、左、右的七位元位址。
constexpr std::array<uint8_t,4> addresses{0x30,0x31,0x32,0x33};
struct Result { const char* error; unsigned index; };

template<class Enable, class ReadId, class Write, class Wait>
Result assign_selected(uint8_t selected, Enable enable, ReadId read_id, Write write, Wait wait) {
  auto hold_all = [&] { for (unsigned i=0; i<addresses.size(); ++i) enable(i,false); };
  auto fail = [&](const char* error,unsigned index) {
    hold_all();
    return Result{error,index};
  };
  hold_all();
  wait();
  uint8_t id{};
  if (read_id(0x29,id)) return fail("default_address_still_active",0);
  for (unsigned i=0; i<addresses.size(); ++i) {
    if (!(selected & (1u << i))) continue;
    if (read_id(addresses[i],id)) return fail("address_in_use",i);
    enable(i,true);
    wait();
    if (!read_id(0x29,id) || id != 0xee) return fail("id_failed",i);
    if (!write(0x29,0x8a,addresses[i])) return fail("address_write_failed",i);
    if (!read_id(addresses[i],id) || id != 0xee || read_id(0x29,id))
      return fail("address_verify_failed",i);
  }
  for (unsigned i=0; i<addresses.size(); ++i)
    if ((selected & (1u << i)) && (!read_id(addresses[i],id) || id != 0xee))
      return fail("final_verify_failed",i);
  return {nullptr,0};
}

template<unsigned Count = 4, class Enable, class ReadId, class Write, class Wait>
Result assign_addresses(Enable enable, ReadId read_id, Write write, Wait wait) {
  static_assert(Count == 1 || Count == addresses.size());
  return assign_selected((1u << Count) - 1, enable, read_id, write, wait);
}
}  // namespace tof
