#pragma once
#include "tof_addresses.h"
#include "../vendor/vl53l0x-1.3.1/VL53L0X.h"

namespace tof {
// 四顆都完成初始化及參考校正後，再開始連續量測。
template<class Shutdown, class Service>
Result start_selected(uint8_t selected, RangeBus& bus, Shutdown shutdown, Service service) {
  VL53L0X sensors[] = {{bus,addresses[0]}, {bus,addresses[1]},
                       {bus,addresses[2]}, {bus,addresses[3]}};
  auto fail = [&](const char* phase, unsigned i) {
    shutdown();  // XSHUT 全部拉低，清除任何半完成或已啟動的狀態。
    return Result{phase,i};
  };
  for (unsigned i=0; i<addresses.size(); ++i) {
    if (!(selected & (1u << i))) continue;
    service();
    bus.started = bus.clock_ms();
    sensors[i].setTimeout(80);
    if (!sensors[i].init() || bus.failed ||
        !sensors[i].setMeasurementTimingBudget(33000) || !bus.ready())
      return fail("init_or_calibration_failed",i);
  }
  for (unsigned i=0; i<addresses.size(); ++i) {
    if (!(selected & (1u << i))) continue;
    service();
    bus.started = bus.clock_ms();
    sensors[i].startContinuous();
    if (!bus.ready()) return fail("start_failed",i);
  }
  return {nullptr,0};
}

template<unsigned Count = 4, class Shutdown, class Service>
Result start_group(RangeBus& bus, Shutdown shutdown, Service service) {
  static_assert(Count == 1 || Count == addresses.size());
  return start_selected((1u << Count) - 1, bus, shutdown, service);
}
}  // namespace tof
