#pragma once

#include "safety_controller.h"
#include "water_budget.h"

namespace cleaner {

// 只在本輪明確收到 water_full 時呼叫；不能每輪自動確認滿水。
// motion_stopped、pump_off 須來自上一輪實際施加且已確認的輸出狀態。
// 不改變安全授權、任務或泵輸出。實際是否補滿仍依賴使用者確認。
inline const char* confirm_water_full(uint64_t now, WaterBudget& water,
    const SafetyOutput& safety, bool motion_stopped, bool pump_off,
    bool control_command_pending = false) {
  if (control_command_pending) return "water_full_denied:control_command";
  if (safety.state != SafetyState::idle) return "water_full_denied:not_idle";
  if (!motion_stopped) return "water_full_denied:moving";
  if (!pump_off) return "water_full_denied:pump_on";
  if (!water.confirm_full(now)) return "water_full_denied:budget_not_ready";
  return "water_full_ok";
}

}  // namespace cleaner
