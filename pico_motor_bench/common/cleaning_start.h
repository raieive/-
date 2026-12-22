#pragma once

#include "output_guard.h"
#include "safety_commands.h"

namespace cleaner {

struct CleaningStartConditions {
  bool localized = false;
  bool plan_verified = false;   // 已有有效清潔範圍及校正後的路徑參數。
  bool motion_stopped = false;
  bool task_exists = false;     // 舊實例即使已完成，也不能重複作為新任務啟動。
};

struct CleaningStartResult {
  bool accepted = false;
  const char* reply = "";
};

// 只對本輪明確 zigzag 請求進行啟動檢查，不保存待啟動命令。
// 接受後由呼叫端將 accepted 交給一個新／尚未啟動的 ZigzagTask，
// 本函式不建立任務、不授權馬達，也不跳過後續逐輪安全檢查。
inline CleaningStartResult check_cleaning_start(const SafetyCommandResult& command,
    const SafetyOutput& safety, const SafetyInputs& inputs, const OutputReadiness& ready,
    const CleaningStartConditions& conditions) {
  if (!command.zigzag_requested) return {};
  if (command.control_command_pending || command.discard_task)
    return {false,"zigzag_denied:control_command"};
  if (safety.state != SafetyState::idle || safety.reason != StopReason::none || safety.cancel_task)
    return {false,"zigzag_denied:not_idle"};
  if (conditions.task_exists) return {false,"zigzag_denied:task_exists"};
  if (!conditions.motion_stopped) return {false,"zigzag_denied:moving"};
  if (!ready.hardware_verified || !ready.motor_profile_verified ||
      !ready.previous_outputs_confirmed) return {false,"zigzag_denied:hardware_unverified"};
  if (!conditions.localized) return {false,"zigzag_denied:home_required"};
  if (!conditions.plan_verified) return {false,"zigzag_denied:plan_unverified"};
  if (!ready.feedback_valid || !inputs.sensors_ok || !inputs.link_ok || !inputs.on_board ||
      !inputs.battery_valid || !inputs.battery_ready || inputs.button_pressed ||
      inputs.user_estop || inputs.fall_detected || inputs.stall_detected || inputs.battery_critical ||
      inputs.sensor_failed || inputs.motion_timed_out || inputs.watchdog_restarted ||
      inputs.wall_blocked || inputs.cmd_vel_timed_out || inputs.low_battery_stop_due)
    return {false,"zigzag_denied:not_ready"};
  // 缺水／噴水未校正只禁止噴水，不禁止安全的乾擦移動。
  return {true,"zigzag_accepted"};
}

}  // namespace cleaner
