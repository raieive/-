#pragma once

#include <cstring>
#include "zigzag_task.h"

namespace cleaner {

// 在安全與任務更新之後取得快照。安全停止的顯示優先於任務完成。
// 回傳固定字串，不配置動態記憶體，也不改變任何控制狀態。
inline const char* robot_status_text(const SafetyOutput& safety, ZigzagPhase phase) {
  switch (safety.state) {
    case SafetyState::emergency_stop:
      switch (safety.reason) {
        case StopReason::user: return "estop:user";
        case StopReason::fall: return "estop:fall";
        case StopReason::stall: return "estop:stall";
        case StopReason::battery_critical: return "estop:battery_critical";
        case StopReason::sensor_fail: return "estop:sensor_fail";
        case StopReason::timeout: return "estop:timeout";
        case StopReason::watchdog: return "estop:watchdog";
        default: return "estop:unknown";
      }
    case SafetyState::protective_stop:
      switch (safety.reason) {
        case StopReason::link_lost: return "pstop:link_lost";
        case StopReason::wall: return "pstop:wall";
        case StopReason::cmd_vel_timeout: return "pstop:cmd_vel_timeout";
        case StopReason::battery_low: return "pstop:battery_low";
        case StopReason::not_ready: return "pstop:not_ready";
        default: return "pstop:unknown";
      }
    case SafetyState::idle:
    case SafetyState::enabled:
      break;
    default:
      return "error:invalid_status";
  }
  switch (phase) {
    case ZigzagPhase::idle: return "idle";
    case ZigzagPhase::cleaning:
    case ZigzagPhase::changing_lane: return "cleaning";
    case ZigzagPhase::done: return "done";
    case ZigzagPhase::interrupted: return "interrupted";
    default: return "error:invalid_status";
  }
}

struct StatusConfig {
  uint32_t period_ms = 100;  // 平時 10 Hz；0 代表只回報狀態改變。
};

struct StatusReport {
  const char* text;
  bool publish_due;
};

class StatusReporter {
 public:
  explicit StatusReporter(StatusConfig config = {}) : config_(config) {}

  // 此處只決定本輪是否應發送，不執行 I/O。狀態改變立即回報，
  // 不受平時週期限制；排程延遲只回報一筆，不補發過去的訊息。
  StatusReport update(uint64_t now_ms, const SafetyOutput& safety, ZigzagPhase phase) {
    const char* text = robot_status_text(safety, phase);
    const bool changed = !seen_ || std::strcmp(text, last_text_) != 0;
    const bool reversed = seen_ && now_ms < previous_tick_ms_;
    const bool due = changed || reversed ||
        (config_.period_ms && now_ms - last_report_ms_ >= config_.period_ms);
    previous_tick_ms_ = now_ms;
    seen_ = true;
    if (due) {
      last_report_ms_ = now_ms;
      last_text_ = text;
    }
    return {text, due};
  }

 private:
  StatusConfig config_;
  const char* last_text_ = "";
  uint64_t previous_tick_ms_ = 0, last_report_ms_ = 0;
  bool seen_ = false;
};

}  // namespace cleaner
