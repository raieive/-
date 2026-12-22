#pragma once

#include <cstdint>

namespace cleaner {

enum class SafetyState { idle, enabled, protective_stop, emergency_stop };
enum class StopReason {
  none, user, fall, stall, battery_critical, sensor_fail, timeout, watchdog,
  link_lost, wall, cmd_vel_timeout, battery_low, not_ready
};
enum class ResetResult { ok, not_estopped, button_pressed, active_fault,
                         battery_not_ready, sensors_not_ready, not_on_board };

struct SafetyConfig {
  bool require_battery = true;
  bool require_on_board = true;  // 桌上測試模式才可明確關閉。
};

// 上游感測／動作模組負責讀取硬體、計時及門檻判斷，本核心僅管理狀態。
// *_ok 必須代表資料有效且未過期；不能將未安裝或未讀取視為正常。
struct SafetyInputs {
  bool button_pressed = false;
  bool user_estop = false;
  bool fall_detected = false;
  bool stall_detected = false;
  bool battery_critical = false;
  bool sensor_failed = false;
  bool motion_timed_out = false;
  bool watchdog_restarted = false;
  bool sensors_ok = false;       // 四 ToF + IMU 的有效性由上游彙整。
  bool link_ok = false;
  bool battery_valid = false;
  bool battery_ready = false;    // 達解除／重新啟動門檻，不只高於嚴重低電門檻。
  bool on_board = false;         // 姿態符合運作要求，不代表磁鐵吸附已獲證實。
  bool wall_blocked = false;     // 欲行進方向被擋；安全退離由動作層另行判斷。
  bool cmd_vel_timed_out = false;
  bool low_battery_stop_due = false;  // 已達「本排完成後停止」時機。
  bool water_available = false;
};

struct SafetyOutput {
  SafetyState state;
  StopReason reason;
  bool motion_allowed;
  bool spray_allowed;
  bool cancel_task;
  // 每次新急停遞增；reset 不清零。上游可據此取消佇列、讓 homed 失效，
  // 即使同輪收到 reset，也不遺失先前急停產生的取消事件。
  uint64_t cancellation_epoch;
};

class SafetyController {
 public:
  explicit SafetyController(SafetyConfig config = {}) : config_(config) {}
  SafetyState state() const { return state_; }

  SafetyOutput update(const SafetyInputs& inputs) {
    const StopReason emergency = emergency_reason(inputs);
    if (state_ != SafetyState::emergency_stop && emergency != StopReason::none) {
      state_ = SafetyState::emergency_stop;
      reason_ = emergency;
      ++cancellation_epoch_;
    }
    if (state_ == SafetyState::emergency_stop) return output(inputs);

    const StopReason protection = protective_reason(inputs);
    if (protection != StopReason::none) {
      state_ = SafetyState::protective_stop;
      reason_ = protection;
    } else if (state_ == SafetyState::enabled && !runtime_ready(inputs)) {
      // 未達「連續失敗」急停門檻前，先暫停；恢復資料不會自行恢復舊動作。
      state_ = SafetyState::protective_stop;
      reason_ = StopReason::not_ready;
    }
    return output(inputs);
  }

  // 僅由明確的新啟動／resume／安全新動作命令呼叫，不能每輪自動呼叫。
  // 只是授權動作，不會自動建立或繼續任務。
  bool request_enable(const SafetyInputs& inputs) {
    update(inputs);
    if (state_ == SafetyState::emergency_stop || !runtime_ready(inputs) ||
        protective_reason(inputs) != StopReason::none ||
        (config_.require_battery && !inputs.battery_ready)) return false;
    state_ = SafetyState::enabled;
    reason_ = StopReason::none;
    return true;
  }

  ResetResult request_reset(const SafetyInputs& inputs) {
    update(inputs);
    if (state_ != SafetyState::emergency_stop) return ResetResult::not_estopped;
    if (inputs.button_pressed) return ResetResult::button_pressed;
    if (emergency_reason(inputs) != StopReason::none) return ResetResult::active_fault;
    if (config_.require_battery && (!inputs.battery_valid || !inputs.battery_ready)) {
      return ResetResult::battery_not_ready;
    }
    if (!inputs.sensors_ok) return ResetResult::sensors_not_ready;
    if (config_.require_on_board && !inputs.on_board) return ResetResult::not_on_board;
    state_ = SafetyState::idle;  // 解除後仍不允許馬達／噴水，不恢復任務。
    reason_ = StopReason::none;
    return ResetResult::ok;
  }

  // 一般 stop 不能清除急停鎖定。
  void request_stop() {
    if (state_ != SafetyState::emergency_stop) {
      state_ = SafetyState::idle;
      reason_ = StopReason::none;
    }
  }

  SafetyOutput output(const SafetyInputs& inputs) const {
    const bool allowed = state_ == SafetyState::enabled && runtime_ready(inputs) &&
        emergency_reason(inputs) == StopReason::none &&
        protective_reason(inputs) == StopReason::none;
    return {state_, reason_, allowed, allowed && inputs.water_available,
            state_ == SafetyState::emergency_stop, cancellation_epoch_};
  }

 private:
  StopReason emergency_reason(const SafetyInputs& i) const {
    if (i.button_pressed || i.user_estop) return StopReason::user;
    if (i.fall_detected) return StopReason::fall;
    if (i.stall_detected) return StopReason::stall;
    if (config_.require_battery && i.battery_critical) return StopReason::battery_critical;
    if (i.sensor_failed) return StopReason::sensor_fail;
    if (i.motion_timed_out) return StopReason::timeout;
    if (i.watchdog_restarted) return StopReason::watchdog;
    return StopReason::none;
  }

  StopReason protective_reason(const SafetyInputs& i) const {
    if (!i.link_ok) return StopReason::link_lost;
    if (i.low_battery_stop_due && config_.require_battery) return StopReason::battery_low;
    if (i.wall_blocked) return StopReason::wall;
    if (i.cmd_vel_timed_out) return StopReason::cmd_vel_timeout;
    return StopReason::none;
  }

  bool runtime_ready(const SafetyInputs& i) const {
    return i.sensors_ok && i.link_ok && (!config_.require_battery || i.battery_valid) &&
        (!config_.require_on_board || i.on_board);
  }

  SafetyConfig config_;
  SafetyState state_ = SafetyState::idle;
  StopReason reason_ = StopReason::none;
  uint64_t cancellation_epoch_ = 0;
};

}  // namespace cleaner
