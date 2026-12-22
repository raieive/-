#pragma once

#include <cstdint>
#include "safety_controller.h"

namespace cleaner {

struct BatteryConfig {
  // GP26，20 kΩ 上臂與 10 kΩ 下臂。滿刻度等效電池電壓為參考電壓的三倍。
  uint32_t full_scale_mv = 9900;
  uint32_t missing_mv = 1000;
  uint32_t critical_mv = 6400;
  uint32_t low_mv = 6600;
  uint32_t max_age_ms = 0;  // 依 ADC 取樣排程設定。
};

class BatteryMonitor {
 public:
  explicit BatteryMonitor(BatteryConfig config) : config_(config) {}

  // 每次完成一次取樣時登記。若資料失效，之前的電壓不能繼續授權。
  void report(uint16_t raw, uint64_t stamp, bool success) {
    if (seen_ && stamp < stamp_) {
      valid_ = false;
      return;
    }
    stamp_ = stamp;
    seen_ = true;
    scaled_ = static_cast<uint64_t>(raw) * config_.full_scale_mv;
    valid_ = success && raw < 4095 && config_.max_age_ms &&
        config_.missing_mv < config_.critical_mv && config_.critical_mv < config_.low_mv &&
        config_.low_mv < config_.full_scale_mv && scaled_ > threshold(config_.missing_mv);
    if (valid_ && scaled_ < threshold(config_.low_mv)) low_pending_ = true;
  }

  // continuing_row 只在已啟動的一列尚未到終點時為 true。換排及列終點皆為 false。
  void apply(uint64_t now, bool continuing_row, SafetyInputs& inputs) const {
    inputs.battery_valid = fresh(now);
    inputs.battery_critical = inputs.battery_valid && scaled_ < threshold(config_.critical_mv);
    inputs.battery_ready = inputs.battery_valid && !low_pending_ && scaled_ > threshold(config_.low_mv);
    inputs.low_battery_stop_due = low_pending_ && !continuing_row;
  }

  // 低電量曾出現時，即使卸載後電壓回升，也要停機並明確確認充電。
  bool confirm_charged(uint64_t now, SafetyState state) {
    if (state == SafetyState::enabled || !fresh(now) || scaled_ <= threshold(config_.low_mv))
      return false;
    low_pending_ = false;
    return true;
  }

  // 供狀態顯示使用。控制判斷使用未四捨五入的分數，避免邊界誤判。
  bool millivolts(uint64_t now, uint32_t& mv) const {
    if (!fresh(now)) return false;
    mv = static_cast<uint32_t>((scaled_ + 2047) / 4095);
    return true;
  }

 private:
  static uint64_t threshold(uint32_t mv) { return uint64_t{4095} * mv; }
  bool fresh(uint64_t now) const {
    return valid_ && now >= stamp_ && now - stamp_ <= config_.max_age_ms;
  }
  BatteryConfig config_;
  uint64_t scaled_ = 0, stamp_ = 0;
  bool valid_ = false, seen_ = false, low_pending_ = false;
};
}  // namespace cleaner
