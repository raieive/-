#pragma once

#include <limits>
#include "quarter_turn.h"
#include "sensor_monitor.h"

namespace cleaner {

struct GyroCalibration {
  unsigned axis = 3;          // 實測與黑板垂直的感測器軸，X/Y/Z 對應 0/1/2。
  int left_positive = 0;      // 左轉為正的軸向修正，填入 1 或 -1。
  float bias_dps = 0;         // 模組靜止時該軸的帶符號角速度偏差。
  float max_rate_dps = 0;     // 機構可接受的校正後角速度上限。
  uint32_t max_gap_ms = 0;
};

class GyroHeading {
 public:
  explicit GyroHeading(GyroCalibration config) : config_(config) {}

  // 每輪傳入 SensorMonitor 的當輪摘要。第一筆有效讀值建立相對零點。
  TurnHeading update(uint64_t now, const SensorSummary& sensors) {
    const auto stamp = sensors.imu_sample_ms;
    if (fault_ || !sensors.imu_valid || config_.axis >= 3 ||
        (config_.left_positive != 1 && config_.left_positive != -1) ||
        !std::isfinite(config_.max_rate_dps) || config_.max_rate_dps <= 0 ||
        !config_.max_gap_ms || stamp > now || now - stamp > config_.max_gap_ms)
      return invalid();
    const double rate = (static_cast<double>(sensors.imu.angular_velocity_dps[config_.axis])
                         - config_.bias_dps) * config_.left_positive;
    if (!std::isfinite(rate) || std::abs(rate) > config_.max_rate_dps) return invalid();
    if (started_) {
      if (now < last_update_ || stamp < last_sample_ || stamp - last_sample_ > config_.max_gap_ms ||
          (stamp == last_sample_ && rate != last_rate_)) return invalid();
      // 同一筆樣本重複查詢時，時間差為零。梯形積分使用感測器實際取樣間隔。
      const double next = degrees_ + (last_rate_ + rate) * 0.5 * ((stamp - last_sample_) / 1000.0);
      if (!std::isfinite(next) || std::abs(next) > std::numeric_limits<float>::max())
        return invalid();
      degrees_ = next;
    }
    started_ = true;
    last_update_ = now;
    last_sample_ = stamp;
    last_rate_ = rate;
    return {true, static_cast<float>(degrees_), stamp};
  }

 private:
  TurnHeading invalid() {
    // 建立零點後發生中斷，須在停機時重新建立估算器，避免跨越缺失樣本補算。
    if (started_) fault_ = true;
    return {false, static_cast<float>(degrees_), last_sample_};
  }
  GyroCalibration config_;
  bool started_ = false;
  bool fault_ = false;
  uint64_t last_update_ = 0, last_sample_ = 0;
  double last_rate_ = 0, degrees_ = 0;
};
}  // namespace cleaner
