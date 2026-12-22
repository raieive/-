#pragma once

#include "sensor_monitor.h"

namespace cleaner {

struct PoseConfig {
  unsigned normal_axis = 3;     // 安裝後確認板面法線軸：X/Y/Z 為 0/1/2；3 代表未設定。
  float min_plane_g = 0.5f;     // 依專案安全規格，仍須實測驗證。
  uint32_t max_age_ms = 100;    // 只接受近期 IMU 樣本。
};

struct PoseResult {
  bool valid = false;
  bool on_board = false;        // 只表示姿態條件符合，不代表已確認磁力吸附。
  bool fall_detected = false;
  double plane_acceleration_g = 0;
};

// 使用板面內兩軸的加速度合量，實作安全規格中的低平面重力判斷。
// 偏航異常（直走 1 秒內偏移超過 30 度）由 HeadingDriftMonitor 判斷。
class PoseMonitor {
 public:
  explicit PoseMonitor(PoseConfig config = {}) : config_(config) {}

  // moving 必須來自上一輪實際施加的輸出，不能用本輪已經歸零的需求代替。
  // 無效／過期資料回傳 valid=false、on_board=false，由安全層先保護停止。
  PoseResult update(uint64_t now_ms, const SensorSummary& sensors, bool moving) {
    const bool reversed = seen_ &&
        (now_ms < previous_ms_ || sensors.imu_sample_ms < previous_sample_ms_);
    previous_ms_ = now_ms;
    // 無效樣本不建立新的樣本時間基準。
    if (sensors.imu_valid && sensors.imu_sample_ms <= now_ms) {
      previous_sample_ms_ = sensors.imu_sample_ms;
      seen_ = true;
    }
    if (reversed || config_.normal_axis >= 3 || !config_.max_age_ms ||
        !std::isfinite(config_.min_plane_g) || config_.min_plane_g <= 0 ||
        !sensors.imu_valid || sensors.imu_sample_ms > now_ms ||
        now_ms - sensors.imu_sample_ms > config_.max_age_ms) return {};

    const auto& accel = sensors.imu.acceleration_g;
    for (float value : accel) {
      if (!std::isfinite(value)) return {};
    }
    const unsigned a = (config_.normal_axis + 1) % 3;
    const unsigned b = (config_.normal_axis + 2) % 3;
    const double plane_g = std::hypot(static_cast<double>(accel[a]),
                                      static_cast<double>(accel[b]));
    const bool on_board = plane_g >= config_.min_plane_g;
    return {true, on_board, moving && !on_board, plane_g};
  }

 private:
  PoseConfig config_;
  bool seen_ = false;
  uint64_t previous_ms_ = 0;
  uint64_t previous_sample_ms_ = 0;
};

}  // namespace cleaner
