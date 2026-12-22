#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace cleaner {

// 車體方向索引，由硬體設定表對應各顆 ToF 的 XSHUT。
enum class SensorDirection : std::size_t { front, back, left, right };
enum class RangeStatus { valid, out_of_range, invalid_range, timeout, bus_error, not_ready };
enum class Clearance { unknown, blocked, clear };

struct SensorMonitorConfig {
  uint32_t stale_after_ms = 250;  // 暫定，需依實際讀取排程驗證。
  uint32_t failure_limit = 10;    // 每次實際讀取失敗累計，不是每輪主迴圈累計。
  uint16_t stop_distance_mm = 30; // 原安全規格門檻，仍需實測停止距離。
};

struct ImuSample {
  // 後續 MPU6050 驅動須依量程設定換算；此處不接受未換算的原始計數。
  std::array<float, 3> acceleration_g{};
  std::array<float, 3> angular_velocity_dps{};
};

struct SensorSummary {
  bool sensors_ok = false;     // 五個裝置有新鮮、成功的回覆，不等於四方向距離皆可用。
  bool sensor_failed = false; // 任一裝置連續讀取失敗已達門檻。
  std::array<bool, 4> distance_valid{};
  std::array<uint16_t, 4> distance_mm{};
  bool imu_valid = false;
  ImuSample imu{};
  uint64_t imu_sample_ms = 0;  // 原始讀取時間，供角速度積分使用。
};

class SensorMonitor {
 public:
  explicit SensorMonitor(SensorMonitorConfig config = {}) : config_(config) {}

  bool report_range(SensorDirection direction, RangeStatus status,
                    uint16_t distance_mm, uint64_t now_ms) {
    const auto index = static_cast<std::size_t>(direction);
    if (index >= ranges_.size()) return false;
    auto& range = ranges_[index];
    // 尚未完成一次量測，不應製造新鮮資料或累加失敗次數。
    if (status == RangeStatus::not_ready) return true;
    const bool communication_ok = status == RangeStatus::valid ||
        status == RangeStatus::out_of_range || status == RangeStatus::invalid_range;
    if (!record(range.health, communication_ok, now_ms)) return false;
    range.known = communication_ok && status == RangeStatus::valid && distance_mm > 0;
    range.distance_mm = range.known ? distance_mm : 0;
    return true;
  }

  bool report_imu(bool read_ok, const ImuSample& sample, uint64_t now_ms) {
    bool finite = true;
    for (float value : sample.acceleration_g) finite = finite && std::isfinite(value);
    for (float value : sample.angular_velocity_dps) finite = finite && std::isfinite(value);
    const bool ok = read_ok && finite;
    if (!record(imu_health_, ok, now_ms)) return false;
    if (ok) imu_sample_ = sample;
    return true;
  }

  SensorSummary summary(uint64_t now_ms) const {
    SensorSummary result;
    if (!valid_config()) return result;
    result.imu_valid = fresh(imu_health_, now_ms);
    result.sensors_ok = result.imu_valid;
    result.sensor_failed = imu_health_.failures >= config_.failure_limit;
    if (result.imu_valid) {
      result.imu = imu_sample_;
      result.imu_sample_ms = imu_health_.time_ms;
    }
    for (std::size_t index = 0; index < ranges_.size(); ++index) {
      const auto& range = ranges_[index];
      const bool healthy = fresh(range.health, now_ms);
      result.sensors_ok = result.sensors_ok && healthy;
      result.sensor_failed = result.sensor_failed || range.health.failures >= config_.failure_limit;
      result.distance_valid[index] = healthy && range.known;
      if (result.distance_valid[index]) result.distance_mm[index] = range.distance_mm;
    }
    return result;
  }

  Clearance clearance(SensorDirection direction, uint64_t now_ms) const {
    const auto index = static_cast<std::size_t>(direction);
    if (index >= ranges_.size()) return Clearance::unknown;
    const auto data = summary(now_ms);
    if (!data.distance_valid[index]) return Clearance::unknown;
    return data.distance_mm[index] < config_.stop_distance_mm ?
        Clearance::blocked : Clearance::clear;
  }

 private:
  struct Health {
    bool seen = false;
    bool last_ok = false;
    uint64_t time_ms = 0;
    uint32_t failures = 0;
  };
  struct RangeRecord {
    Health health;
    bool known = false;
    uint16_t distance_mm = 0;
  };

  bool valid_config() const {
    return config_.stale_after_ms > 0 && config_.failure_limit > 0 &&
        config_.stop_distance_mm > 0;
  }

  bool record(Health& health, bool ok, uint64_t now_ms) {
    // 舊封包不能覆蓋新資料，也不能清除之後已發生的故障。
    if (health.seen && now_ms < health.time_ms) return false;
    health.seen = true;
    health.last_ok = ok;
    health.time_ms = now_ms;
    if (ok) health.failures = 0;
    else if (health.failures < config_.failure_limit) ++health.failures;
    return true;
  }

  bool fresh(const Health& health, uint64_t now_ms) const {
    return health.seen && health.last_ok && now_ms >= health.time_ms &&
        now_ms - health.time_ms <= config_.stale_after_ms;
  }

  SensorMonitorConfig config_;
  std::array<RangeRecord, 4> ranges_{};
  Health imu_health_;
  ImuSample imu_sample_;
};

}  // namespace cleaner
