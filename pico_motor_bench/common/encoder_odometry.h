#pragma once

#include "lane_change.h"  // 共用清潔與換排的 TravelSample 介面。

namespace cleaner {

struct EncoderCalibration {
  // 每計數前進毫米數包含實測極性，四通道各自校正。
  std::array<double, 4> signed_mm_per_count{};
  uint32_t max_counts_per_second = 0;
  uint32_t max_gap_ms = 0;
};

// 每次輸入同一輪完整讀取的四組 32 位元累計編碼值，順序 M1 到 M4。
// 第一組只建立基準。任何無效讀數會中斷本次里程工作階段。
class EncoderOdometry {
 public:
  explicit EncoderOdometry(EncoderCalibration calibration) : calibration_(calibration) {}

  TravelSample update(const std::array<uint32_t, 4>& counts, uint64_t time_ms,
                      bool complete_read) {
    if (fault_ || !complete_read) return invalidate(time_ms);
    if (!started_) {
      if (!calibration_.max_counts_per_second || !calibration_.max_gap_ms)
        return invalidate(time_ms);
      for (const double scale : calibration_.signed_mm_per_count)
        if (!std::isfinite(scale) || scale == 0) return invalidate(time_ms);
      started_ = true;
    } else {
      if (time_ms < last_ms_ || time_ms - last_ms_ > calibration_.max_gap_ms)
        return invalidate(time_ms);
      const uint64_t elapsed = time_ms - last_ms_;
      // 允許計數器量化到整數，兩次取樣間必須能辨認回繞的方向。
      const uint64_t product = elapsed * calibration_.max_counts_per_second;
      const uint64_t limit = product / 1000 + (product % 1000 != 0);
      if (limit >= (uint64_t{1} << 31)) return invalidate(time_ms);
      double forward = 0;
      for (unsigned i = 0; i < counts.size(); ++i) {
        const uint32_t raw = counts[i] - last_counts_[i];
        const int64_t delta = raw <= 0x7fffffffU ? static_cast<int64_t>(raw) :
            static_cast<int64_t>(raw) - (int64_t{1} << 32);
        if (delta > static_cast<int64_t>(limit) || delta < -static_cast<int64_t>(limit))
          return invalidate(time_ms);
        // 左右各兩顆，四個行程取平均即為估算的車體中心縱向行程。
        forward += delta * calibration_.signed_mm_per_count[i] * 0.25;
      }
      if (!std::isfinite(distance_mm_ + forward)) return invalidate(time_ms);
      distance_mm_ += forward;
    }
    last_counts_ = counts;
    last_ms_ = time_ms;
    return {true, distance_mm_, time_ms};
  }

 private:
  TravelSample invalidate(uint64_t time_ms) {
    fault_ = true;
    return {false, distance_mm_, time_ms};
  }
  EncoderCalibration calibration_;
  std::array<uint32_t, 4> last_counts_{};
  uint64_t last_ms_ = 0;
  double distance_mm_ = 0;
  bool started_ = false;
  bool fault_ = false;
};
}  // namespace cleaner
