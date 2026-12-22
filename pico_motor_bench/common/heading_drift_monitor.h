#pragma once

#include "quarter_turn.h"

namespace cleaner {

struct HeadingDriftConfig {
  float max_change_degrees = 30;
  uint32_t window_ms = 1000;
  uint32_t max_age_ms = 100;
  uint32_t max_gap_ms = 100;
};

struct HeadingDriftResult {
  bool valid;
  bool fall_detected;
};

// 只在已施加直行輸出的區段比較連續相對角度，使用固定大小陣列。
// 角度必須已展開，不能直接使用會在正負 180 度跳變的偏航值。
class HeadingDriftMonitor {
 public:
  explicit HeadingDriftMonitor(HeadingDriftConfig config = {}) : config_(config) {}

  HeadingDriftResult update(uint64_t now_ms, TurnHeading heading, bool straight) {
    const bool reversed = tick_seen_ && now_ms < previous_tick_ms_;
    tick_seen_ = true;
    previous_tick_ms_ = now_ms;
    if (reversed || !std::isfinite(config_.max_change_degrees) ||
        config_.max_change_degrees <= 0 || !config_.window_ms ||
        !config_.max_age_ms || !config_.max_gap_ms) return invalid();
    if (!straight) {
      // 清除上一段直行歷史，但保留切換邊界的有效角度。
      // 下一輪剛開始直走時，就能檢查第一個取樣間隔的偏轉。
      clear();
      if (heading.valid && std::isfinite(heading.degrees) && heading.sample_ms <= now_ms &&
          now_ms - heading.sample_ms <= config_.max_age_ms) {
        samples_[0] = heading;
        size_ = 1;
      }
      return {true, false};
    }
    if (!heading.valid || !std::isfinite(heading.degrees) || heading.sample_ms > now_ms ||
        now_ms - heading.sample_ms > config_.max_age_ms) return invalid();

    bool new_sample = true;
    if (size_) {
      const auto& previous = samples_[(head_ + size_ - 1) % samples_.size()];
      if (heading.sample_ms < previous.sample_ms ||
          heading.sample_ms - previous.sample_ms > config_.max_gap_ms ||
          (heading.sample_ms == previous.sample_ms && heading.degrees != previous.degrees))
        return invalid();
      new_sample = heading.sample_ms != previous.sample_ms;
    }
    while (size_ && heading.sample_ms - samples_[head_].sample_ms > config_.window_ms) {
      head_ = (head_ + 1) % samples_.size();
      --size_;
    }
    if (new_sample) {
      // 20 ms 取樣在 1 秒視窗內只需 51 筆。排程太密造成滿載時，
      // 回報無效，不能悄悄丟棄仍在視窗內的資料而漏掉異常。
      if (size_ == samples_.size()) return invalid();
      samples_[(head_ + size_) % samples_.size()] = heading;
      ++size_;
    }
    bool drifted = false;
    for (std::size_t index = 0; index < size_; ++index) {
      const auto& previous = samples_[(head_ + index) % samples_.size()];
      const double delta = static_cast<double>(heading.degrees) - previous.degrees;
      drifted = drifted || std::abs(delta) > config_.max_change_degrees;
    }
    return {true, drifted};
  }

 private:
  void clear() { head_ = size_ = 0; }
  HeadingDriftResult invalid() {
    clear();
    return {false, false};
  }
  HeadingDriftConfig config_;
  std::array<TurnHeading, 64> samples_{};
  std::size_t head_ = 0, size_ = 0;
  uint64_t previous_tick_ms_ = 0;
  bool tick_seen_ = false;
};

}  // namespace cleaner
