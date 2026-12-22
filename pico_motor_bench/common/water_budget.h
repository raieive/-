#pragma once
#include <cstdint>

namespace cleaner {

struct WaterCalibration {
  uint32_t capacity_ml = 0;
  uint32_t flow_ul_per_second = 0;  // 由短噴實驗換算的平均流量。
};

// 放在泵輸出的最後一層，每輪（含關泵及急停）皆呼叫一次。
class WaterBudget {
 public:
  explicit WaterBudget(WaterCalibration calibration) : calibration_(calibration) {}

  bool confirm_full(uint64_t now) {
    if (pump_on_ || !calibration_.capacity_ml || !calibration_.flow_ul_per_second)
      return false;
    confirmed_ = true;
    used_nl_ = 0;
    last_ms_ = now;
    return true;
  }

  bool available() const {
    // 1 mL = 1,000,000 nL。使用整數比較可精確判斷容量的 90％。
    return confirmed_ && used_nl_ < uint64_t{calibration_.capacity_ml} * 900000;
  }

  uint64_t used_nl() const { return used_nl_; }

  bool limit_pump(uint64_t now, bool requested) {
    if (now < last_ms_) confirmed_ = false;
    if (confirmed_ && pump_on_) {
      const uint64_t elapsed = now - last_ms_;
      const uint64_t capacity = uint64_t{calibration_.capacity_ml} * 1000000;
      // µL/s × ms = nL。依上一次送出的開泵狀態計算整段經過時間。
      const auto flow = calibration_.flow_ul_per_second;
      if (elapsed > (capacity - used_nl_) / flow) used_nl_ = capacity;
      else used_nl_ += elapsed * flow;
    }
    last_ms_ = now;
    pump_on_ = available() && requested;
    return pump_on_;
  }

 private:
  WaterCalibration calibration_;
  uint64_t used_nl_ = 0, last_ms_ = 0;
  bool confirmed_ = false, pump_on_ = false;
};
}  // namespace cleaner
