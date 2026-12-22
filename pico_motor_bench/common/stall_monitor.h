#pragma once

#include "../pico_motor_bench/motor_protocol.h"

namespace cleaner {

struct StallResult {
  bool feedback_valid;
  uint8_t stalled_mask;  // bit 0～3 分別對應 M1～M4。
};

class StallMonitor {
 public:
  explicit StallMonitor(uint32_t timeout_ms = 1500) : timeout_ms_(timeout_ms) {}

  // applied 是上一筆取樣到這一筆之間持續送出的 SPEED 封包。
  // 每次完整取樣後呼叫，並在改變驅動指令的控制週期取樣。
  StallResult update(uint64_t now, const motor::Packet& applied,
                     const std::array<uint32_t,4>& counts, bool complete) {
    if (!timeout_ms_ || !complete || applied[0] != static_cast<uint8_t>(motor::Mode::speed) ||
        (seen_ && now < previous_ms_)) {
      seen_ = false;
      return {false,0};
    }
    uint8_t mask = 0;
    for (unsigned i = 0; i < counts.size(); ++i) {
      const bool moving = applied[1 + 2*i] != 0 || applied[2 + 2*i] != 0;
      if (!seen_ || !moving || counts[i] != previous_[i]) last_progress_[i] = now;
      else if (now - last_progress_[i] >= timeout_ms_) mask |= static_cast<uint8_t>(1u << i);
    }
    previous_ = counts;
    previous_ms_ = now;
    seen_ = true;
    return {true, mask};
  }

 private:
  uint32_t timeout_ms_;
  std::array<uint64_t,4> last_progress_{};
  std::array<uint32_t,4> previous_{};
  uint64_t previous_ms_ = 0;
  bool seen_ = false;
};
}  // namespace cleaner
