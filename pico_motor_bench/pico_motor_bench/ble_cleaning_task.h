#pragma once

#include <cstdint>

namespace cleaner {

// 9～15 為 ToF＋時間 Z 字模式（TimedCleaningTask）新增，只加在最後，原編號不變。
enum class BleCleaningPhase : uint8_t { idle, straight, right, check_right, left, check_left,
                                       blocked, complete, fault,
                                       shift, second_right, second_left, check_second,
                                       around, check_around, transit };
enum class BleCleaningMotion { stop, forward, right, left };

class BleCleaningTask {
 public:
  static constexpr unsigned max_segments = 64;

  bool start(unsigned segments, bool calibrated, uint64_t now) {
    if (!calibrated || segments == 0 || segments > max_segments) return false;
    *this = BleCleaningTask{};
    planned = segments;
    enter(BleCleaningPhase::straight, now, 0);
    return true;
  }

  BleCleaningMotion step(uint64_t now, double distance, float heading,
                         unsigned front_mm, bool sweep_clear, bool stopped) {
    using Phase = BleCleaningPhase;
    using Motion = BleCleaningMotion;
    switch (phase) {
      case Phase::straight:
        if (!front_mm || now - since_ >= 180000) break;
        if (front_mm <= 200) enter(Phase::right, now, heading);
        else if (distance - origin_ >= 200) {
          ++completed;
          enter(completed == planned ? Phase::complete : Phase::straight, now, distance);
          if (phase == Phase::straight) return Motion::forward;
        } else return Motion::forward;
        return Motion::stop;
      case Phase::right:
      case Phase::left: {
        if (!sweep_clear || now - since_ >= 120000) break;
        const bool right = phase == Phase::right;
        if (right ? origin_ - heading >= 90 : heading - origin_ >= 180) {
          enter(right ? Phase::check_right : Phase::check_left, now, 0);
          return Motion::stop;
        }
        return right ? Motion::right : Motion::left;
      }
      case Phase::check_right:
      case Phase::check_left:
        // Wait for a new range after the stop, beyond the previous sample's freshness window.
        if (now - since_ < 240) return Motion::stop;
        if (!stopped || !front_mm) break;
        if (front_mm > 200) enter(Phase::straight, now, distance);
        else if (phase == Phase::check_right) enter(Phase::left, now, heading);
        else enter(Phase::blocked, now, 0);
        return Motion::stop;
      default:
        return Motion::stop;
    }
    phase = Phase::fault;
    return Motion::stop;
  }

  bool resume(uint64_t now, double distance, unsigned front_mm, bool stopped) {
    if (phase != BleCleaningPhase::blocked || front_mm <= 200 || !stopped) return false;
    enter(BleCleaningPhase::straight, now, distance);
    return true;
  }

  bool spray(uint64_t now, double distance) {
    if (!moving_since_) {
      if (distance <= origin_) return false;
      moving_since_ = now;
    }
    const auto elapsed = now - moving_since_;
    return elapsed >= 1000 && (elapsed - 1000) % 4000 < 2000;
  }

  BleCleaningPhase phase = BleCleaningPhase::idle;
  unsigned planned = 0;
  unsigned completed = 0;

 private:
  void enter(BleCleaningPhase next, uint64_t now, double origin) {
    const bool continuous = phase == BleCleaningPhase::straight && next == phase;
    if (!continuous) moving_since_ = 0;
    phase = next;
    since_ = now;
    origin_ = origin;
  }

  uint64_t since_ = 0;
  uint64_t moving_since_ = 0;
  double origin_ = 0;
};

}  // namespace cleaner
