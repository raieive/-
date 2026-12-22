#pragma once

#include <cstdint>
#include "../pico_motor_bench/bench_state.h"
#include "../pico_motor_bench/config.h"

// Pico 在本機判斷逾時，只有本次短轉的遞增心跳可以延長短租約。
class BleM1Pulse {
 public:
  enum class Result : uint8_t { idle, completed, link_lost, lease_expired, estop, bus_error };
  static constexpr uint32_t duration_ms = config::bench_m1_duration_ms;
  static constexpr uint32_t ground_duration_ms = 1500;
  static constexpr uint32_t lease_ms = 85;
  static constexpr std::array<int, 4> forward_pwm{
      -config::bench_m1_duty, -config::bench_m1_duty, -config::bench_m1_duty, -config::bench_m1_duty};
  static constexpr std::array<int, 4> two_forward_pwm{
      -config::bench_m1_duty, 0, -config::bench_m1_duty, 0};
  static constexpr std::array<int, 4> m1_pwm{config::bench_m1_duty, 0, 0, 0};

  bool running() const { return state_.state() == BenchState::State::running; }
  uint64_t started_at() const { return start_; }

  bool start(uint64_t now, bool released, bool linked, bool stop_ack,
             const std::array<int, 4>& duties = m1_pwm, bool ground_run = false) {
    if (ground_run && duties != two_forward_pwm) return false;
    if (!state_.arm(true, true, released, linked, stop_ack, config::bench_m1_duty)) return false;
    const uint32_t duration = ground_run ? ground_duration_ms : duration_ms;
    if (!state_.jog_active(duties, duration, now, duration)) {
      state_.stop();
      return false;
    }
    start_ = now;
    deadline_ = now + duration;
    lease_ = now + lease_ms;
    last_sequence_ = 0;
    return true;
  }

  Result stop_reason(uint64_t now, bool released, bool linked) const {
    if (!running()) return Result::idle;
    if (!released) return Result::estop;
    if (!linked) return Result::link_lost;
    if (now >= lease_ && lease_ < deadline_) return Result::lease_expired;
    return state_.needs_stop(now, true, true) ? Result::completed : Result::idle;
  }

  bool renew(uint64_t now, uint8_t sequence, bool released, bool linked) {
    if (!running() || sequence <= last_sequence_ || stop_reason(now, released, linked) != Result::idle) {
      return false;
    }
    last_sequence_ = sequence;
    lease_ = now + lease_ms;
    return true;
  }

  void stop() { state_.stop(); }

 private:
  BenchState state_;
  uint64_t start_ = 0;
  uint64_t deadline_ = 0;
  uint64_t lease_ = 0;
  uint8_t last_sequence_ = 0;
};
