#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include "safety_controller.h"
#include "../pico_motor_bench/motor_protocol.h"

namespace cleaner {

struct TurnConfig {
  std::array<int, 4> forward_sign{};  // 各通道使履帶向前的符號，待校正。
  int raw_speed = 0;
  uint32_t timeout_ms = 0;
  uint32_t max_sample_age_ms = 0;
  bool allow_inactive_channels = false;
};

struct TurnHeading {
  // 由姿態層提供連續角度，左轉為正，跨過 ±180 度時須已展開。
  bool valid = false;
  float degrees = 0;
  uint64_t sample_ms = 0;
};

enum class TurnCommand { tick, left, right, cancel };
enum class TurnState { idle, turning, complete, interrupted, timeout };
struct TurnOutput {
  TurnState state;
  motor::Packet motors;
  bool pump_on = false;
};

// 執行一次原地四分之一圈轉向。每輪都需要當輪的安全授權與轉動空間判斷。
class QuarterTurn {
 public:
  explicit QuarterTurn(TurnConfig config) : config_(config) {}

  TurnOutput step(uint64_t now, TurnHeading heading, const SafetyOutput& safety,
                  bool sweep_clear, TurnCommand command = TurnCommand::tick) {
    if (command == TurnCommand::cancel) return halt(TurnState::interrupted);
    const bool active = state_ == TurnState::turning;
    if (!active && command == TurnCommand::tick) return halt(state_);
    if (!safety.motion_allowed || !sweep_clear || !heading.valid ||
        !std::isfinite(heading.degrees) || heading.sample_ms > now ||
        now - heading.sample_ms > config_.max_sample_age_ms) {
      return halt(TurnState::interrupted);
    }
    if (!active) {
      if (!configured()) return halt(TurnState::interrupted);
      left_ = command == TurnCommand::left;
      start_ms_ = now;
      start_degrees_ = heading.degrees;
      epoch_ = safety.cancellation_epoch;
      state_ = TurnState::turning;
    } else {
      // 急停事件即使已被 reset，也必須取消舊動作。重複啟動不重設期限。
      if (epoch_ != safety.cancellation_epoch || now < previous_tick_ ||
          heading.sample_ms < previous_heading_.sample_ms ||
          (heading.sample_ms == previous_heading_.sample_ms &&
           heading.degrees != previous_heading_.degrees)) {
        return halt(TurnState::interrupted);
      }
      if (now - start_ms_ >= config_.timeout_ms) return halt(TurnState::timeout);
      const float progress = (heading.degrees - start_degrees_) * (left_ ? 1 : -1);
      if (progress >= 90.0f) return halt(TurnState::complete);
    }
    previous_tick_ = now;
    previous_heading_ = heading;
    std::array<int, 4> speeds{};
    for (unsigned i = 0; i < speeds.size(); ++i) {
      const bool left_track = i < 2;  // M1、M2 在左，M3、M4 在右。
      const int track_direction = left_track == left_ ? -1 : 1;
      speeds[i] = track_direction * config_.forward_sign[i] * config_.raw_speed;
    }
    motor::Packet packet{};
    if (!motor::encode(motor::Mode::speed, speeds, packet)) return halt(TurnState::interrupted);
    return {state_, packet, false};
  }

 private:
  bool configured() const {
    if (config_.raw_speed <= 0 || config_.raw_speed > 1000 ||
        config_.timeout_ms == 0 || config_.max_sample_age_ms == 0) return false;
    bool left = false, right = false;
    for (unsigned i = 0; i < config_.forward_sign.size(); ++i) {
      const int sign = config_.forward_sign[i];
      if (sign < -1 || sign > 1 || (sign == 0 && !config_.allow_inactive_channels))
        return false;
      if (sign != 0) (i < 2 ? left : right) = true;
    }
    return left && right;
  }

  TurnOutput halt(TurnState state) {
    state_ = state;
    return {state_, motor::Packet{static_cast<uint8_t>(motor::Mode::speed)}, false};
  }

  TurnConfig config_;
  TurnState state_ = TurnState::idle;
  bool left_ = false;
  uint64_t start_ms_ = 0;
  uint64_t previous_tick_ = 0;
  uint64_t epoch_ = 0;
  float start_degrees_ = 0;
  TurnHeading previous_heading_{};
};

}  // namespace cleaner
