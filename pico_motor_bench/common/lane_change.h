#pragma once

#include "quarter_turn.h"
#include "sensor_monitor.h"

namespace cleaner {

enum class LanePhase { idle, first_turn, transfer, second_turn, complete, interrupted, timeout };
struct LaneConfig {
  TurnConfig turn{};
  uint16_t pitch_mm = 0;        // 由有效擦拭寬度、重疊量及實測決定。
  uint16_t clearance_mm = 0;    // 感測器到外緣與停止所需的合計預留距離。
  int transfer_speed = 0;
  uint32_t transfer_timeout_ms = 0;
  uint32_t odometry_max_age_ms = 0;
};
struct TravelSample {
  bool valid = false;
  double forward_mm = 0;        // 有符號累計前進距離，由校正後的里程模組提供。
  uint64_t sample_ms = 0;
};
struct LaneOutput {
  LanePhase phase;
  motor::Packet motors;
  bool pump_on = false;
};

// 每個實例執行一次換排。左右方向以進入本排時的車頭為準。
class LaneChange {
 public:
  explicit LaneChange(LaneConfig config) : config_(config), turn_(config.turn) {}

  LaneOutput step(uint64_t now, TurnHeading heading, TravelSample travel,
                  const SensorMonitor& sensors, const SafetyOutput& safety,
                  bool sweep_clear, TurnCommand command = TurnCommand::tick) {
    if (phase_ == LanePhase::complete || phase_ == LanePhase::interrupted ||
        phase_ == LanePhase::timeout) return stopped();
    if (command == TurnCommand::cancel) return finish(LanePhase::interrupted);
    if (phase_ == LanePhase::idle) {
      if (command == TurnCommand::tick) return stopped();
      if (!config_.pitch_mm || !config_.clearance_mm || !config_.transfer_timeout_ms ||
          !config_.odometry_max_age_ms || config_.transfer_speed < 1 ||
          config_.transfer_speed > 1000) return finish(LanePhase::interrupted);
      direction_ = command;
      epoch_ = safety.cancellation_epoch;
      phase_ = LanePhase::first_turn;
      begin_turn_ = true;
    }
    if (now < last_tick_ || !safety.motion_allowed || epoch_ != safety.cancellation_epoch ||
        !sensors.summary(now).sensors_ok) return finish(LanePhase::interrupted);
    last_tick_ = now;
    if (phase_ == LanePhase::transfer) return transfer(now, travel, sensors);

    const auto part = turn_.step(now, heading, safety, sweep_clear,
                                 begin_turn_ ? direction_ : TurnCommand::tick);
    begin_turn_ = false;
    if (part.state == TurnState::timeout) return finish(LanePhase::timeout);
    if (part.state == TurnState::interrupted) return finish(LanePhase::interrupted);
    if (part.state != TurnState::complete) return {phase_, part.motors, false};
    if (phase_ == LanePhase::second_turn) return finish(LanePhase::complete);
    transfer_start_ = now;
    phase_ = LanePhase::transfer;
    return stopped();  // 前一動作的完成輪先送零。
  }

 private:
  LaneOutput transfer(uint64_t now, TravelSample travel, const SensorMonitor& sensors) {
    if (now - transfer_start_ >= config_.transfer_timeout_ms) return finish(LanePhase::timeout);
    if (!travel.valid || !std::isfinite(travel.forward_mm) || travel.sample_ms < transfer_start_ ||
        travel.sample_ms > now || now - travel.sample_ms > config_.odometry_max_age_ms ||
        (have_origin_ && (travel.sample_ms < previous_.sample_ms ||
         travel.forward_mm < previous_.forward_mm ||
         (travel.sample_ms == previous_.sample_ms && travel.forward_mm != previous_.forward_mm)))) {
      return finish(LanePhase::interrupted);
    }
    if (!have_origin_) {
      origin_mm_ = travel.forward_mm;
      have_origin_ = true;
    }
    previous_ = travel;
    const auto front = static_cast<std::size_t>(SensorDirection::front);
    const auto ranges = sensors.summary(now);
    const double remaining = config_.pitch_mm - (travel.forward_mm - origin_mm_);
    if (!std::isfinite(remaining) || !ranges.distance_valid[front] ||
        sensors.clearance(SensorDirection::front, now) != Clearance::clear ||
        ranges.distance_mm[front] < config_.clearance_mm + (remaining > 0 ? remaining : 0)) {
      return finish(LanePhase::interrupted);
    }
    if (remaining <= 0) {
      phase_ = LanePhase::second_turn;
      begin_turn_ = true;
      return stopped();
    }
    std::array<int, 4> speeds{};
    for (unsigned i = 0; i < speeds.size(); ++i)
      speeds[i] = config_.turn.forward_sign[i] * config_.transfer_speed;
    motor::Packet packet{};
    if (!motor::encode(motor::Mode::speed, speeds, packet)) return finish(LanePhase::interrupted);
    return {phase_, packet, false};
  }
  LaneOutput stopped() const { return {phase_, motor::Packet{6}, false}; }
  LaneOutput finish(LanePhase phase) { phase_ = phase; return stopped(); }

  LaneConfig config_;
  QuarterTurn turn_;
  LanePhase phase_ = LanePhase::idle;
  TurnCommand direction_ = TurnCommand::tick;
  bool begin_turn_ = false;
  bool have_origin_ = false;
  uint64_t epoch_ = 0, last_tick_ = 0, transfer_start_ = 0;
  double origin_mm_ = 0;
  TravelSample previous_{};
};
}  // namespace cleaner
