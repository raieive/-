#pragma once

#include "forward_cleaning.h"
#include "lane_change.h"

namespace cleaner {

enum class ZigzagPhase { idle, cleaning, changing_lane, done, interrupted };
struct ZigzagOutput {
  ZigzagPhase phase;
  unsigned completed_rows;
  motor::Packet motors;
  bool pump_on;
};

struct RowDistanceConfig {
  uint32_t length_mm = 0;           // 已規劃的單列可行走長度。
  uint32_t max_speed_mm_per_s = 0;  // 經校正的里程變化上限，含編碼器解析度餘裕。
};

// 一個實例對應一個已定位的局部清潔任務。列終點由定位層依計畫確認。
class ZigzagTask {
 public:
  ZigzagTask(unsigned rows, TurnCommand first_side, uint32_t row_timeout_ms,
             std::array<int, 4> speeds, SprayConfig spray, LaneConfig lane,
             RowDistanceConfig distance = {})
      : rows_(rows), side_(first_side), row_timeout_ms_(row_timeout_ms),
        forward_(speeds, spray, lane.turn.allow_inactive_channels),
        lane_config_(lane), lane_(lane), distance_(distance) {}

  // 每個任務選用同一種終點來源。此入口以每列起點的里程為基準。
  ZigzagOutput step_by_distance(uint64_t now, const SensorMonitor& sensors, SafetyInputs in,
                                SafetyController& safety, TurnHeading heading, TravelSample travel,
                                bool sweep_clear, bool pose_valid, bool start = false) {
    bool at_end = false;
    const bool first = phase_ == ZigzagPhase::idle && start;
    if (first || phase_ == ZigzagPhase::cleaning) {
      const uint32_t max_age = lane_config_.odometry_max_age_ms;
      bool valid = distance_.length_mm && distance_.max_speed_mm_per_s && max_age &&
          travel.valid && std::isfinite(travel.forward_mm) &&
          travel.sample_ms <= now && now - travel.sample_ms <= max_age;
      if (first || new_segment_) {
        // 第二列起只接受上次換排完成時或之後取得的基準。
        valid = valid && (first || travel.sample_ms >= previous_ms_);
        row_origin_mm_ = travel.forward_mm;
      } else if (valid) {
        valid = travel.sample_ms >= last_travel_.sample_ms;
        if (valid) {
          const auto dt = travel.sample_ms - last_travel_.sample_ms;
          const double delta = travel.forward_mm - last_travel_.forward_mm;
          const double limit = distance_.max_speed_mm_per_s * (dt / 1000.0);
          valid = dt <= max_age && delta >= 0 && delta <= limit;
        }
      }
      pose_valid = pose_valid && valid;
      if (valid) {
        last_travel_ = travel;
        at_end = travel.forward_mm - row_origin_mm_ >= distance_.length_mm;
      }
    }
    return step(now, sensors, in, safety, heading, travel, sweep_clear, pose_valid, at_end, start);
  }

  ZigzagOutput step(uint64_t now, const SensorMonitor& sensors, SafetyInputs in,
                    SafetyController& safety, TurnHeading heading, TravelSample travel,
                    bool sweep_clear, bool pose_valid, bool at_row_end, bool start = false) {
    const auto data = sensors.summary(now);
    in.sensors_ok = data.sensors_ok;
    in.sensor_failed |= data.sensor_failed;
    auto permission = safety.update(in);
    if (phase_ == ZigzagPhase::interrupted || phase_ == ZigzagPhase::done) return stopped();
    if (phase_ == ZigzagPhase::idle) {
      if (!start) return stopped();
      if (!rows_ || !row_timeout_ms_ || (side_ != TurnCommand::left && side_ != TurnCommand::right))
        return interrupt(safety);
      phase_ = ZigzagPhase::cleaning;
      epoch_ = permission.cancellation_epoch;
      new_segment_ = true;
    }
    if (!pose_valid || now < previous_ms_ || permission.cancel_task ||
        permission.state == SafetyState::protective_stop ||
        epoch_ != permission.cancellation_epoch) return interrupt(safety);
    previous_ms_ = now;
    if (phase_ == ZigzagPhase::changing_lane) {
      if (new_segment_) {
        if (!safety.request_enable(in)) return interrupt(safety);
        permission = safety.output(in);
      }
      const auto shift = lane_.step(now, heading, travel, sensors, permission, sweep_clear,
                                    new_segment_ ? side_ : TurnCommand::tick);
      new_segment_ = false;
      if (shift.phase == LanePhase::timeout) {
        in.motion_timed_out = true;
        safety.update(in);
        return interrupt(safety);
      }
      if (shift.phase == LanePhase::interrupted) return interrupt(safety);
      if (shift.phase == LanePhase::complete) {
        safety.request_stop();
        side_ = side_ == TurnCommand::left ? TurnCommand::right : TurnCommand::left;
        phase_ = ZigzagPhase::cleaning;
        new_segment_ = true;
      }
      return {phase_, completed_, shift.motors, false};
    }
    const bool starting_row = new_segment_;
    if (starting_row) row_start_ms_ = now;
    if (now - row_start_ms_ >= row_timeout_ms_) in.motion_timed_out = true;
    const auto line = forward_.step(now, sensors, in, safety,
                                    starting_row ? ForwardCommand::start : ForwardCommand::tick);
    new_segment_ = false;
    if (!line.safety.motion_allowed || (starting_row && at_row_end)) return interrupt(safety);
    if (!at_row_end) return {phase_, completed_, line.motors, line.pump_on};
    forward_.step(now, sensors, in, safety, ForwardCommand::stop);
    ++completed_;
    if (completed_ == rows_) {
      phase_ = ZigzagPhase::done;
    } else {
      lane_ = LaneChange(lane_config_);
      phase_ = ZigzagPhase::changing_lane;
      new_segment_ = true;
    }
    return stopped();
  }

 private:
  ZigzagOutput stopped() const { return {phase_, completed_, motor::Packet{6}, false}; }
  ZigzagOutput interrupt(SafetyController& safety) {
    // 保留保護停止與急停的原因，讓上層可查詢並決定下一次任務。
    phase_ = ZigzagPhase::interrupted;
    if (safety.state() == SafetyState::enabled) safety.request_stop();
    return stopped();
  }

  unsigned rows_;
  TurnCommand side_;
  uint32_t row_timeout_ms_;
  ForwardCleaning forward_;
  LaneConfig lane_config_;
  LaneChange lane_;
  ZigzagPhase phase_ = ZigzagPhase::idle;
  unsigned completed_ = 0;
  bool new_segment_ = false;
  uint64_t epoch_ = 0, row_start_ms_ = 0, previous_ms_ = 0;
  RowDistanceConfig distance_;
  double row_origin_mm_ = 0;
  TravelSample last_travel_{};
};
}  // namespace cleaner
