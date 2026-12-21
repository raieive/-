#pragma once
#include <array>
#include <cstdint>

// 純狀態邏輯可在電腦測試；真正停止輸出由 main.cpp 執行並檢查結果。
class BenchState {
 public:
  enum class State { locked, ready, running };
  State state() const { return state_; }
  void stop() { state_ = State::locked; }

  // 每次短動作都必須重新 arm。開機、急停、逾時、斷線均回到 locked。
  bool arm(bool hardware_ok, bool profile_ok, bool button_released,
           bool connected, bool stopped_ack, int limit) {
    if (state_ != State::locked || !hardware_ok || !profile_ok ||
        !button_released || !connected || !stopped_ack || limit <= 0 || limit > 1000) {
      return false;
    }
    limit_ = limit;
    state_ = State::ready;
    return true;
  }

  bool jog(int channel, int speed, uint32_t duration_ms, uint64_t now_ms,
           uint32_t max_duration_ms) {
    if (channel < 1 || channel > 4 || !valid_speed(speed)) return false;
    return begin_jog(duration_ms, now_ms, max_duration_ms);
  }

  bool jog_all(const std::array<int, 4>& speeds, uint32_t duration_ms, uint64_t now_ms,
               uint32_t max_duration_ms) {
    for (int speed : speeds) {
      if (!valid_speed(speed)) return false;
    }
    return begin_jog(duration_ms, now_ms, max_duration_ms);
  }

  bool jog_active(const std::array<int, 4>& speeds, uint32_t duration_ms, uint64_t now_ms,
                  uint32_t max_duration_ms) {
    bool active = false;
    for (int speed : speeds) {
      if (speed == 0) continue;
      if (!valid_speed(speed)) return false;
      active = true;
    }
    return active && begin_jog(duration_ms, now_ms, max_duration_ms);
  }

  bool needs_stop(uint64_t now_ms, bool button_released, bool connected) const {
    return state_ != State::locked &&
        (!button_released || !connected ||
         (state_ == State::running && now_ms >= deadline_ms_));
  }

 private:
  bool valid_speed(int speed) const { return speed != 0 && speed >= -limit_ && speed <= limit_; }

  bool begin_jog(uint32_t duration_ms, uint64_t now_ms, uint32_t max_duration_ms) {
    if (state_ != State::ready || duration_ms == 0 || duration_ms > max_duration_ms) return false;
    deadline_ms_ = now_ms + duration_ms;
    state_ = State::running;
    return true;
  }

  State state_ = State::locked;
  int limit_ = 0;
  uint64_t deadline_ms_ = 0;
};
