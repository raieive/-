#pragma once

#include <cstdint>

namespace cleaner {

struct SprayConfig {
  bool enabled = false;
  uint32_t interval_ms = 3000;  // 相鄰兩次開始噴水的間隔。
  uint32_t pulse_ms = 0;       // 待實測；0 代表尚未校正，禁止開泵。
};

struct SprayInputs {
  bool requested = false;          // 清潔任務要求啟用間歇噴水。
  bool cleaning_straight = false;  // 僅清潔直行為 true，轉彎、停止、手動均為 false。
  bool safety_clear = false;       // 由安全管理器提供；急停／保護停止時為 false。
  bool sensors_ok = false;
  bool link_ok = false;
  bool water_available = false;    // 後續接估算水量；未確認時為 false。
};

// 無 SDK／GPIO 相依的控制核心。update() 的回傳值是「本輪希望的泵狀態」，
// 未來由硬體介面同輪寫 GP17；本類別不代表水泵實際通電或已噴出水。
class SprayController {
 public:
  explicit SprayController(SprayConfig config = {}) : config_(config) {}

  // 呼叫端使用 Pico 的單調遞增毫秒時鐘。每輪都必須呼叫，包括急停與斷線時。
  // 不含 sleep／等待迴圈。長時間未呼叫無法自行關閉實體泵，須由安全層保護。
  bool update(uint64_t now_ms, const SprayInputs& inputs) {
    if (have_time_ && now_ms < last_update_ms_) {
      stop();  // 時間倒退時捨棄舊排程，不沿用可能錯誤的期限。
      have_time_ = false;
      return false;
    }
    have_time_ = true;
    last_update_ms_ = now_ms;
    if (!valid_config() || !inputs.requested || !inputs.cleaning_straight ||
        !inputs.safety_clear || !inputs.sensors_ok || !inputs.link_ok ||
        !inputs.water_available) {
      stop();
      return false;
    }
    if (!cycle_active_) {
      cycle_active_ = true;
      cycle_start_ms_ = now_ms;
      return false;  // 每次重新允許噴水，先等完整間隔，避免轉彎後立即補噴。
    }
    if (pump_on_) {
      if (now_ms - pulse_start_ms_ >= config_.pulse_ms) {
        pump_on_ = false;
        // 若迴圈落後超過整個週期，不補噴漏掉的脈衝。
        if (now_ms - cycle_start_ms_ >= config_.interval_ms) cycle_start_ms_ = now_ms;
      }
      return pump_on_;
    }
    if (now_ms - cycle_start_ms_ >= config_.interval_ms) {
      pump_on_ = true;
      pulse_start_ms_ = now_ms;
      cycle_start_ms_ = now_ms;
    }
    return pump_on_;
  }

  // 取消任務、切換模式時可額外呼叫。呼叫端仍須立即將 GPIO 寫為低電位。
  void stop() {
    pump_on_ = false;
    cycle_active_ = false;
  }

  bool pump_on() const { return pump_on_; }

 private:
  bool valid_config() const {
    return config_.enabled && config_.interval_ms > 0 && config_.pulse_ms > 0 &&
        config_.pulse_ms < config_.interval_ms;
  }

  SprayConfig config_;
  bool cycle_active_ = false;
  bool pump_on_ = false;
  bool have_time_ = false;
  uint64_t last_update_ms_ = 0;
  uint64_t cycle_start_ms_ = 0;
  uint64_t pulse_start_ms_ = 0;
};

}  // namespace cleaner
