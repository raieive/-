#pragma once

#include <limits>
#include "safety_controller.h"

namespace cleaner {

// 只管理定位結果的有效生命週期，不執行定位，也不授權馬達。
// 每輪在安全命令處理後、動作處理前呼叫 update。
class LocalizationGate {
 public:
  void update(const SafetyOutput& safety, bool discard_task = false) {
    const bool new_cancel = epoch_seen_ && epoch_ != safety.cancellation_epoch;
    epoch_seen_ = true;
    epoch_ = safety.cancellation_epoch;
    if (discard_task || new_cancel ||
        (safety.state != SafetyState::idle && safety.state != SafetyState::enabled)) {
      invalidate();
    }
  }

  // 只有停止且安全層為 idle 才接受新的定位作業，回傳非零識別值。
  // 開始新定位就撤銷舊結果，避免新作業失敗後仍沿用舊座標。
  uint64_t begin(const SafetyOutput& safety, bool motion_stopped) {
    update(safety);
    if (!motion_stopped || safety.state != SafetyState::idle || exhausted_) return 0;
    invalidate();
    if (exhausted_) return 0;
    pending_ = true;
    return generation_;
  }

  // measured_valid 由定位演算法確認；不能只因收到 home 命令就填 true。
  // 舊作業的遲到回覆、同一結果重播及移動中的結果都不能恢復定位許可。
  bool complete(uint64_t ticket, const SafetyOutput& safety, bool motion_stopped,
                bool measured_valid) {
    update(safety);
    if (!pending_ || !ticket || ticket != generation_) return false;
    pending_ = false;
    if (!motion_stopped || !measured_valid || safety.state != SafetyState::idle) return false;
    localized_ = true;
    return true;
  }

  bool localized() const { return localized_; }

 private:
  void invalidate() {
    localized_ = pending_ = false;
    if (generation_ == std::numeric_limits<uint64_t>::max()) exhausted_ = true;
    else ++generation_;
  }
  uint64_t generation_ = 0, epoch_ = 0;
  bool epoch_seen_ = false, pending_ = false, localized_ = false, exhausted_ = false;
};

}  // namespace cleaner
