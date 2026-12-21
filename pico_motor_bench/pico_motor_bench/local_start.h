#pragma once

#include <cstdint>

namespace cleaner {
// 先穩定放開，再按住兩秒並放開。開機時按住和接點彈跳都不能啟動。
class LocalStart {
 public:
  void inhibit(uint64_t now) { *this = LocalStart{}; changed_at_ = now; }

  bool update(uint64_t now, bool pressed) {
    if (pressed != raw_) {
      raw_ = pressed;
      changed_at_ = now;
    }
    if (now - changed_at_ < 40) return false;
    if (!qualified_) {
      qualified_ = !raw_;
      return false;
    }
    if (raw_ == held_) return false;
    held_ = raw_;
    if (held_) {
      pressed_at_ = changed_at_;
      return false;
    }
    return changed_at_ - pressed_at_ >= 2000;
  }

 private:
  uint64_t changed_at_ = 0;
  uint64_t pressed_at_ = 0;
  bool raw_ = false;
  bool held_ = false;
  bool qualified_ = false;
};
}  // namespace cleaner
