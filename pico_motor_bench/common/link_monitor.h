#pragma once

#include <cstdint>

namespace cleaner {

struct LinkConfig {
  uint32_t heartbeat_timeout_ms = 2000;
};

// 只使用 Pico 本機的單調時間；不接受遠端時鐘作為保活依據。
// 本模組判斷連線有效性，停機與重新啟動授權交給 SafetyController。
class LinkMonitor {
 public:
  explicit LinkMonitor(LinkConfig config = {}) : config_(config) {}

  // received 表示本輪確實收到一筆新的保活訊息，不可沿用上輪的 true。
  // transport_ok=false 代表已知斷線／ping 失敗，當輪失效並清除舊心跳。
  bool update(uint64_t now_ms, bool transport_ok, bool received) {
    const bool clock_reversed = clock_seen_ && now_ms < previous_ms_;
    previous_ms_ = now_ms;
    clock_seen_ = true;
    if (!config_.heartbeat_timeout_ms || !transport_ok || clock_reversed) {
      heartbeat_seen_ = false;
      return false;
    }

    // 即使本輪剛好收到遲到心跳，也先回報一次斷線，避免遮蔽逾時事件。
    // 新心跳可供下一輪使用，安全層仍須明確的新命令才能恢復授權。
    const bool expired = heartbeat_seen_ &&
        now_ms - last_heartbeat_ms_ >= config_.heartbeat_timeout_ms;
    if (received) {
      heartbeat_seen_ = true;
      last_heartbeat_ms_ = now_ms;
    }
    return heartbeat_seen_ && !expired &&
        now_ms - last_heartbeat_ms_ < config_.heartbeat_timeout_ms;
  }

 private:
  LinkConfig config_;
  uint64_t previous_ms_ = 0;
  uint64_t last_heartbeat_ms_ = 0;
  bool clock_seen_ = false;
  bool heartbeat_seen_ = false;
};

}  // namespace cleaner
