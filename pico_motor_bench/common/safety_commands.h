#pragma once

#include <string_view>
#include "safety_controller.h"

namespace cleaner {

struct SafetyCommandResult {
  bool discard_task = false;       // 呼叫端須取消舊任務、清空動作佇列與定位許可。
  bool status_requested = false;
  const char* reply = "";          // 非空時為 reset 回覆；其餘狀態由 StatusReporter 取得。
  bool water_full_requested = false;
  bool control_command_pending = false;  // estop、stop 或 reset 同輪優先處理。
  bool zigzag_requested = false;
};

inline const char* reset_reply(ResetResult result) {
  switch (result) {
    case ResetResult::ok: return "idle";
    case ResetResult::not_estopped: return "reset_denied:not_estopped";
    case ResetResult::button_pressed: return "reset_denied:button_pressed";
    case ResetResult::active_fault: return "reset_denied:active_fault";
    case ResetResult::battery_not_ready: return "reset_denied:battery_not_ready";
    case ResetResult::sensors_not_ready: return "reset_denied:sensors_not_ready";
    case ResetResult::not_on_board: return "reset_denied:not_on_board";
    default: return "reset_denied:unknown";
  }
}

// 同一控制執行緒先收集本輪命令，再處理一次。使用固定旗標，不堆積命令，
// 並將 estop > stop > reset 的優先順序固定，避免依訊息到達順序解除急停。
class SafetyCommands {
 public:
  bool submit(std::string_view command) {
    if (command.size() > 32) return false;
    while (!command.empty() && space(command.front())) command.remove_prefix(1);
    while (!command.empty() && space(command.back())) command.remove_suffix(1);
    if (command == "estop") estop_ = true;
    else if (command == "stop") stop_ = true;
    else if (command == "reset") reset_ = true;
    else if (command == "status") status_ = true;
    else if (command == "water_full") water_full_ = true;
    else if (command == "zigzag") zigzag_ = true;
    else return false;
    return true;
  }

  // inputs 必須是本輪完整的新鮮安全快照，不可只填入命令欄位。
  // 不呼叫 request_enable，也不建立、恢復或執行任何動作。
  SafetyCommandResult process(SafetyController& safety, SafetyInputs inputs) {
    const bool estop = estop_, stop = stop_, reset = reset_;
    const bool requested = estop_ || stop_ || reset_ || status_ || water_full_ || zigzag_;
    const bool refill = water_full_;
    const bool start = zigzag_;
    estop_ = stop_ = reset_ = status_ = water_full_ = zigzag_ = false;
    inputs.user_estop = inputs.user_estop || estop;
    const auto permission = safety.update(inputs);
    SafetyCommandResult result{permission.cancel_task, requested, ""};
    result.water_full_requested = refill;
    result.control_command_pending = estop || stop || reset;
    result.zigzag_requested = start;
    if (estop) {
      result.discard_task = true;
      if (reset) result.reply = "reset_denied:active_fault";
    } else if (stop) {
      safety.request_stop();  // 不能解除既有急停。
      result.discard_task = true;
      if (reset) result.reply = "reset_denied:stop_pending";
    } else if (reset) {
      const auto outcome = safety.request_reset(inputs);
      result.reply = reset_reply(outcome);
      result.discard_task = result.discard_task || outcome == ResetResult::ok;
    }
    return result;
  }

 private:
  static bool space(char value) {
    return value == ' ' || value == '\t' || value == '\r' || value == '\n';
  }
  bool estop_ = false, stop_ = false, reset_ = false, status_ = false;
  bool water_full_ = false;
  bool zigzag_ = false;
};

}  // namespace cleaner
