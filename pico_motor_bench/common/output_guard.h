#pragma once

#include "safety_controller.h"
#include "../pico_motor_bench/motor_protocol.h"

namespace cleaner {

struct OutputReadiness {
  bool hardware_verified = false;
  bool motor_profile_verified = false;
  bool feedback_valid = false;
  bool previous_outputs_confirmed = false;
  bool water_profile_verified = false;
};

struct GuardedOutput {
  motor::Packet motors{static_cast<uint8_t>(motor::Mode::speed)};
  bool pump_on = false;
};

// 清潔任務與硬體輸出之間的純軟體檢查。只放行 SPEED 封包。
// 不寫 I2C/GPIO、不確認設備已停止，也不取代安全狀態的停止鎖定。
inline GuardedOutput guard_outputs(const SafetyOutput& safety,
    const motor::Packet& requested_motors, bool requested_pump,
    const OutputReadiness& ready, bool straight_cleaning = false) {
  if (!ready.hardware_verified || !ready.motor_profile_verified || !ready.feedback_valid ||
      !ready.previous_outputs_confirmed || safety.state != SafetyState::enabled ||
      safety.reason != StopReason::none || safety.cancel_task || !safety.motion_allowed ||
      requested_motors[0] != static_cast<uint8_t>(motor::Mode::speed)) return {};

  bool moving = false;
  for (unsigned channel = 0; channel < 4; ++channel) {
    const int speed = motor::decode_sample(requested_motors[1 + 2*channel],
                                           requested_motors[2 + 2*channel]);
    if (speed < -1000 || speed > 1000) return {};
    moving = moving || speed != 0;
  }
  // 靜止、轉彎及未校正噴水參數時，清潔用泵需求一律關閉。
  return {requested_motors, requested_pump && moving && straight_cleaning &&
      ready.water_profile_verified && safety.spray_allowed};
}

}  // namespace cleaner
