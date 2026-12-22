#pragma once

#include "sensor_monitor.h"
#include "safety_controller.h"
#include "spray_controller.h"
#include "../pico_motor_bench/motor_protocol.h"

namespace cleaner {

enum class ForwardCommand { tick, start, resume, stop, reset };

struct ForwardOutput {
  SafetyOutput safety;
  motor::Packet motors;
  bool pump_on;
};

// 單段向車頭方向清潔。呼叫端提供已確認正反極性的四通道原始速度。
// 指令是單次事件，每個後續控制週期傳 tick，讓安全層能持續檢查。
class ForwardCleaning {
 public:
  ForwardCleaning(const std::array<int, 4>& forward_speeds, SprayConfig spray_config,
                  bool allow_inactive_channels = false)
      : spray_(spray_config) {
    valid_drive_ = motor::encode(motor::Mode::speed, forward_speeds, drive_packet_);
    bool active = false;
    for (const int speed : forward_speeds) {
      active |= speed != 0;
      if (speed == 0 && !allow_inactive_channels) valid_drive_ = false;
    }
    valid_drive_ &= active;
  }

  ForwardOutput step(uint64_t now_ms, const SensorMonitor& monitor,
                     SafetyInputs inputs, ForwardCommand command = ForwardCommand::tick) {
    return step(now_ms, monitor, inputs, safety_, command);
  }

  // 多段任務共用同一個安全控制器，使換排與直行都能看到急停鎖定。
  ForwardOutput step(uint64_t now_ms, const SensorMonitor& monitor,
                     SafetyInputs inputs, SafetyController& safety_controller,
                     ForwardCommand command) {
    const auto data = monitor.summary(now_ms);
    const auto front = monitor.clearance(SensorDirection::front, now_ms);
    inputs.sensors_ok = data.sensors_ok && front != Clearance::unknown;
    inputs.sensor_failed |= data.sensor_failed;
    inputs.wall_blocked |= front == Clearance::blocked;
    const auto previous = safety_controller.update(inputs);

    if (command == ForwardCommand::reset) safety_controller.request_reset(inputs);
    if (command == ForwardCommand::stop) safety_controller.request_stop();
    // 啟動前也可能暫時缺少連線。恢復後允許新 start，只有已啟動的任務才接受 resume。
    const bool starting = command == ForwardCommand::start && !interrupted_;
    const bool resuming = command == ForwardCommand::resume &&
        previous.state == SafetyState::protective_stop && interrupted_;
    if (valid_drive_ && (starting || resuming)) safety_controller.request_enable(inputs);

    const auto safety = safety_controller.output(inputs);
    if (safety.motion_allowed) interrupted_ = true;
    if (safety.state == SafetyState::idle || safety.cancel_task || command == ForwardCommand::stop)
      interrupted_ = false;

    SprayInputs spray_inputs{};
    spray_inputs.requested = safety.motion_allowed;
    spray_inputs.cleaning_straight = safety.motion_allowed;
    spray_inputs.safety_clear = safety.spray_allowed;
    spray_inputs.sensors_ok = inputs.sensors_ok;
    spray_inputs.link_ok = inputs.link_ok;
    spray_inputs.water_available = inputs.water_available;
    const bool pump = spray_.update(now_ms, spray_inputs);
    return {safety, safety.motion_allowed ? drive_packet_ : stop_packet_, pump};
  }

 private:
  SafetyController safety_;
  SprayController spray_;
  bool valid_drive_ = false;
  bool interrupted_ = false;  // 只有曾啟動且未取消的工作可 resume。
  motor::Packet drive_packet_{};
  const motor::Packet stop_packet_{static_cast<uint8_t>(motor::Mode::speed)};
};

}  // namespace cleaner
