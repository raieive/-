#include <cstdio>
#include "../common/battery_monitor.h"
#include "../common/cleaning_start.h"
#include "../common/encoder_odometry.h"
#include "../common/gyro_heading.h"
#include "../common/heading_drift_monitor.h"
#include "../common/link_monitor.h"
#include "../common/localization_gate.h"
#include "../common/output_guard.h"
#include "../common/pose_monitor.h"
#include "../common/robot_status.h"
#include "../common/safety_commands.h"
#include "../common/stall_monitor.h"
#include "../common/water_budget.h"
#include "../common/water_refill.h"
#include "../common/zigzag_task.h"

#if defined(PICO_ON_DEVICE) && PICO_ON_DEVICE
#include "pico/stdlib.h"
#endif

namespace {
using namespace cleaner;

// 封閉迴圈模擬：上一輪的馬達封包決定下一輪的編碼器與角速度讀值。
// 此處的速度、空間許可與定位狀態均為測試條件。
enum class Scenario { normal, critical_battery, m2_stall, heartbeat_lost, abnormal_pose,
                      heading_drift, user_estop };

bool run(Scenario scenario) {
  SensorMonitor sensors;
  GyroHeading gyro({2,1,0,150,100});
  EncoderOdometry odometry({{1,1,1,1},200,100});
  BatteryConfig config;
  config.max_age_ms = 100;
  BatteryMonitor battery(config);
  WaterBudget water({1,7500});
  SafetyController safety;
  StatusReporter reporter;
  SafetyCommands commands;
  LocalizationGate localization;
  LinkMonitor link;
  PoseMonitor pose({2,0.5f,100});  // Z 為法線只適用本模擬，實機待確認。
  HeadingDriftMonitor drift;
  StallMonitor stall;
  const LaneConfig lane{{{1,1,1,1},50,2000,100},18,40,30,2000,100};
  ZigzagTask task(3,TurnCommand::left,5000,{30,30,30,30},{true,3000,60},lane,{160,100});
  motor::Packet previous{6};
  const motor::Packet stopped{6};
  std::array<uint32_t,4> counts{};
  bool within_row = false, sprayed = false, drove_after_cutoff = false;
  bool previous_pump = false;
  unsigned changes = 0;
  auto previous_phase = ZigzagPhase::idle;
  for (uint64_t t = 0; t <= 30000; t += 20) {
    std::array<int,4> direction{};
    for (unsigned i = 0; i < 4; ++i) {
      const int value = motor::decode_sample(previous[1+2*i], previous[2+2*i]);
      direction[i] = (value > 0) - (value < 0);
      if (!(scenario == Scenario::m2_stall && i == 1 && t > 1520))
        counts[i] += static_cast<uint32_t>(direction[i]);
    }
    // 本模擬四路向前符號皆為正，實機須使用校正後的車體方向判斷。
    const bool straight = direction[0] != 0 && direction[0] == direction[1] &&
        direction[0] == direction[2] && direction[0] == direction[3];
    const float rate = scenario == Scenario::heading_drift && straight && t >= 2740 ?
        100.0f : 50.0f * (direction[2] - direction[0]);
    const std::array<float,3> acceleration = scenario == Scenario::abnormal_pose && t >= 3040 ?
        std::array<float,3>{0,0,1} : std::array<float,3>{0,1,0};
    sensors.report_imu(true,ImuSample{acceleration,{0,0,rate}},t);
    for (unsigned i = 0; i < 4; ++i)
      sensors.report_range(static_cast<SensorDirection>(i),RangeStatus::valid,500,t);
    const auto heading = gyro.update(t,sensors.summary(t));
    const auto travel = odometry.update(counts,t,true);
    SafetyInputs in{};
    const auto posture = pose.update(t,sensors.summary(t),previous != stopped);
    const auto yaw = drift.update(t,heading,straight);
    in.on_board = posture.valid && posture.on_board;
    in.fall_detected = posture.fall_detected || yaw.fall_detected;
    const bool heartbeat = scenario == Scenario::heartbeat_lost ?
        ((t <= 1000 && t % 500 == 0) || t == 1040) : t % 500 == 0;
    in.link_ok = link.update(t,true,heartbeat);
    in.water_available = water.available();
    battery.report(scenario == Scenario::critical_battery && t >= 3040 ? 2606 : 3226,t,true);
    battery.apply(t,within_row,in);
    const auto feedback = stall.update(t,previous,counts,true);
    in.stall_detected = feedback.stalled_mask != 0;
    const auto sensor_data = sensors.summary(t);
    in.sensors_ok = sensor_data.sensors_ok;
    in.sensor_failed = sensor_data.sensor_failed;
    if (scenario == Scenario::user_estop && t == 3040) {
      if (!commands.submit("reset") || !commands.submit("estop")) return false;
    }
    if (t == 0 && !commands.submit("water_full")) return false;  // 模擬已實際補滿。
    if (t == 0 && !commands.submit("zigzag")) return false;      // 明確的新任務命令。
    const auto command_result = commands.process(safety,in);
    if (command_result.water_full_requested) {
      const char* reply = confirm_water_full(t,water,safety.output(in),previous == stopped,
                                             !previous_pump,command_result.control_command_pending);
      if (std::strcmp(reply,"water_full_ok") != 0) return false;
      in.water_available = water.available();
    }
    localization.update(safety.output(in),command_result.discard_task);
    if (t == 0) {
      // 模擬已完成定位；沒有建立實機 home 演算法或以命令跳過定位。
      const auto ticket = localization.begin(safety.output(in),previous == stopped);
      if (!localization.complete(ticket,safety.output(in),true,true)) return false;
    }
    // 這些 true 僅代表模擬前提，不能當作實機驗證旗標。
    const OutputReadiness ready{true,true,feedback.feedback_valid && yaw.valid,true,true};
    const auto start = check_cleaning_start(command_result,safety.output(in),in,ready,
        {localization.localized(),true,previous == stopped,previous_phase != ZigzagPhase::idle});
    if (t == 0 && !start.accepted) return false;
    auto out = task.step_by_distance(t,sensors,in,safety,heading,travel,true,
        feedback.feedback_valid && yaw.valid && localization.localized(),start.accepted);
    const auto guarded = guard_outputs(safety.output(in),out.motors,out.pump_on,ready,
                                       out.phase == ZigzagPhase::cleaning);
    out.motors = guarded.motors;
    const bool pump = water.limit_pump(t,guarded.pump_on);
    const auto status = reporter.update(t,safety.output(in),out.phase);
    sprayed |= pump;
    if (out.phase == ZigzagPhase::changing_lane && previous_phase != out.phase) ++changes;
    if (pump && (out.phase != ZigzagPhase::cleaning || out.motors == stopped)) return false;
    if (!water.available() && !pump && out.motors != stopped) drove_after_cutoff = true;
    if (out.phase == ZigzagPhase::interrupted) {
      if (localization.localized()) return false;
      const char* expected = scenario == Scenario::heartbeat_lost ? "pstop:link_lost" :
          scenario == Scenario::critical_battery ? "estop:battery_critical" :
          scenario == Scenario::m2_stall ? "estop:stall" :
          scenario == Scenario::user_estop ? "estop:user" : "estop:fall";
      if (!status.publish_due || std::strcmp(status.text,expected) != 0) return false;
      std::printf("status=%s\n",status.text);
      if (!sprayed || pump || out.motors != stopped)
        return false;
      if (scenario == Scenario::heartbeat_lost) {
        if (t != 3040 || !previous_pump ||
            safety.state() != SafetyState::protective_stop ||
            safety.output(in).reason != StopReason::link_lost) return false;
        // 遲到心跳先回報一次逾時；下一輪連線有效，舊任務仍須停止。
        if (link.update(t,true,true)) return false;
        in.link_ok = link.update(t + 20,true,false);
        const auto recovered = task.step_by_distance(t + 20,sensors,in,safety,heading,
                                      travel,true,localization.localized(),false);
        return in.link_ok && recovered.phase == ZigzagPhase::interrupted &&
            recovered.motors == stopped && !recovered.pump_on &&
            !safety.output(in).motion_allowed;
      }
      if (!safety.output(in).cancel_task) return false;
      if (scenario == Scenario::user_estop)
        return t == 3040 && previous_pump && command_result.discard_task &&
            std::strcmp(command_result.reply,"reset_denied:active_fault") == 0 &&
            safety.output(in).reason == StopReason::user;
      if (scenario == Scenario::abnormal_pose)
        return t == 3040 && previous_pump && posture.valid && !posture.on_board &&
            safety.output(in).reason == StopReason::fall;
      if (scenario == Scenario::heading_drift)
        return t == 3040 && previous_pump && posture.on_board && yaw.valid &&
            yaw.fall_detected && safety.output(in).reason == StopReason::fall;
      if (scenario == Scenario::m2_stall)
        return t == 3020 && feedback.stalled_mask == 2 && safety.output(in).reason == StopReason::stall;
      return scenario == Scenario::critical_battery && t == 3040 &&
          safety.output(in).reason == StopReason::battery_critical;
    }
    if (out.phase == ZigzagPhase::done) {
      if (!status.publish_due || std::strcmp(status.text,"done") != 0) return false;
      std::printf("status=%s\n",status.text);
      return scenario == Scenario::normal && out.completed_rows == 3 && changes == 2 &&
          sprayed && drove_after_cutoff && water.used_nl() == 900000 &&
          !pump && out.motors == stopped;
    }
    within_row = out.phase == ZigzagPhase::cleaning && out.motors != stopped;
    previous_phase = out.phase;
    previous = out.motors;
    previous_pump = pump;
  }
  return false;
}
}  // namespace

int main() {
#if defined(PICO_ON_DEVICE) && PICO_ON_DEVICE
  stdio_init_all();
#endif
  const bool normal = run(Scenario::normal);
  const bool critical = run(Scenario::critical_battery);
  const bool stalled = run(Scenario::m2_stall);
  const bool disconnected = run(Scenario::heartbeat_lost);
  const bool tilted = run(Scenario::abnormal_pose);
  const bool drifted = run(Scenario::heading_drift);
  const bool estopped = run(Scenario::user_estop);
  std::printf("three rows and water cutoff: %s\ncritical voltage during spray: %s\n"
              "M2 stall during spray: %s\nheartbeat loss during spray: %s\n"
              "abnormal pose during spray: %s\nheading drift during spray: %s\n"
              "estop command during spray: %s\n",
              normal ? "PASS" : "FAIL", critical ? "PASS" : "FAIL",
              stalled ? "PASS" : "FAIL", disconnected ? "PASS" : "FAIL",
              tilted ? "PASS" : "FAIL", drifted ? "PASS" : "FAIL",
              estopped ? "PASS" : "FAIL");
  return normal && critical && stalled && disconnected && tilted && drifted && estopped ? 0 : 1;
}
