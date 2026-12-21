#pragma once
#include <array>
#include <cstdint>
#include "motor_profiles.h"

namespace config {
#ifndef CLEANER_BENCH_M1_PWM
#define CLEANER_BENCH_M1_PWM 0
#endif
#ifndef CLEANER_BENCH_FORWARD_SIGNS
#define CLEANER_BENCH_FORWARD_SIGNS ""
#endif
#ifndef CLEANER_BENCH_PERIPHERALS
#define CLEANER_BENCH_PERIPHERALS 0
#endif
// 3600 對應滿占空比。台架短轉使用固定 20%。
constexpr bool bench_m1_pwm = CLEANER_BENCH_M1_PWM != 0;
constexpr int bench_m1_duty = 720;
constexpr uint32_t bench_m1_duration_ms = 150;
constexpr bool bench_peripherals = CLEANER_BENCH_PERIPHERALS != 0;
static_assert(!bench_peripherals || bench_m1_pwm);
// M1 左履帶、M3 右履帶，兩路負 PWM 對應目前底盤的前進方向。
constexpr std::array<int, 4> bench_drive_duty{-bench_m1_duty, 0, -bench_m1_duty, 0};
constexpr unsigned bench_drive_encoder_mask = 0x05;
constexpr unsigned bench_pump_max_ms = 250;
constexpr char bench_forward_signs[] = CLEANER_BENCH_FORWARD_SIGNS;
constexpr bool bench_forward_pwm = bench_m1_pwm && sizeof(bench_forward_signs) == 5;
constexpr std::array<int, 4> bench_forward_duty = [] {
  std::array<int, 4> values{};
  if constexpr (bench_forward_pwm) {
    for (unsigned i = 0; i < values.size(); ++i) {
      if (bench_forward_signs[i] == '+') values[i] = bench_m1_duty;
      if (bench_forward_signs[i] == '-') values[i] = -bench_m1_duty;
    }
  }
  return values;
}();
// 須先實測降壓輸出、確認接線、馬達零值行為，再解除此編譯期鎖定。
constexpr bool hardware_verified = false;
// 各設定的輪徑、死區與編碼器計數定義待實測；目前不啟用設定寫入。
constexpr bool motor_profile_verified = false;
// 未知物理單位，禁止當成 rpm 或 mm/s。由測試者填入已確認的測試上限。
constexpr int bench_speed_limit = 0;
static_assert(bench_speed_limit >= 0 && bench_speed_limit <= 1000);
constexpr uint8_t motor_address = 0x26;  // 原廠範例位址，仍須在實機驗證。
constexpr unsigned motor_sda = 2;
constexpr unsigned motor_scl = 3;
constexpr unsigned estop_pin = 14;  // 接 GND 為按下，內部上拉。
constexpr unsigned battery_pin = 26;  // 電池分壓中點。
constexpr unsigned battery_adc_input = 0;
// 2026-11-05 使用者提供：4S，47 kΩ 上臂／10 kΩ 下臂。
// 3.3 V 參考 × 5.7 分壓倍率 = 18.810 V 等效滿刻度；待電表校正。
constexpr uint32_t battery_full_scale_mv = 18810;
constexpr uint32_t battery_nominal_mv = 14800;
constexpr uint32_t battery_fully_charged_mv = 16800;
constexpr unsigned sensor_sda = 4;
constexpr unsigned sensor_scl = 5;
constexpr unsigned tof_xshut[] = {13, 10, 11, 12};  // 前、後、左、右，依裝機核對。
// 100 kHz：與可正常運作的單顆 ToF 測試程式相同，五塊模組並聯上拉時較穩定。
constexpr uint32_t sensor_bus_hz = 100000;
constexpr unsigned pump_pin = 17;   // 接水泵驅動模組的高有效控制輸入。
constexpr uint32_t bus_hz = 100000;
constexpr uint32_t i2c_timeout_us = 2000;
constexpr uint32_t watchdog_ms = 500;
constexpr uint32_t max_jog_ms = 500;
// 三個參數從同一組設定取得，避免新舊馬達資料混搭。
// 新馬達 type=1／2 尚待實測，不自動試切。預設舊 TT，符合目前暫用計畫。
constexpr const char* motor_profile_name = motor_profiles::selected.name;
constexpr uint8_t motor_type = motor_profiles::selected.motor_type;
constexpr uint16_t gear_ratio = motor_profiles::selected.gear_ratio;
constexpr uint16_t encoder_lines = motor_profiles::selected.encoder_lines;
// 名目等效線數，不能逕作驅動板累計暫存器的每圈計數或里程比例。
constexpr uint32_t nominal_output_encoder_lines =
    static_cast<uint32_t>(gear_ratio) * encoder_lines;
constexpr float wheel_diameter_mm = 67.0f;  // 待量測，不可據此宣稱里程正確。
constexpr uint16_t deadzone = 1600;  // 舊馬達範例值，新馬達須重新校正；設定寫入仍鎖定。
}  // namespace config
