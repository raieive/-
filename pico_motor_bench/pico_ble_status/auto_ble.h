#pragma once

#include <array>
#include "btstack.h"

enum class AutoBleOp : uint8_t {
  none, prepare, lock_origin, start_left, start_right, keep_alive, stop, estop, reset,
  start_segments, resume, diagnose_front, set_tof_mask,
  calib_drive,      // 13 校正前進，參數 × 100 ms（1～30）。
  // 以下僅 ToF＋時間模式（CLEANER_TIMED_MODE）接受：
  set_segment,      // 14 每段直行時間 × 100 ms；0 = 不計段，一直直行。
  set_turn90,       // 15 右轉 90° 時間 × 20 ms（1～255）。
  set_turn180,      // 16 左轉 180° 時間 × 20 ms（1～255）。
  set_duty,         // 17 行駛出力百分比（10～100）。
  calib_turn_right, // 18 測試右轉，參數 × 20 ms（1～255）。
  calib_turn_left,  // 19 測試左轉，參數 × 20 ms（1～255）。
  calib_reverse,    // 20 測試後退，參數 × 100 ms（1～30）；網頁鍵盤遙控用（2026-12-28）。
  set_spray         // 21 噴水總開關：0 = 關、1 = 開；運轉中也接受（2026-12-30）。開機預設關。
};

struct AutoBleCommand {
  AutoBleOp op = AutoBleOp::none;
  uint8_t argument = 0;
};

bool auto_ble_connected();
bool auto_ble_interrupted();
AutoBleCommand auto_ble_take_command();
void auto_ble_report(bool busy, bool prepared, bool active, bool stopped, bool estop,
                     bool origin, bool water, unsigned segments, unsigned planned_segments,
                     bool calibrated, uint8_t phase, uint16_t front_mm,
                     uint8_t diagnostic, uint8_t diagnostic_status,
                     const std::array<uint16_t, 4>& tof_mm, uint8_t tof_mask,
                     uint8_t tof_error_index);
void auto_ble_result(bool accepted);
// 校正量測封包長度與內容見 auto_main.cpp 的 update_calibration()。
constexpr unsigned auto_ble_calibration_size = 33;
void auto_ble_calibration(const std::array<uint8_t, auto_ble_calibration_size>& frame);
uint16_t auto_ble_read(hci_con_handle_t connection, uint16_t handle, uint16_t offset,
                       uint8_t* buffer, uint16_t size);
int auto_ble_write(hci_con_handle_t connection, uint16_t handle, uint16_t transaction,
                   uint16_t offset, uint8_t* frame, uint16_t size);
void auto_ble_disconnected(hci_con_handle_t connection);
