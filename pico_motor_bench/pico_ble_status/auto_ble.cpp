#include <array>
#include <cstring>

#include "auto_ble.h"
#include "auto_profile.h"
#include "ble_m1_key.h"
#include "mbedtls/md.h"
#include "pico/rand.h"
#include "pico/time.h"

namespace {
constexpr auto no_connection = HCI_CON_HANDLE_INVALID;
constexpr uint64_t challenge_us = 1500000;
hci_con_handle_t owner = no_connection, reader = no_connection;
std::array<uint8_t, 16> nonce{};
uint64_t expires = 0;
AutoBleCommand pending;
std::array<uint8_t, 21> status{4};
bool working = false;
bool disconnected = false;
std::array<uint8_t, auto_ble_calibration_size> calibration{};
}  // namespace

void auto_ble_calibration(const std::array<uint8_t, auto_ble_calibration_size>& frame) {
  calibration = frame;
}

bool auto_ble_connected() { return owner != no_connection; }
bool auto_ble_interrupted() {
  const bool interrupted = disconnected;
  disconnected = false;
  return interrupted;
}

AutoBleCommand auto_ble_take_command() {
  const auto op = pending;
  pending = {};
  return op;
}

void auto_ble_report(bool busy, bool prepared, bool active, bool stopped, bool estop,
                     bool origin, bool water, unsigned segments, unsigned planned_segments,
                     bool calibrated, uint8_t phase, uint16_t front_mm,
                     uint8_t diagnostic, uint8_t diagnostic_status,
                     const std::array<uint16_t, 4>& tof_mm, uint8_t tof_mask,
                     uint8_t tof_error_index) {
  working = busy;
  status[1] = prepared | (active << 1) | (stopped << 2) | (estop << 3) |
      (origin << 4) | (water << 5) | (busy << 6) | (calibrated << 7);
  status[2] = static_cast<uint8_t>(segments);
  status[3] = static_cast<uint8_t>(planned_segments);
  status[6] = phase;
  status[7] = static_cast<uint8_t>(front_mm);
  status[8] = static_cast<uint8_t>(front_mm >> 8);
  status[9] = diagnostic;
  status[10] = diagnostic_status;
  for (unsigned i = 0; i < tof_mm.size(); ++i) {
    status[11 + 2 * i] = static_cast<uint8_t>(tof_mm[i]);
    status[12 + 2 * i] = static_cast<uint8_t>(tof_mm[i] >> 8);
  }
  status[19] = tof_mask;
  status[20] = tof_error_index;
}

void auto_ble_result(bool accepted) {
  ++status[4];
  status[5] = accepted ? 1 : 2;
}

uint16_t auto_ble_read(hci_con_handle_t connection, uint16_t handle, uint16_t offset,
                       uint8_t* buffer, uint16_t size) {
  if (handle == ATT_CHARACTERISTIC_371CEF90_5EB8_476B_B3F3_0E52E54DEA07_01_VALUE_HANDLE)
    return att_read_callback_handle_blob(status.data(), status.size(), offset, buffer, size);
  // 校正量測為唯讀資料，不需挑戰碼，也不能觸發任何輸出。
  if (handle == ATT_CHARACTERISTIC_371CEF90_5EB8_476B_B3F3_0E52E54DEA08_01_VALUE_HANDLE)
    return att_read_callback_handle_blob(calibration.data(), calibration.size(), offset, buffer, size);
  if (handle != ATT_CHARACTERISTIC_371CEF90_5EB8_476B_B3F3_0E52E54DEA05_01_VALUE_HANDLE ||
      offset || (owner != no_connection && owner != connection)) return 0;
  if (buffer) {
    rng_128_t random{};
    get_rand_128(&random);
    std::memcpy(nonce.data(), random.r, nonce.size());
    reader = connection;
    expires = time_us_64() + challenge_us;
  }
  return att_read_callback_handle_blob(nonce.data(), nonce.size(), offset, buffer, size);
}

int auto_ble_write(hci_con_handle_t connection, uint16_t handle, uint16_t transaction,
                   uint16_t offset, uint8_t* frame, uint16_t size) {
  if (handle != ATT_CHARACTERISTIC_371CEF90_5EB8_476B_B3F3_0E52E54DEA06_01_VALUE_HANDLE ||
      transaction != ATT_TRANSACTION_MODE_NONE || offset || size != 18 ||
      connection != reader || time_us_64() >= expires ||
      (owner != no_connection && owner != connection)) return ATT_ERROR_WRITE_NOT_PERMITTED;
  reader = no_connection;  // 各筆命令只能使用一次挑戰碼。
  const auto op = static_cast<AutoBleOp>(frame[0]);
  const bool stopping = op == AutoBleOp::stop || op == AutoBleOp::estop;
  const bool valid_argument = op == AutoBleOp::start_segments ? frame[1] >= 1 && frame[1] <= 64 :
      op == AutoBleOp::set_tof_mask ? frame[1] <= 15 :
      op == AutoBleOp::calib_drive || op == AutoBleOp::calib_reverse ? frame[1] >= 1 && frame[1] <= 30 :
      op == AutoBleOp::set_segment ? true :
      op == AutoBleOp::set_duty ? frame[1] >= 10 && frame[1] <= 100 :
      op == AutoBleOp::set_spray ? frame[1] <= 1 :
      op >= AutoBleOp::set_turn90 && op <= AutoBleOp::calib_turn_left ? frame[1] >= 1 :
      frame[1] == 1;
  if (op < AutoBleOp::prepare || op > AutoBleOp::set_spray || !valid_argument ||
      (!stopping && (pending.op != AutoBleOp::none || working))) return ATT_ERROR_WRITE_NOT_PERMITTED;
  std::array<uint8_t, 18> payload{};
  std::memcpy(payload.data(), nonce.data(), nonce.size());
  std::memcpy(payload.data() + nonce.size(), frame, 2);
  std::array<uint8_t, 32> digest{};
  const auto* sha = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
  if (!sha || mbedtls_md_hmac(sha, ble_m1_key, sizeof(ble_m1_key),
                            payload.data(), payload.size(), digest.data()) != 0)
    return ATT_ERROR_WRITE_NOT_PERMITTED;
  uint8_t difference = 0;
  for (unsigned i = 0; i < nonce.size(); ++i) difference |= digest[i] ^ frame[i + 2];
  if (difference) return ATT_ERROR_WRITE_NOT_PERMITTED;
  owner = connection;
  if (pending.op != AutoBleOp::estop) pending = {op, frame[1]};
  return 0;
}

void auto_ble_disconnected(hci_con_handle_t connection) {
  if (reader == connection) reader = no_connection;
  if (owner != connection) return;
  disconnected = true;
  owner = no_connection;
  if (pending.op != AutoBleOp::estop) pending = {};
}
