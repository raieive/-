#include <algorithm>
#include <array>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <optional>
#include <utility>
#include <string_view>

#include "hardware/adc.h"
#include "hardware/i2c.h"
#include "hardware/watchdog.h"
#include "pico/stdio_usb.h"
#include "pico/stdlib.h"

#include "../common/gyro_heading.h"
#include "../common/imu_calibration.h"
#include "../common/pose_monitor.h"
#include "../common/water_budget.h"
#include "../common/zigzag_task.h"
#include "config.h"
#include "encoder_counts.h"
#include "imu_sample.h"
#include "tof_ranging.h"
#include "tof_result.h"

#ifdef CLEANER_BLE_STATUS_EMBEDDED
#include "pico/cyw43_arch.h"
bool init_ble_status();
void poll_ble_status();
#endif
#ifdef CLEANER_STANDALONE
#include "local_start.h"
#include "standalone_config.h"
#endif
#ifdef CLEANER_BLE_AUTO
#include "auto_ble.h"
#include "auto_ble_config.h"
#include "ble_cleaning_task.h"
#endif
#ifdef CLEANER_TIMED_MODE
#include "timed_cleaning_task.h"
#endif

namespace {
using namespace cleaner;

constexpr unsigned left_motor = 0, right_motor = 2;
constexpr std::array<int, 4> active_tracks{1, 0, 1, 0};
constexpr uint32_t control_ms = 40, heartbeat_ms = 500;
constexpr uint32_t row_timeout_ms = 180000, turn_timeout_ms = 12000;
constexpr uint32_t transfer_timeout_ms = 45000, stall_ms = 1500;
constexpr uint32_t manual_ms = 150;
constexpr uint16_t stop_mm = 30;
constexpr int pwm_limit = 900;

struct Plan {
  unsigned rows;
  uint16_t row_mm, pitch_mm, clearance_mm;
  int speed_mm_s;
  std::array<double, 2> counts_per_m;
  unsigned axis;
  int left_positive;
  uint32_t spray_ms, tank_ml, flow_ul_s, low_mv, critical_mv;
};

Plan plan{};
#ifdef CLEANER_BLE_AUTO
#ifdef CLEANER_TIMED_MODE
// ToF＋時間 Z 字模式：不使用編碼器與 IMU，轉彎與換行靠實測時間，到邊靠前方 ToF 判斷。
TimedCleaningTask ble_task = [] {
  // 預設值讓燒錄後即可啟動；實際角度與換行距離請用網頁「行駛設定」實測後寫入。
  TimedCleaningTask initial;
  initial.config = {0, 1000, 1000};  // 每行不限時、轉 90° 1000 ms、換行前進 1000 ms。
  return initial;
}();
unsigned timed_duty_percent = 100;  // 預設全速。
bool spray_enabled = false;  // 噴水總開關（op 21），開機預設關；關閉時任何情況都不開泵。
#else
BleCleaningTask ble_task;
#endif
enum class FrontDiagnostic : uint8_t { idle, ok, address, initialization, timeout, invalid, bus, interrupt };
enum class FrontAddressDetail : uint8_t {
  unknown, default_active, assigned_active, shutdown_low, no_id_reply, unexpected_id,
  address_write, address_readback, final_readback
};
FrontDiagnostic front_diagnostic = FrontDiagnostic::idle;
uint8_t front_diagnostic_status = 0;
uint16_t front_diagnostic_mm = 0;
uint8_t diagnostic_tof_mask = 0;
uint8_t diagnostic_tof_error_index = 0;
// 校正動作（前進或轉向測試）：固定 PWM、限時，任何停止條件立即送零。
bool calib_driving = false;
uint64_t calib_until = 0, calib_refresh = 0;
std::array<int, 4> calib_pwm{};
bool ble_calibrated() {
#if defined(CLEANER_TIMED_MODE)
  return ble_task.config.valid();  // 已由網頁寫入左右轉時間。
#elif defined(CLEANER_BLE_CALIBRATION_VERIFIED)
  return plan.rows != 0;
#else
  return false;
#endif
}
#endif
SensorMonitor sensors({200, 10, stop_mm});
SafetyController safety;
std::optional<GyroHeading> gyro;
std::optional<PoseMonitor> pose;
std::optional<ZigzagTask> task;
std::optional<WaterBudget> water;
ImuZero imu_zero;
bool imu_initialized = false;
[[maybe_unused]] bool ble_started = false;
bool prepared = false, active = false, stop_ack = false;
std::optional<std::array<uint32_t, 2>> locked_origin;
bool heartbeat_seen = false;
uint64_t last_heartbeat = 0, next_cycle = 0, retry_at = 0;
const char* outcome = "idle";
unsigned completed_rows = 0;
uint32_t run_sequence = 0;
uint32_t manual_sequence = 0;
unsigned latched_input = 0;
uint32_t battery_mv = 0;
TurnHeading last_heading{};
// 各方向最近一筆實際量測是否為「通訊成功但超出量程」，說明見 sample_tof。
constexpr uint16_t far_range_mm = 2000;  // 超出量程時代入的保守距離，大於所有停車與淨空門檻。
std::array<bool, 4> tof_far{};
// ToF＋時間模式用：各方向最近一次通訊成功的時間與距離（超出量程或無效量測記為 far_range_mm）。
std::array<uint64_t, 4> tof_ok_ms{};
std::array<uint16_t, 4> tof_last_mm{};
#ifdef CLEANER_TIMED_MODE
// ToF＋時間模式已啟用的 ToF（bit0 前、bit1 後、bit2 左、bit3 右）。
// 前方必須啟用；後、左、右為選用，只回報距離給網頁估算位置，不參與行駛與停車判斷。
uint8_t timed_tof_mask = 0;
#endif

enum class ManualMove { forward, back, left, right };
std::optional<ManualMove> manual_move;
uint64_t manual_until = 0;

#ifdef CLEANER_STANDALONE
constexpr bool valid_local_gpio() {
  if (local_start_gpio > 28 || (local_start_gpio >= 23 && local_start_gpio <= 25) ||
      local_start_gpio == config::estop_pin || local_start_gpio == config::pump_pin ||
      local_start_gpio == config::battery_pin || local_start_gpio == config::sensor_sda ||
      local_start_gpio == config::sensor_scl || local_start_gpio == config::motor_sda ||
      local_start_gpio == config::motor_scl) return false;
  for (unsigned pin : config::tof_xshut)
    if (pin == local_start_gpio) return false;
  return true;
}
static_assert(valid_local_gpio(), "Start requires an exposed, unused GPIO");
LocalStart local_button;
bool local_authorized = false;
constexpr bool standalone = true;
#else
constexpr bool standalone = false;
#endif
#ifdef CLEANER_BLE_AUTO
constexpr bool ble_control = true;
#else
constexpr bool ble_control = false;
#endif

uint64_t now_ms() { return time_us_64() / 1000; }
bool button_released() { return gpio_get(config::estop_pin); }

bool preparation_allowed() {
#ifdef CLEANER_STANDALONE
  if (!button_released()) latched_input = 1;
  return !latched_input && gpio_get(local_start_gpio);
#elif defined(CLEANER_BLE_AUTO)
  return button_released() && auto_ble_connected();
#else
  return button_released() && stdio_usb_connected();
#endif
}

bool read_sensor(uint8_t address, uint8_t reg, uint8_t* data, int size) {
  return i2c_write_timeout_us(i2c0, address, &reg, 1, true, config::i2c_timeout_us) == 1 &&
      i2c_read_timeout_us(i2c0, address, data, size, false, config::i2c_timeout_us) == size;
}

bool write_sensor_block(uint8_t address, uint8_t reg, const uint8_t* data, int size) {
  uint8_t buffer[16]{reg};
  if (size < 1 || size >= static_cast<int>(sizeof(buffer))) return false;
  std::memcpy(buffer + 1, data, size);
  return i2c_write_timeout_us(i2c0, address, buffer, size + 1, false,
                              config::i2c_timeout_us) == size + 1;
}

bool write_sensor(uint8_t address, uint8_t reg, uint8_t value) {
  return write_sensor_block(address, reg, &value, 1);
}

bool write_pwm(const std::array<int, 4>& values) {
  motor::Packet packet{};
  return motor::encode(motor::Mode::pwm, values, packet) &&
      i2c_write_timeout_us(i2c1, config::motor_address, packet.data(), packet.size(),
                           false, config::i2c_timeout_us) == static_cast<int>(packet.size());
}

bool read_motor_word(uint8_t reg, uint16_t& word) {
  uint8_t data[2]{};
  if (i2c_write_timeout_us(i2c1, config::motor_address, &reg, 1, true,
                           config::i2c_timeout_us) != 1 ||
      i2c_read_timeout_us(i2c1, config::motor_address, data, 2, false,
                          config::i2c_timeout_us) != 2) return false;
  word = static_cast<uint16_t>((data[0] << 8) | data[1]);
  return true;
}

void recover_bus(i2c_inst_t* bus, unsigned sda, unsigned scl, uint32_t frequency);

void stop_outputs() {
#ifdef CLEANER_BLE_AUTO
  calib_driving = false;  // 任何停機路徑都會結束校正前進。
#endif
  gpio_put(config::pump_pin, false);
  if (water) water->limit_pump(now_ms(), false);
  // 馬達雜訊可能讓單次 I²C 寫入失敗；停止指令重試一次，提高送零成功率。
  stop_ack = write_pwm({}) || write_pwm({});
  if (!stop_ack) {
    // 2026-12-27：運轉中的雜訊可能把馬達匯流排卡住，之後每次送零都失敗，
    // 馬達板會一直維持最後的速度。先解開匯流排再重送；主迴圈每 100 ms 會再呼叫本函式。
    recover_bus(i2c1, config::motor_sda, config::motor_scl, config::bus_hz);
    stop_ack = write_pwm({}) || write_pwm({});
  }
}

#ifdef CLEANER_BLE_AUTO
// 上次停止原因，經 BLE 校正封包第 32 位元組回報給網頁。
// 1 使用者停止、2 急停、3 藍牙斷線或心跳逾時、4 前方 ToF 讀不到、5 馬達板寫入失敗、
// 6 停止未確認、7 其他聯鎖、8 完成、9 前方 ToF 自動恢復失敗。
uint8_t last_stop_code = 0;
uint8_t stop_code(const char* result) {
  constexpr std::pair<const char*, uint8_t> codes[] = {
      {"stopped", 1}, {"estop", 2}, {"link_lost", 3}, {"tof_fault", 4},
      {"output_interlock", 5}, {"motor_stop_unconfirmed", 6}, {"done", 8},
      {"tof_recovery_failed", 9}};
  for (const auto& [name, code] : codes)
    if (std::strcmp(result, name) == 0) return code;
  return 7;
}
#endif

void finish(const char* result) {
  active = false;
#ifdef CLEANER_BLE_AUTO
  last_stop_code = stop_code(result);
  if (std::strcmp(result, "done") != 0) {
    ble_task.phase = std::strcmp(result, "stopped") == 0 || std::strcmp(result, "estop") == 0 ?
        BleCleaningPhase::idle : BleCleaningPhase::fault;
  }
#endif
#ifdef CLEANER_STANDALONE
  local_authorized = false;
  local_button.inhibit(now_ms());
#endif
  manual_move.reset();
  last_heading = {};
  locked_origin.reset();
  outcome = result;
  safety.request_stop();
  stop_outputs();
}

void shutdown_tof() {
  for (const unsigned pin : config::tof_xshut) {
    gpio_put(pin, false);
    gpio_set_dir(pin, GPIO_OUT);
  }
}

// 開關單顆 ToF 的 XSHUT（2026-12-16 修正）。
// 原本開啟時把腳位切成輸入，靠模組上拉拉高；若模組 XSHUT 沒有上拉電阻，感測器不會開機，
// 0x29 讀不到識別碼。改成與可正常運作的單顆測試程式（blackboard_tof_node.cpp）相同：主動輸出高電位。
void set_xshut(unsigned index, bool on) {
  gpio_put(config::tof_xshut[index], on);
  gpio_set_dir(config::tof_xshut[index], GPIO_OUT);
}

// XSHUT 切換後等待感測器開機或關閉，單顆測試程式使用 100 ms。期間餵看門狗（逾時 500 ms）。
void xshut_wait() {
  sleep_ms(100);
  watchdog_update();
}

// 感測器 I²C0 匯流排解鎖（2026-12-16）。
// 行駛中馬達雜訊或瞬間掉電可能打斷一次傳輸，使 ToF 或 MPU-6050 一直把 SDA 壓低。
// 此時所有讀取都會異常，甚至在 XSHUT 全部拉低後仍「看到」0x29 應答（MPU-6050 不受 XSHUT 控制）。
// 標準解法：把 SCL 改成 GPIO 送最多 9 個時脈讓從端送完該位元組，再送 STOP，最後重新初始化 I²C。
// 以開汲極方式模擬：輸出低 = 拉低，切成輸入 = 由上拉放開。只在準備或診斷時（停車狀態）呼叫。
// 解開被壓住的 I²C：放開腳位，最多打 9 個 SCL 脈衝，送 STOP 後重新初始化。
void recover_bus(i2c_inst_t* bus, unsigned sda, unsigned scl, uint32_t frequency) {
  i2c_deinit(bus);
  for (const unsigned pin : {sda, scl}) {
    gpio_init(pin);
    gpio_pull_up(pin);
    gpio_put(pin, false);
    gpio_set_dir(pin, GPIO_IN);  // 放開。
  }
  sleep_us(10);
  for (int i = 0; i < 9 && !gpio_get(sda); ++i) {
    gpio_set_dir(scl, GPIO_OUT);  // SCL 低
    sleep_us(5);
    gpio_set_dir(scl, GPIO_IN);   // SCL 高
    sleep_us(5);
  }
  // STOP：SCL 高時 SDA 由低轉高。
  gpio_set_dir(scl, GPIO_OUT);
  sleep_us(5);
  gpio_set_dir(sda, GPIO_OUT);
  sleep_us(5);
  gpio_set_dir(scl, GPIO_IN);
  sleep_us(5);
  gpio_set_dir(sda, GPIO_IN);
  sleep_us(10);
  i2c_init(bus, frequency);
  gpio_set_function(sda, GPIO_FUNC_I2C);
  gpio_set_function(scl, GPIO_FUNC_I2C);
  gpio_pull_up(sda);
  gpio_pull_up(scl);
}

void recover_sensor_bus() {
  recover_bus(i2c0, config::sensor_sda, config::sensor_scl, config::sensor_bus_hz);
  imu_initialized = false;  // 匯流排重設後 IMU 需重新初始化。
}

const char* ensure_imu() {
  if (imu_initialized) return nullptr;
  imu_zero = {};
  const auto error = imu::initialize(read_sensor, write_sensor, [] { sleep_ms(50); });
  imu_initialized = !error;
  return error;
}

const char* read_imu(ImuSample& sample) {
  return imu::read_sample(imu::grounded_ad0_address, read_sensor,
      [](uint8_t, uint8_t, uint8_t) { return false; }, [] {}, sample);
}

struct PrepareResult {
  const char* error;
  int tof_index = -1;
};

PrepareResult prepare_sensors() {
  recover_sensor_bus();
  sensors = SensorMonitor({200, 10, stop_mm});
  tof_far = {};
  pose.reset();
  if (const auto error = ensure_imu()) return {error};
  imu_zero = {};
  for (unsigned i = 0; i < ImuZero::sample_count; ++i) {
    if (!preparation_allowed()) return {"prepare_interlock"};
    watchdog_update();
    sleep_ms(12);
    ImuSample sample{};
    if (const auto error = read_imu(sample)) {
      imu_initialized = false;
      return {error};
    }
    if (!imu_zero.add(sample)) return {"imu_keep_still"};
  }

  const auto enable = [](unsigned index, bool on) {
    set_xshut(index, on);
  };
  const auto read_id = [](uint8_t addr, uint8_t& id) { return read_sensor(addr, 0xc0, &id, 1); };
  const auto assigned = tof::assign_addresses(enable, read_id, write_sensor, xshut_wait);
  if (assigned.error) return {assigned.error, static_cast<int>(assigned.index)};
  RangeBus bus{read_sensor, write_sensor_block, now_ms, preparation_allowed};
  const auto ranging = tof::start_group(bus, shutdown_tof, [] { watchdog_update(); });
  if (ranging.error) return {ranging.error, static_cast<int>(ranging.index)};
  pose.emplace(PoseConfig{plan.axis, 0.5f, 200});
  return {nullptr};
}

[[maybe_unused]] void sample_imu() {
  ImuSample sample{};
  const auto error = read_imu(sample);
  if (error && std::strcmp(error, "not_ready") == 0) return;
  if (error) imu_initialized = false;
  sensors.report_imu(!error, imu_zero.correct(sample), now_ms());
}

// 整合修正（2026-12-16）：VL53L0X 前方沒有目標時回報 8190/8191 mm 或相位失敗（狀態 4）。
// 黑板寬度常超過量程，若把「看不到東西」當成故障，四向全有效的聯鎖永遠不成立，
// 整機便無法準備或啟動。此旗標記錄「通訊成功但超出量程」，僅供行駛判斷視為淨空。

bool is_far_frame(const tof::RangeFrame& frame) {
  return frame.state == tof::ResultState::sample &&
      (frame.raw_mm >= 8190 || frame.device_status == 4);
}

void sample_tof(unsigned index) {
  const auto frame = tof::read_result(tof::addresses[index], read_sensor, write_sensor);
  auto range = RangeStatus::bus_error;
  if (frame.state == tof::ResultState::not_ready) range = RangeStatus::not_ready;
  if (frame.state == tof::ResultState::sample) {
    const bool valid = frame.device_status == 11 && frame.raw_mm > 0 && frame.raw_mm < 8190;
    range = valid ? RangeStatus::valid :
        (is_far_frame(frame) ? RangeStatus::out_of_range : RangeStatus::invalid_range);
  }
  // not_ready 不更新任何紀錄，旗標保留上一筆實際量測的結果。
  if (range != RangeStatus::not_ready) tof_far[index] = range == RangeStatus::out_of_range;
  if (range == RangeStatus::valid || range == RangeStatus::out_of_range ||
      range == RangeStatus::invalid_range) {
    tof_ok_ms[index] = now_ms();
    tof_last_mm[index] = range == RangeStatus::valid ? frame.raw_mm : far_range_mm;
  }
  // 單次 bus_error 不清除紀錄：馬達雜訊造成的偶發錯誤由 250 ms 新鮮度容忍，
  // 連續讀不到才判定故障（先前立即清除，導致一啟動馬達就停車）。
  sensors.report_range(static_cast<SensorDirection>(index), range, frame.raw_mm, now_ms());
}

// 行駛與聯鎖使用的摘要：資料新鮮且最近一筆為超出量程的方向，視為 far_range_mm 的有效淨空。
// 通訊錯誤、逾時與其他無效狀態仍維持無效，保留原本的停機保護。
SensorSummary drive_summary(uint64_t now) {
  auto data = sensors.summary(now);
  if (!data.sensors_ok) return data;  // sensors_ok 代表四顆 ToF 與 IMU 皆新鮮且通訊成功。
  for (unsigned i = 0; i < tof_far.size(); ++i) {
    if (!data.distance_valid[i] && tof_far[i]) {
      data.distance_valid[i] = true;
      data.distance_mm[i] = far_range_mm;
    }
  }
  return data;
}

void sample_sensors() {
#ifdef CLEANER_TIMED_MODE
  // 前方 GP13 一定讀取；後、左、右只在準備時成功啟用才讀（僅供網頁定位）。
  for (unsigned i = 0; i < tof::addresses.size(); ++i)
    if (i == 0 || (timed_tof_mask & (1u << i))) sample_tof(i);
#else
  for (unsigned i = 0; i < tof::addresses.size(); ++i) sample_tof(i);
#endif
#ifndef CLEANER_TIMED_MODE
  sample_imu();  // ToF＋時間模式不使用 IMU。
#endif
}

#ifdef CLEANER_TIMED_MODE
// 前方距離：250 ms 內有通訊成功的讀值才有效，0 代表沒有可用讀值（應停車）。
unsigned timed_tof_mm(unsigned index, uint64_t now) {
  if (!tof_ok_ms[index] || now < tof_ok_ms[index] || now - tof_ok_ms[index] > 250) return 0;
  return tof_last_mm[index];
}

unsigned timed_front_mm(uint64_t now) { return timed_tof_mm(0, now); }
#endif

bool link_ok(uint64_t now) {
#ifdef CLEANER_STANDALONE
  static_cast<void>(now);
  return local_authorized && !latched_input && gpio_get(local_start_gpio);
#elif defined(CLEANER_BLE_AUTO)
  return auto_ble_connected() && heartbeat_seen && now - last_heartbeat < 1000;
#else
  return stdio_usb_connected() && heartbeat_seen && now - last_heartbeat < heartbeat_ms;
#endif
}

uint32_t sample_battery() {
  const uint32_t raw = adc_read();
  battery_mv = (raw * config::battery_full_scale_mv + 2047) / 4095;
  return raw;
}

SafetyInputs get_inputs(uint64_t now, const SensorSummary& data, bool moving) {
  SafetyInputs in{};
  in.button_pressed = !button_released();
  in.link_ok = link_ok(now);
  in.sensors_ok = data.sensors_ok &&
      std::all_of(data.distance_valid.begin(), data.distance_valid.end(), [](bool v) { return v; });
  in.sensor_failed = data.sensor_failed;
  if (pose) {
    const auto position = pose->update(now, data, moving);
#ifdef CLEANER_GROUND_TEST
    // 地面台架測試：機身平放時重力垂直於板面，on_board 必為假而無法驗證行駛。
    // 只要求 IMU 姿態資料有效；不得用於黑板實機，CMake 禁止與獨立模式併用。
    in.on_board = position.valid;
    in.fall_detected = false;
#else
    in.on_board = position.valid && position.on_board;
    in.fall_detected = position.fall_detected;
#endif
  }
  const uint32_t raw = sample_battery();
  in.battery_valid = raw != 0 && raw != 4095 && battery_mv >= 8000 && battery_mv <= 17500;
  in.battery_ready = in.battery_valid && plan.low_mv && battery_mv >= plan.low_mv;
  in.battery_critical = in.battery_valid && plan.critical_mv && battery_mv < plan.critical_mv;
  // 低電量優先停止整個任務，避免啟動下一次換排。
  in.low_battery_stop_due = in.battery_valid && plan.low_mv && battery_mv < plan.low_mv;
  in.water_available = water && water->available();
  return in;
}

struct Track {
  uint32_t last_count = 0;
  uint64_t last_progress = 0;
  double rate = 0, integral = 0;
  int direction = 0;
};

std::array<Track, 2> tracks{};
uint64_t encoder_ms = 0;
double forward_mm = 0;
bool moving = false, straight = false;
float heading_target = 0;

bool sample_tracks(uint64_t now, bool baseline = false) {
  std::array<uint32_t, 2> counts{};
  if (!motor::read_count(read_motor_word, left_motor, counts[0]) ||
      !motor::read_count(read_motor_word, right_motor, counts[1])) return false;
  const auto elapsed = now - encoder_ms;
  if (!baseline && (elapsed == 0 || elapsed > 200)) return false;
  const bool translating = tracks[0].direction > 0 && tracks[1].direction > 0;
  for (unsigned i = 0; i < tracks.size(); ++i) {
    auto& track = tracks[i];
    if (baseline) {
      track = Track{counts[i], now};
      continue;
    }
    const uint32_t difference = counts[i] - track.last_count;
    const int64_t delta = difference <= 0x7fffffffU ? difference :
        static_cast<int64_t>(difference) - (int64_t{1} << 32);
    if (std::abs(delta) > static_cast<int64_t>(elapsed) * 60) return false;
    const double distance = 1000.0 * delta / plan.counts_per_m[i];
    track.rate = distance * 1000.0 / elapsed;
    track.last_count = counts[i];
    if (distance * track.direction > 0) track.last_progress = now;
    if (translating) forward_mm += distance * 0.5;
  }
  encoder_ms = now;
  return true;
}

int drive_track(Track& track, double target, uint64_t now) {
  const int direction = (target > 0) - (target < 0);
  if (direction != track.direction || direction == 0) {
    track.integral = 0;
    track.last_progress = now;
    track.direction = direction;
  }
  if (direction == 0) return 0;
  const double error = std::abs(target) - track.rate * direction;
  track.integral = std::clamp(track.integral + error * 0.3, -200.0, 200.0);
  const double duty = 400 + 6 * std::abs(target) + 6 * error + track.integral;
  // M1／M3 前進 PWM 為負，計數方向由實測的有號 counts_per_m 換算。
  return -direction * static_cast<int>(std::clamp(duty, 0.0, double{pwm_limit}));
}

int target_speed(const motor::Packet& packet, unsigned channel) {
  return motor::decode_sample(packet[1 + 2 * channel], packet[2 + 2 * channel]);
}

bool sweep_is_clear(const SensorSummary& data) {
  return std::all_of(data.distance_mm.begin(), data.distance_mm.end(),
      [](uint16_t mm) { return mm >= plan.clearance_mm; });
}

bool write_track_outputs(int left, int right) {
  if (!button_released() || !link_ok(now_ms())) return false;
  stop_ack = false;
  return write_pwm({left, 0, right, 0});
}

bool manual_clearance(ManualMove move, const SensorSummary& data) {
  if (move == ManualMove::forward) return data.distance_mm[0] >= plan.clearance_mm;
  if (move == ManualMove::back) return data.distance_mm[1] >= plan.clearance_mm;
  return sweep_is_clear(data);
}

void drive_manual(uint64_t now, const SafetyInputs& in, const SensorSummary& data) {
  const auto move = *manual_move;
  if (!in.on_board || !in.battery_ready || in.stall_detected ||
      !manual_clearance(move, data)) {
    safety.update(in);
    finish("manual_interlock");
    return;
  }
  if (now_ms() >= manual_until) {
    finish("manual_done");
    return;
  }
  const int speed = std::min(plan.speed_mm_s, 15);
  const int left = move == ManualMove::forward || move == ManualMove::right ? speed : -speed;
  const int right = move == ManualMove::forward || move == ManualMove::left ? speed : -speed;
  moving = true;
  if (!write_track_outputs(drive_track(tracks[0], left, now), drive_track(tracks[1], right, now)))
    finish("output_interlock");
}

// 距離版（編碼器＋IMU）BLE 任務；ToF＋時間模式改用 run_cycle_timed()。
#if defined(CLEANER_BLE_AUTO) && !defined(CLEANER_TIMED_MODE)
unsigned front_distance(const SensorSummary& data) {
  constexpr auto front = static_cast<unsigned>(SensorDirection::front);
  return data.distance_valid[front] ? data.distance_mm[front] : 0;
}

void drive_ble_task(uint64_t now, const SensorSummary& data, const SafetyInputs& in,
                    TurnHeading heading) {
  if (latched_input || !safety.update(in).motion_allowed || !in.water_available ||
      (straight && std::abs(heading.degrees - heading_target) > 30.0f)) {
    finish("interlock");
    return;
  }
  const auto motion = ble_task.step(now, forward_mm, heading.degrees, front_distance(data),
                                    sweep_is_clear(data), stop_ack);
  completed_rows = ble_task.completed;
  if (ble_task.phase == BleCleaningPhase::complete) {
    finish("done");
    if (!stop_ack) ble_task.phase = BleCleaningPhase::fault;
    return;
  }
  if (ble_task.phase == BleCleaningPhase::fault) {
    finish("clearance_or_motion_fault");
    return;
  }
  if (motion == BleCleaningMotion::stop) {
    moving = straight = false;
    for (auto& track : tracks) drive_track(track, 0, now);
    stop_outputs();
    if (!stop_ack) finish("motor_stop_unconfirmed");
    return;
  }
  const bool forward = motion == BleCleaningMotion::forward;
  double left = plan.speed_mm_s, right = plan.speed_mm_s;
  if (forward) {
    if (!straight) heading_target = heading.degrees;
    const double correction = std::clamp((heading.degrees - heading_target) * 0.6,
                                         -left * 0.35, left * 0.35);
    left += correction;
    right -= correction;
  } else {
    const int speed = std::min(plan.speed_mm_s, 20);
    left = motion == BleCleaningMotion::right ? speed : -speed;
    right = -left;
  }
  straight = forward;
  moving = true;
  if (!write_track_outputs(drive_track(tracks[0], left, now), drive_track(tracks[1], right, now))) {
    finish("output_interlock");
    return;
  }
  gpio_put(config::pump_pin, water->limit_pump(now_ms(), forward && ble_task.spray(now, forward_mm)));
}
#endif

[[maybe_unused]] void run_cycle() {
  sample_sensors();
  const auto now = now_ms();
  const auto data = drive_summary(now);
  auto in = get_inputs(now, data, moving);
  if (!sample_tracks(now)) {
    finish("encoder_read_failed");
    return;
  }
  for (const auto& track : tracks) {
    in.stall_detected |= track.direction != 0 && now - track.last_progress >= stall_ms;
  }
  const auto heading = gyro->update(now, data);
  last_heading = heading;
  if (!in.link_ok || in.button_pressed || !in.sensors_ok || !heading.valid) {
    safety.update(in);
    finish("interlock");
    return;
  }
  if (manual_move) {
    drive_manual(now, in, data);
    return;
  }
#if defined(CLEANER_BLE_AUTO) && !defined(CLEANER_TIMED_MODE)
  drive_ble_task(now, data, in, heading);
  return;
#endif
  if (straight && std::abs(heading.degrees - heading_target) > 30.0f)
    in.fall_detected = true;

  const auto out = task->step_by_distance(now, sensors, in, safety, heading,
      {true, forward_mm, now}, sweep_is_clear(data), in.on_board && heading.valid,
      std::strcmp(outcome, "starting") == 0);
  completed_rows = out.completed_rows;
  if (out.phase == ZigzagPhase::done || out.phase == ZigzagPhase::interrupted) {
    finish(out.phase == ZigzagPhase::done ? "done" : "interrupted");
    return;
  }
  outcome = out.phase == ZigzagPhase::cleaning ? "cleaning" : "changing_lane";
  double left = target_speed(out.motors, left_motor);
  double right = target_speed(out.motors, right_motor);
  const bool next_straight = left > 0 && right > 0;
  if (next_straight) {
    if (!straight) heading_target = heading.degrees;
    const double correction = std::clamp((heading.degrees - heading_target) * 0.6,
                                         -left * 0.35, left * 0.35);
    left += correction;
    right -= correction;
  }
  straight = next_straight;
  moving = left != 0 || right != 0;
  const int left_pwm = drive_track(tracks[0], left, now);
  const int right_pwm = drive_track(tracks[1], right, now);
  // 感測和計數讀取後再檢查一次聯鎖，避免在讀取期間斷線仍輸出。
  if (!write_track_outputs(left_pwm, right_pwm)) {
    finish("output_interlock");
    return;
  }
  const bool spray = water->limit_pump(now_ms(), out.pump_on && next_straight &&
                                                   left_pwm != 0 && right_pwm != 0);
  gpio_put(config::pump_pin, spray);
}

bool configure(const char* cursor) {
  // 明確輸入實機量測的幾何、編碼器、陀螺儀安裝和水量校正。
  constexpr long limits[][2] = {{1,64}, {50,4500}, {20,200}, {40,1000}, {5,50},
      {-1000000,1000000}, {-1000000,1000000}, {0,2}, {-1,1}, {1,250}, {1,5000},
      {1,100000}, {12000,16500}, {11000,16000}};
  long input[std::size(limits)]{};
  for (unsigned i = 0; i < std::size(input); ++i) {
    while (*cursor == ' ') ++cursor;
    char* end = nullptr;
    errno = 0;
    input[i] = std::strtol(cursor, &end, 10);
    if (errno || cursor == end || (*end != ' ' && *end != '\0') ||
        input[i] < limits[i][0] || input[i] > limits[i][1]) return false;
    cursor = end;
  }
  while (*cursor == ' ') ++cursor;
  if (*cursor || std::abs(input[5]) < 100 || std::abs(input[6]) < 100 ||
      input[8] == 0 || input[13] >= input[12]) return false;
  plan = {static_cast<unsigned>(input[0]), static_cast<uint16_t>(input[1]),
      static_cast<uint16_t>(input[2]), static_cast<uint16_t>(input[3]), static_cast<int>(input[4]),
      {static_cast<double>(input[5]), static_cast<double>(input[6])},
      static_cast<unsigned>(input[7]), static_cast<int>(input[8]),
      static_cast<uint32_t>(input[9]), static_cast<uint32_t>(input[10]),
      static_cast<uint32_t>(input[11]), static_cast<uint32_t>(input[12]),
      static_cast<uint32_t>(input[13])};
  prepared = false;
  imu_zero = {};
  gyro.reset();
  last_heading = {};
  locked_origin.reset();
  shutdown_tof();
  water.emplace(WaterCalibration{plan.tank_ml, plan.flow_ul_s});
  return true;
}

bool lock_origin() {
  locked_origin.reset();
  stop_outputs();
  if (!prepared || !imu_initialized || !imu_zero.ready() || !stop_ack || !button_released() || latched_input ||
      safety.state() == SafetyState::emergency_stop || !sample_tracks(now_ms(), true)) return false;
  locked_origin = std::array<uint32_t, 2>{tracks[0].last_count, tracks[1].last_count};
  return true;
}

bool ready_to_move(const std::optional<ManualMove>& move) {
  stop_outputs();
  if (!prepared || !stop_ack || !imu_initialized || !imu_zero.ready() ||
      !button_released() || !link_ok(now_ms()) || latched_input) return false;
  sample_sensors();
  const auto now = now_ms();
  const auto data = drive_summary(now);
  const auto in = get_inputs(now, data, false);
  if (!in.sensors_ok || !in.on_board || !in.battery_ready || !in.link_ok || in.button_pressed ||
      safety.state() == SafetyState::emergency_stop ||
      !(move ? manual_clearance(*move, data) :
               (data.distance_valid[0] && data.distance_mm[0] >= stop_mm)) ||
      !sample_tracks(now, true)) return false;
  gyro.emplace(GyroCalibration{plan.axis, plan.left_positive, 0, 200, 200});
  last_heading = gyro->update(now, data);
  return last_heading.valid;
}

bool start(TurnCommand first_side) {
  const auto expected_origin = locked_origin;
  locked_origin.reset();
  if (!expected_origin || !water || !water->available() || !ready_to_move(std::nullopt))
    return false;
  if (*expected_origin != std::array<uint32_t, 2>{tracks[0].last_count, tracks[1].last_count}) {
    outcome = "origin_changed";
    return false;
  }

  const int turn_speed = std::min(plan.speed_mm_s, 20);
  const LaneConfig lane{{active_tracks, turn_speed, turn_timeout_ms, 200, true},
      plan.pitch_mm, plan.clearance_mm, turn_speed, transfer_timeout_ms, 200};
  task.emplace(plan.rows, first_side, row_timeout_ms,
      std::array<int, 4>{plan.speed_mm_s, 0, plan.speed_mm_s, 0},
      SprayConfig{true, 3000, plan.spray_ms}, lane, RowDistanceConfig{plan.row_mm, 300});
  forward_mm = 0;
  completed_rows = 0;
  straight = moving = false;
  outcome = "starting";
  next_cycle = encoder_ms + control_ms;
  active = true;
  ++run_sequence;
  return true;
}

bool start_manual(ManualMove move) {
  locked_origin.reset();
  if (!ready_to_move(move)) return false;
  manual_move = move;
  manual_until = encoder_ms + manual_ms;
  forward_mm = 0;
  moving = straight = false;
  next_cycle = encoder_ms + control_ms;
  outcome = "manual";
  active = true;
  ++manual_sequence;
  return true;
}

#ifdef CLEANER_STANDALONE
void service_local_start(uint64_t now) {
  const bool pressed = !gpio_get(local_start_gpio);
  if (active) {
    if (pressed) finish("stopped");
    return;
  }
  if (!plan.rows || latched_input || !button_released() ||
      safety.state() == SafetyState::emergency_stop) {
    local_button.inhibit(now);
    return;
  }
  if (!local_button.update(now, pressed)) return;
  if (locked_origin) {
    local_authorized = true;
    if (!start(first_local_turn)) finish("local_start_rejected");
    return;
  }
  stop_outputs();
  if (!stop_ack) {
    outcome = "motor_stop_unconfirmed";
    return;
  }
  const auto result = prepare_sensors();
  prepared = !result.error;
  local_button.inhibit(now_ms());
  // 第一個手勢由操作者確認機身已定位、水已補滿。
  if (prepared && preparation_allowed() && water->confirm_full(now_ms()) && lock_origin()) {
    outcome = "local_ready";
  } else {
    prepared = false;
    shutdown_tof();
    finish(result.error ? result.error : "local_prepare_rejected");
  }
}
#endif

void print_status() {
  sample_battery();
  printf("auto_state=%s prepared=%d active=%d rows=%u planned_rows=%u stop_write_ack=%d "
         "battery_mv=%lu estop=%d water_available=%d auto_sequence=%lu origin_locked=%d "
         "estop_released=%d manual_capable=%d standalone=%d ble_control=%d "
         "imu_ready=%d imu_zeroed=%d ble_ready=%d "
         "heading_valid=%d heading_cdeg=%ld manual_sequence=%lu pump_output=%d\n",
         outcome, prepared, active, completed_rows, plan.rows, stop_ack,
         static_cast<unsigned long>(battery_mv),
         latched_input || safety.state() == SafetyState::emergency_stop,
         water && water->available(), static_cast<unsigned long>(run_sequence),
         locked_origin.has_value(), button_released(), !standalone && !ble_control,
         standalone, ble_control, imu_initialized,
         imu_initialized && imu_zero.ready(), ble_started, active && last_heading.valid,
         active && last_heading.valid ? std::lround(last_heading.degrees * 100) : 0L,
         static_cast<unsigned long>(manual_sequence), gpio_get_out_level(config::pump_pin));
}

void print_imu() {
  const char* error = ensure_imu();
  ImuSample sample{};
  if (!error) {
    sleep_ms(12);
    error = read_imu(sample);
    if (error && std::strcmp(error, "not_ready") != 0) imu_initialized = false;
  }
  if (error) {
    printf("imu_read: %s\n", error);
    return;
  }
  sample = imu_zero.correct(sample);
  const auto& g = sample.acceleration_g;
  const auto& rate = sample.angular_velocity_dps;
  double roll = 0, pitch = 0;
  printf("accel_g=%.3f,%.3f,%.3f gyro_dps=%.2f,%.2f,%.2f zeroed=%d",
         g[0], g[1], g[2], rate[0], rate[1], rate[2], imu_zero.ready());
  if (gravity_angles(sample, roll, pitch))
    printf(" roll_deg=%.1f pitch_deg=%.1f\n", roll, pitch);
  else
    puts(" tilt_unavailable=1");
}

void print_ranges() {
  if (!prepared) {
    puts("tof_result: not_prepared");
    return;
  }
  sample_sensors();
  const auto data = sensors.summary(now_ms());
  constexpr const char* directions[] = {"front", "back", "left", "right"};
  for (unsigned i = 0; i < tof::addresses.size(); ++i) {
    if (data.distance_valid[i]) printf("%s mm=%u\n", directions[i], data.distance_mm[i]);
    else if (tof_far[i]) printf("%s far\n", directions[i]);
    else printf("%s invalid\n", directions[i]);
  }
}

PrepareResult prepare_task() {
  locked_origin.reset();
  stop_outputs();
  const auto result = !plan.rows ? PrepareResult{"setup_required"} :
      (!stop_ack ? PrepareResult{"motor_stop_unconfirmed"} :
       (!button_released() ? PrepareResult{"button_pressed"} : prepare_sensors()));
  prepared = !result.error;
  if (!prepared) shutdown_tof();
  return result;
}

bool reset_task() {
  if (prepared) sample_sensors();
  const auto now = now_ms();
  const auto in = get_inputs(now, drive_summary(now), false);
  if (!stop_ack || !in.sensors_ok || !in.on_board || !in.battery_ready ||
      !in.link_ok || in.button_pressed) return false;
  const auto result = safety.request_reset(in);
  if (result != ResetResult::ok && result != ResetResult::not_estopped) return false;
  latched_input = 0;
  locked_origin.reset();
  outcome = "idle";
  return true;
}

#ifdef CLEANER_BLE_AUTO
void clear_tof_diagnostics() {
  if (diagnostic_tof_mask) shutdown_tof();
  diagnostic_tof_mask = 0;
  diagnostic_tof_error_index = 0;
  sensors = SensorMonitor({200, 10, stop_mm});
  tof_far = {};
}

void set_diagnostic_tof(uint8_t selected) {
  clear_tof_diagnostics();
  recover_sensor_bus();
  front_diagnostic_mm = 0;
  front_diagnostic_status = 0;
  front_diagnostic = FrontDiagnostic::idle;
  if (!selected) return;

  const auto enable = [](unsigned index, bool on) {
    set_xshut(index, on);
  };
  const auto read_id = [](uint8_t addr, uint8_t& id) { return read_sensor(addr, 0xc0, &id, 1); };
  const auto assigned = tof::assign_selected(selected, enable, read_id, write_sensor,
                                               xshut_wait);
  if (assigned.error) {
    front_diagnostic = FrontDiagnostic::address;
    if (std::string_view{assigned.error} == "default_address_still_active") {
      front_diagnostic_status = static_cast<uint8_t>(FrontAddressDetail::default_active);
    } else {
      diagnostic_tof_error_index = assigned.index + 1;
    }
    return;
  }
  RangeBus bus{read_sensor, write_sensor_block, now_ms, preparation_allowed};
  const auto ranging = tof::start_selected(selected, bus, shutdown_tof, [] { watchdog_update(); });
  if (ranging.error) {
    front_diagnostic = FrontDiagnostic::initialization;
    diagnostic_tof_error_index = ranging.index + 1;
    return;
  }
  diagnostic_tof_mask = selected;
}

// 單獨釋放前方 GP13 的 XSHUT。量測結束後恢復四顆 ToF 關閉，不改變行駛準備狀態。
FrontDiagnostic diagnose_front() {
  recover_sensor_bus();
  front_diagnostic_status = 0;
  front_diagnostic_mm = 0;
  shutdown_tof();
  bool front_released = false;
  bool front_level_high = false;
  bool front_replied = false;
  const auto enable = [&](unsigned index, bool on) {
    if (index == 0) front_released = on;
    set_xshut(index, on);
  };
  const auto read_id = [&](uint8_t addr, uint8_t& id) {
    const bool received = read_sensor(addr, 0xc0, &id, 1);
    if (front_released && addr == 0x29) {
      front_level_high = gpio_get(config::tof_xshut[0]);
      front_replied = received;
    }
    return received;
  };
  if (const auto result = tof::assign_addresses<1>(enable, read_id, write_sensor,
                                                   xshut_wait); result.error) {
    const std::string_view reason = result.error;
    auto detail = FrontAddressDetail::unknown;
    if (reason == "default_address_still_active") detail = FrontAddressDetail::default_active;
    if (reason == "address_in_use") detail = FrontAddressDetail::assigned_active;
    if (reason == "id_failed") {
      detail = !front_level_high ? FrontAddressDetail::shutdown_low :
          !front_replied ? FrontAddressDetail::no_id_reply : FrontAddressDetail::unexpected_id;
    }
    if (reason == "address_write_failed") detail = FrontAddressDetail::address_write;
    if (reason == "address_verify_failed") detail = FrontAddressDetail::address_readback;
    if (reason == "final_verify_failed") detail = FrontAddressDetail::final_readback;
    front_diagnostic_status = static_cast<uint8_t>(detail);
    return FrontDiagnostic::address;
  }
  RangeBus bus{read_sensor, write_sensor_block, now_ms, preparation_allowed};
  if (tof::start_group<1>(bus, shutdown_tof, [] { watchdog_update(); }).error)
    return FrontDiagnostic::initialization;

  auto diagnostic = FrontDiagnostic::timeout;
  const auto until = now_ms() + 250;
  while (now_ms() < until && preparation_allowed()) {
    watchdog_update();
    const auto frame = tof::read_result(tof::addresses[0], read_sensor, write_sensor);
    if (frame.state == tof::ResultState::sample) {
      front_diagnostic_status = frame.device_status;
      diagnostic = FrontDiagnostic::invalid;
      if (frame.device_status == 11 && frame.raw_mm > 0 && frame.raw_mm < 8190) {
        front_diagnostic_mm = frame.raw_mm;
        diagnostic = FrontDiagnostic::ok;
        break;
      }
    } else if (frame.state != tof::ResultState::not_ready) {
      diagnostic = frame.state == tof::ResultState::bus_error ?
          FrontDiagnostic::bus : FrontDiagnostic::interrupt;
      break;
    }
    sleep_ms(10);
  }
  shutdown_tof();
  return diagnostic;
}

// BLE 回報距離：0 為無有效讀值，0xFFFF 代表通訊正常但超出量程（行駛判斷視為淨空）。
constexpr uint16_t ble_far_mm = 0xffff;

void report_bluetooth(bool working = false) {
  const auto now = now_ms();
  std::array<uint16_t, 4> tof_mm{};
#ifdef CLEANER_TIMED_MODE
  // 時間模式（2026-12-21）：回報每顆已啟用 ToF 在 250 ms 內的讀值，供網頁估算位置。
  // 超出量程或無效量測（記為 far_range_mm）回報 0xFFFF，沒有新鮮讀值回報 0。
  for (unsigned i = 0; i < tof_mm.size(); ++i) {
    if (!prepared || !(i == 0 || (timed_tof_mask & (1u << i)))) continue;
    const unsigned mm = timed_tof_mm(i, now);
    tof_mm[i] = !mm ? 0 : (mm == far_range_mm ? ble_far_mm : static_cast<uint16_t>(mm));
  }
#else
  const auto data = sensors.summary(now);
  const auto drive = drive_summary(now);
  for (unsigned i = 0; i < tof_mm.size(); ++i) {
    if (!((diagnostic_tof_mask & (1u << i)) || prepared)) continue;
    if (data.distance_valid[i]) tof_mm[i] = data.distance_mm[i];
    else if (drive.distance_valid[i]) tof_mm[i] = ble_far_mm;
  }
#endif
  auto_ble_report(working, prepared, active, stop_ack,
      latched_input || safety.state() == SafetyState::emergency_stop,
#ifdef CLEANER_TIMED_MODE
      locked_origin.has_value(), true, ble_task.completed, ble_task.planned,  // 不估算用水。
#else
      locked_origin.has_value(), water && water->available(), ble_task.completed, ble_task.planned,
#endif
      ble_calibrated(), static_cast<uint8_t>(ble_task.phase),
      ble_calibrated() ? tof_mm[0] : front_diagnostic_mm,
      static_cast<uint8_t>(front_diagnostic), front_diagnostic_status, tof_mm,
#ifdef CLEANER_TIMED_MODE
      prepared ? timed_tof_mask : diagnostic_tof_mask, diagnostic_tof_error_index);  // 前方必定啟用。
#else
      prepared ? 15 : diagnostic_tof_mask, diagnostic_tof_error_index);
#endif
}

// 藍牙校正量測（2026-12-16）：機身 VSYS 已固定接 Mini-360，接上機器人時 USB 不穩，
// 因此把 clean_setup 需要的實測量（左右編碼器、IMU、電池）改由 BLE 唯讀特徵 08 提供。
// 只讀取感測器，不寫入馬達或水泵；行駛中不更新，避免占用控制迴圈時間。
// 封包（小端序）：[0]=1 版本，[1]=旗標(bit0 編碼器、bit1 IMU、bit2 電池 ADC 有效)，
// [2..5] M1 累計、[6..9] M3 累計，[10..15] 角速度 XYZ（0.01 °/s），
// [16..21] 加速度 XYZ（0.001 g），[22..23] 電池 mV，[24] 更新序號。
std::array<uint8_t, auto_ble_calibration_size> calibration_frame{2};
uint64_t next_calibration = 0, imu_retry_at = 0;

void put_u32(unsigned offset, uint32_t value) {
  for (unsigned i = 0; i < 4; ++i) calibration_frame[offset + i] = static_cast<uint8_t>(value >> (8 * i));
}

void put_i16(unsigned offset, float value) {
  const auto clamped = static_cast<int16_t>(std::clamp(std::lround(value), -32767L, 32767L));
  const auto raw = static_cast<uint16_t>(clamped);
  calibration_frame[offset] = static_cast<uint8_t>(raw);
  calibration_frame[offset + 1] = static_cast<uint8_t>(raw >> 8);
}

// bit4 噴水總開關、bit5 水泵輸出中：只是 GPIO 狀態，行駛中也更新，讓網頁看得到水泵即時狀態。
uint8_t spray_flags(uint8_t flags) {
#ifdef CLEANER_TIMED_MODE
  flags = spray_enabled ? (flags | 16) : (flags & ~16);
  flags = gpio_get_out_level(config::pump_pin) ? (flags | 32) : (flags & ~32);
#endif
  return flags;
}

void update_calibration(uint64_t now) {
  if (active || now < next_calibration) {
    const auto flags = spray_flags(calibration_frame[1]);
    if (flags != calibration_frame[1]) {
      calibration_frame[1] = flags;
      auto_ble_calibration(calibration_frame);
    }
    return;
  }
  next_calibration = now + 100;
  uint8_t flags = calibration_frame[1] & 2;  // IMU 暫未就緒時保留上一筆。
  std::array<uint32_t, 2> counts{};
  if (motor::read_count(read_motor_word, left_motor, counts[0]) &&
      motor::read_count(read_motor_word, right_motor, counts[1])) {
    flags |= 1;
    put_u32(2, counts[0]);
    put_u32(6, counts[1]);
  } else {
    flags &= ~1;
  }
  ImuSample sample{};
  bool imu_ok = flags & 2;  // 預設沿用上一筆狀態（資料尚未就緒時不覆寫）。
  bool fresh = false;       // 本次是否取得新樣本。
  if (prepared) {
    // 準備後由 sample_sensors() 定期讀取，避免兩處搶讀 MPU-6050 的資料就緒旗標。
    const auto data = sensors.summary(now);
    imu_ok = fresh = data.imu_valid;
    sample = data.imu;
  } else {
    if (!imu_initialized && now >= imu_retry_at) {
      imu_retry_at = now + 1000;  // 未接或初始化失敗時每秒重試一次，避免阻塞主迴圈。
      ensure_imu();
    }
    if (!imu_initialized) {
      imu_ok = false;
    } else if (const auto error = read_imu(sample); !error) {
      imu_ok = fresh = true;
    } else if (std::strcmp(error, "not_ready") != 0) {
      imu_initialized = false;
      imu_ok = false;
    }
  }
  if (fresh) {
    for (unsigned axis = 0; axis < 3; ++axis) {
      put_i16(10 + 2 * axis, sample.angular_velocity_dps[axis] * 100.0f);
      put_i16(16 + 2 * axis, sample.acceleration_g[axis] * 1000.0f);
    }
  }
  flags = imu_ok ? (flags | 2) : (flags & ~2);
  const uint32_t raw = sample_battery();
  if (raw != 0 && raw != 4095) flags |= 4;
  calibration_frame[22] = static_cast<uint8_t>(battery_mv);
  calibration_frame[23] = static_cast<uint8_t>(battery_mv >> 8);
  if (calib_driving) flags |= 8;  // bit3：校正動作中。
  flags = spray_flags(flags);
  // v2 擴充：[25] 模式（1 = 舊版 ToF＋時間、2 = ToF＋時間 Z 字），[26] 出力 %，
  // [27] 每行時間上限 × 100 ms，[28..29] 轉 90° ms，[30..31] 換行前進 ms（模式 1 為左轉 180° ms）。
#ifdef CLEANER_TIMED_MODE
  calibration_frame[25] = 2;
  calibration_frame[26] = static_cast<uint8_t>(timed_duty_percent);
  calibration_frame[27] = static_cast<uint8_t>(ble_task.config.segment_ms / 100);
  calibration_frame[28] = static_cast<uint8_t>(ble_task.config.turn90_ms);
  calibration_frame[29] = static_cast<uint8_t>(ble_task.config.turn90_ms >> 8);
  calibration_frame[30] = static_cast<uint8_t>(ble_task.config.shift_ms);
  calibration_frame[31] = static_cast<uint8_t>(ble_task.config.shift_ms >> 8);
#endif
  calibration_frame[32] = last_stop_code;
  calibration_frame[1] = flags;
  ++calibration_frame[24];
  auto_ble_calibration(calibration_frame);
}

#ifdef CLEANER_TIMED_MODE
// 依動作產生 PWM。M1 左履帶、M3 右履帶，兩路負值為前進（config::bench_drive_duty 同一慣例）。
std::array<int, 4> timed_pwm(BleCleaningMotion motion) {
  const int duty = static_cast<int>(36 * timed_duty_percent);  // 3600 = 100%。
  switch (motion) {
    case BleCleaningMotion::forward: return {-duty, 0, -duty, 0};
    case BleCleaningMotion::right: return {-duty, 0, duty, 0};   // 左前右後 = 原地右轉。
    case BleCleaningMotion::left: return {duty, 0, -duty, 0};    // 左後右前 = 原地左轉。
    default: return {};
  }
}

// 位址檢查失敗原因對應到網頁顯示的細項（與 diagnose_front() 相同編碼）。
uint8_t address_detail(std::string_view reason) {
  auto detail = FrontAddressDetail::unknown;
  if (reason == "default_address_still_active") detail = FrontAddressDetail::default_active;
  if (reason == "address_in_use") detail = FrontAddressDetail::assigned_active;
  if (reason == "id_failed") detail = FrontAddressDetail::no_id_reply;
  if (reason == "address_write_failed") detail = FrontAddressDetail::address_write;
  if (reason == "address_verify_failed") detail = FrontAddressDetail::address_readback;
  if (reason == "final_verify_failed") detail = FrontAddressDetail::final_readback;
  return static_cast<uint8_t>(detail);
}

// 準備：送零確認後嘗試四向測距。前方必須成功，其他方向失敗會排除後重試。
// 失敗時把失敗方向與階段寫入 BLE 診斷欄位，網頁「四向 ToF」下方會顯示原因。
bool prepare_timed() {
  locked_origin.reset();
  prepared = false;
  stop_outputs();
  if (!stop_ack || !button_released()) return false;
  if (diagnostic_tof_mask) clear_tof_diagnostics();
  shutdown_tof();       // 先讓所有 ToF 重置。
  recover_sensor_bus(); // 再解開可能被壓住的 SDA。
  sensors = SensorMonitor({200, 10, stop_mm});
  tof_far = {};
  tof_ok_ms = {};
  const auto enable = [](unsigned index, bool on) {
    set_xshut(index, on);
  };
  const auto read_id = [](uint8_t addr, uint8_t& id) { return read_sensor(addr, 0xc0, &id, 1); };
  front_diagnostic = FrontDiagnostic::idle;
  front_diagnostic_status = 0;
  diagnostic_tof_error_index = 0;
  timed_tof_mask = 0;
  // 2026-12-21：先嘗試四顆一起啟用，供網頁以四向距離估算位置。
  // 後、左、右任一顆失敗就把它排除後重試；前方失敗（或匯流排異常）則準備失敗，與原本相同。
  uint8_t selected = 0x0f;
  bool ok = false;
  for (int attempt = 0; attempt < 4 && !ok; ++attempt) {
    watchdog_update();
    const auto assigned = tof::assign_selected(selected, enable, read_id, write_sensor, xshut_wait);
    if (assigned.error) {
      const bool front_failed = assigned.index == 0 ||
          std::string_view{assigned.error} == "default_address_still_active";
      if (front_failed) {
        front_diagnostic = FrontDiagnostic::address;
        front_diagnostic_status = address_detail(assigned.error);
        diagnostic_tof_error_index = 1;  // 1 = 前方（GP13）。
        break;
      }
      selected &= static_cast<uint8_t>(~(1u << assigned.index));  // 排除失敗的選用感測器。
      continue;
    }
    RangeBus bus{read_sensor, write_sensor_block, now_ms, preparation_allowed};
    const auto ranging = tof::start_selected(selected, bus, shutdown_tof, [] { watchdog_update(); });
    if (ranging.error) {
      if (ranging.index == 0) {
        front_diagnostic = FrontDiagnostic::initialization;
        diagnostic_tof_error_index = 1;
        break;
      }
      selected &= static_cast<uint8_t>(~(1u << ranging.index));
      continue;
    }
    ok = true;
  }
  timed_tof_mask = ok ? selected : 0;
  prepared = ok;
  if (!ok) shutdown_tof();
  return ok;
}

// 行駛中前方 ToF 失去讀值時的自動恢復：已停車狀態下解鎖 I²C、重新開啟前方 ToF，
// 並等待第一筆新讀值。成功回傳 true，讓任務從原階段繼續。
bool recover_front_tof() {
  stop_outputs();
  if (!stop_ack || latched_input || !button_released()) return false;
  shutdown_tof();
  recover_sensor_bus();
  timed_tof_mask = 1;  // 恢復只重新開啟前方；其他方向停止回報，直到下次「準備」。
  const auto enable = [](unsigned index, bool on) { set_xshut(index, on); };
  const auto read_id = [](uint8_t addr, uint8_t& id) { return read_sensor(addr, 0xc0, &id, 1); };
  if (tof::assign_addresses<1>(enable, read_id, write_sensor, xshut_wait).error) return false;
  RangeBus bus{read_sensor, write_sensor_block, now_ms, preparation_allowed};
  if (tof::start_group<1>(bus, shutdown_tof, [] { watchdog_update(); }).error) return false;
  const auto until = now_ms() + 200;
  while (now_ms() < until) {
    watchdog_update();
    sample_tof(0);
    if (timed_front_mm(now_ms())) return true;
    sleep_ms(10);
  }
  return false;
}

unsigned tof_recoveries = 0;  // 本次任務已自動恢復次數。

bool lock_origin_timed() {
  locked_origin.reset();
  stop_outputs();
  if (!prepared || !stop_ack || !button_released() || latched_input) return false;
  locked_origin = std::array<uint32_t, 2>{};  // 不使用編碼器，只代表操作者已確認起點。
  return true;
}

bool start_timed(unsigned segments) {
  const bool origin = locked_origin.has_value();
  locked_origin.reset();  // 啟動會消耗起點確認。
  stop_outputs();
  const auto now = now_ms();
  if (!origin || !prepared || !ble_calibrated() || !stop_ack || !button_released() ||
      latched_input || !link_ok(now)) return false;
  sample_sensors();
  const auto t = now_ms();
  const unsigned front = timed_front_mm(t);
  if (!front) return false;  // 前方沒有讀值不能起步。
  // 起點貼著邊框也可以開始（2026-12-21）：前方太近時任務會先原地轉向淨空的方向。
  const auto optional_mm = [&](unsigned index) {
    return (timed_tof_mask & (1u << index)) ? timed_tof_mm(index, t) : 0u;
  };
  if (!ble_task.start(segments, true, t, front, optional_mm(1), optional_mm(2), optional_mm(3)))
    return false;
  tof_recoveries = 0;
  completed_rows = 0;
  moving = straight = false;
  outcome = "starting";
  next_cycle = now_ms();
  active = true;
  ++run_sequence;
  return true;
}

// 每 40 ms：讀 ToF → 聯鎖 → 狀態機 → 輸出馬達與水泵。
void run_cycle_timed() {
  sample_sensors();  // 前方 GP13 必讀；其他方向僅供網頁定位。
  auto now = now_ms();
  if (!button_released() || latched_input) {
    finish("estop");
    return;
  }
  if (!link_ok(now)) {
    finish("link_lost");
    return;
  }
  unsigned front = timed_front_mm(now);
  if (!front) {
    // 先停車，最多自動恢復 3 次。恢復期間仍沿用實際收到的心跳期限。
    if (tof_recoveries >= 3) {
      finish("tof_fault");
      return;
    }
    ++tof_recoveries;
    if (!recover_front_tof()) {
      finish(!stop_ack ? "motor_stop_unconfirmed" :
             (!button_released() || latched_input) ? "estop" : "tof_recovery_failed");
      return;
    }
    // 保持零輸出，先回主迴圈處理待收的急停／斷線。下個週期重新檢查聯鎖，
    // 不得僅憑 GATT 尚連線就替控制端延長心跳。
    return;
  }
  // 左右 ToF 只用於第一次到邊時選擇轉向；未啟用或沒有新鮮讀值時傳 0，任務改用「先右轉、擋住再掉頭」。
  const auto side_mm = [&](unsigned index) {
    return (timed_tof_mask & (1u << index)) ? timed_tof_mm(index, now) : 0u;
  };
  const auto motion = ble_task.step(now, front, side_mm(2), side_mm(3), stop_ack);
  completed_rows = ble_task.completed;
  if (ble_task.phase == BleCleaningPhase::complete) {
    finish("done");
    if (!stop_ack) ble_task.phase = BleCleaningPhase::fault;
    return;
  }
  if (ble_task.phase == BleCleaningPhase::fault) {
    finish("tof_fault");
    return;
  }
  if (motion == BleCleaningMotion::stop) {
    moving = false;
    ble_task.pump(now, false);  // 停車：噴水週期下次移動時重新從「開」開始。
    stop_outputs();
    outcome = ble_task.phase == BleCleaningPhase::blocked ? "blocked" : "checking";
    if (!stop_ack) finish("motor_stop_unconfirmed");
    return;
  }
  stop_ack = false;
  moving = true;
  outcome = motion == BleCleaningMotion::forward ? "cleaning" : "turning";
  const auto pwm = timed_pwm(motion);
  if (!write_pwm(pwm) && !write_pwm(pwm)) {  // 寫入失敗重試一次。
    finish("output_interlock");
    return;
  }
  // 馬達寫入成功（確定在移動）才噴：開 2 秒、關 2 秒；總開關關閉時不噴。
  gpio_put(config::pump_pin, ble_task.pump(now, true) && spray_enabled);
}
#else
bool start_ble_task(unsigned segments) {
  if (!ble_calibrated() || segments == 0 || segments > BleCleaningTask::max_segments) return false;
  const auto expected_origin = locked_origin;
  locked_origin.reset();
  if (!expected_origin || !water || !water->available() || !ready_to_move(std::nullopt)) return false;
  if (*expected_origin != std::array<uint32_t, 2>{tracks[0].last_count, tracks[1].last_count})
    return false;
  const auto now = now_ms();
  if (!safety.request_enable(get_inputs(now, drive_summary(now), false)) ||
      !ble_task.start(segments, ble_calibrated(), now)) return false;
  forward_mm = 0;
  completed_rows = 0;
  straight = moving = false;
  outcome = "starting";
  next_cycle = encoder_ms + control_ms;
  active = true;
  ++run_sequence;
  return true;
}
#endif

void service_bluetooth() {
  if (auto_ble_interrupted()) {
    heartbeat_seen = false;
    if (diagnostic_tof_mask) clear_tof_diagnostics();
    if (active || locked_origin || calib_driving) finish("link_lost");
  }
  const auto command = auto_ble_take_command();
  const auto op = command.op;
  if (op == AutoBleOp::none) return;
  if (op == AutoBleOp::keep_alive) {
    if (active && link_ok(now_ms())) last_heartbeat = now_ms();
    return;
  }
  bool accepted = false;
  if (op == AutoBleOp::stop || op == AutoBleOp::estop) {
    if (op == AutoBleOp::estop) latched_input = 1;
    if (diagnostic_tof_mask) clear_tof_diagnostics();
    finish(op == AutoBleOp::estop ? "estop" : "stopped");
    accepted = stop_ack;
  } else if (op == AutoBleOp::resume && active && ble_task.phase == BleCleaningPhase::blocked) {
#ifdef CLEANER_TIMED_MODE
    sample_sensors();
    const auto now = now_ms();
    accepted = !latched_input && button_released() &&
        ble_task.resume(now, 0, timed_front_mm(now), stop_ack);
    if (accepted) last_heartbeat = now;
#else
    sample_sensors();
    const auto now = now_ms();
    const auto data = drive_summary(now);
    const auto inputs = get_inputs(now, data, false);
    accepted = !latched_input && inputs.water_available &&
        safety.update(inputs).motion_allowed &&
        ble_task.resume(now, forward_mm, front_distance(data), stop_ack);
    if (accepted) last_heartbeat = now;
#endif
#ifdef CLEANER_TIMED_MODE
  } else if (op == AutoBleOp::set_spray) {  // 總開關運轉中也可切換；關閉立即關泵。
    spray_enabled = command.argument == 1;
    if (!spray_enabled) gpio_put(config::pump_pin, false);
    accepted = true;
#endif
  } else if (!active && auto_ble_connected() && button_released()) {
    last_heartbeat = now_ms();
    heartbeat_seen = true;
    switch (op) {
      case AutoBleOp::set_tof_mask:
        if (!ble_calibrated() && !prepared && !latched_input) {
          report_bluetooth(true);
          set_diagnostic_tof(command.argument);
          accepted = true;
        }
        break;
      case AutoBleOp::diagnose_front:
        if (!ble_calibrated() && !prepared && !latched_input && !diagnostic_tof_mask) {
          report_bluetooth(true);
          front_diagnostic = diagnose_front();
          accepted = true;  // 代表完成診斷；量測結果由診斷欄位回報。
        }
        break;
#ifdef CLEANER_TIMED_MODE
      case AutoBleOp::prepare:
        report_bluetooth(true);
        accepted = ble_calibrated() && prepare_timed();
        break;
      case AutoBleOp::lock_origin:
        accepted = ble_calibrated() && lock_origin_timed();
        break;
      case AutoBleOp::start_segments:
        accepted = start_timed(command.argument);
        break;
      case AutoBleOp::set_segment:
        ble_task.config.segment_ms = 100u * command.argument;
        accepted = true;
        break;
      case AutoBleOp::set_turn90:
        ble_task.config.turn90_ms = 20u * command.argument;
        accepted = true;
        break;
      case AutoBleOp::set_turn180:  // Z 字模式沿用此指令設定換行前進時間（× 20 ms）。
        ble_task.config.shift_ms = 20u * command.argument;
        accepted = true;
        break;
      case AutoBleOp::set_duty:
        timed_duty_percent = command.argument;
        accepted = true;
        break;
      case AutoBleOp::calib_turn_right:
      case AutoBleOp::calib_turn_left:
      case AutoBleOp::calib_reverse:
#else
      case AutoBleOp::prepare:
        report_bluetooth(true);
        accepted = ble_calibrated() && !prepare_task().error && water && water->confirm_full(now_ms());
        break;
      case AutoBleOp::lock_origin:
        accepted = ble_calibrated() && lock_origin();
        break;
      case AutoBleOp::start_segments:
        accepted = start_ble_task(command.argument);
        break;
#endif
      case AutoBleOp::calib_drive: {
        // 校正動作：前進（× 100 ms）或 ToF＋時間模式的轉向測試（× 20 ms）。
        // 不啟用水泵、不需校正計畫；GP14 急停、BLE 斷線、逾時或任何停止指令都會送零。
#ifdef CLEANER_TIMED_MODE
        const auto motion = op == AutoBleOp::calib_turn_right ? BleCleaningMotion::right :
            op == AutoBleOp::calib_turn_left ? BleCleaningMotion::left : BleCleaningMotion::forward;
        auto pwm = timed_pwm(motion);
        if (op == AutoBleOp::calib_reverse) for (auto& value : pwm) value = -value;  // 後退 = 前進反向。
#else
        const auto pwm = config::bench_drive_duty;
#endif
        const uint32_t unit_ms = op == AutoBleOp::calib_drive || op == AutoBleOp::calib_reverse ? 100 : 20;
        stop_outputs();
        if (stop_ack && !latched_input && !diagnostic_tof_mask) {
          stop_ack = false;
          calib_pwm = pwm;
          calib_driving = write_pwm(calib_pwm);
          if (calib_driving) {
            calib_until = now_ms() + unit_ms * command.argument;
            calib_refresh = now_ms() + 100;
          } else {
            stop_outputs();
          }
          accepted = calib_driving;
        }
        break;
      }
      case AutoBleOp::reset:
#ifdef CLEANER_TIMED_MODE
        // 急停須已放開；解除後須重新確認起點。
        stop_outputs();
        accepted = stop_ack && button_released();
        if (accepted) {
          latched_input = 0;
          locked_origin.reset();
          outcome = "idle";
        }
#else
        accepted = reset_task();
#endif
        break;
      default:
        break;
    }
  }
  auto_ble_result(accepted);
}
#endif

void command(std::string_view line) {
  if (line == "status") {
    print_status();
    return;
  }
  if (line == "heartbeat") {
#ifndef CLEANER_BLE_AUTO
    last_heartbeat = now_ms();
    heartbeat_seen = true;
#endif
    return;
  }
  if (line == "stop" || line == "estop") {
    if (line == "estop") latched_input = 1;
    finish(line == "estop" ? "estop" : "stopped");
    print_status();
    return;
  }
  // 運轉中不接受會阻塞 USB 或重新配置周邊的命令。
  if (active) return;
#if defined(CLEANER_STANDALONE) || defined(CLEANER_BLE_AUTO)
  // USB 可以做診斷與停止。準備及啟動走此建置選用的控制通道。
  if (line != "imu_read" && line != "tof_read") return;
#endif
  constexpr std::string_view prefix = "clean_setup ";
  if (line.substr(0, prefix.size()) == prefix) {
    puts(configure(line.data() + prefix.size()) ? "setup_ok" : "setup_rejected");
  } else if (line == "prepare") {
    const auto result = prepare_task();
    if (prepared) {
      puts("prepare_ok");
    } else {
      if (result.tof_index >= 0)
        printf("prepare_failed %s tof_index=%d\n", result.error, result.tof_index);
      else
        printf("prepare_failed %s\n", result.error);
    }
  } else if (line == "water_full") {
    puts(water && water->confirm_full(now_ms()) ? "water_full_ok" : "water_full_rejected");
  } else if (line == "lock_origin") {
    puts(lock_origin() ? "origin_locked" : "origin_rejected");
  } else if (line == "start_left" || line == "start_right") {
    if (!start(line == "start_left" ? TurnCommand::left : TurnCommand::right))
      puts("start_rejected");
  } else if (line == "manual_forward" || line == "manual_back" ||
             line == "manual_left" || line == "manual_right") {
    const auto move = line == "manual_forward" ? ManualMove::forward :
        line == "manual_back" ? ManualMove::back :
        line == "manual_left" ? ManualMove::left : ManualMove::right;
    puts(start_manual(move) ? "manual_started" : "manual_rejected");
  } else if (line == "imu_read") {
    print_imu();
  } else if (line == "tof_read") {
    print_ranges();
  } else if (line == "reset") {
    puts(reset_task() ? "reset_ok" : "reset_rejected");
  }
}

void init_i2c(i2c_inst_t* bus, unsigned sda, unsigned scl, uint32_t frequency) {
  i2c_init(bus, frequency);
  gpio_set_function(sda, GPIO_FUNC_I2C);
  gpio_set_function(scl, GPIO_FUNC_I2C);
  gpio_pull_up(sda);
  gpio_pull_up(scl);
}
}  // namespace

int main() {
  gpio_init(config::pump_pin);
  gpio_put(config::pump_pin, false);
  gpio_set_dir(config::pump_pin, GPIO_OUT);
  gpio_init(config::estop_pin);
  gpio_pull_up(config::estop_pin);
#ifdef CLEANER_STANDALONE
  gpio_init(local_start_gpio);
  gpio_pull_up(local_start_gpio);
#endif
  for (const unsigned pin : config::tof_xshut) gpio_init(pin);
  shutdown_tof();
  init_i2c(i2c1, config::motor_sda, config::motor_scl, config::bus_hz);
  init_i2c(i2c0, config::sensor_sda, config::sensor_scl, config::sensor_bus_hz);
  adc_init();
  adc_gpio_init(config::battery_pin);
  adc_select_input(config::battery_adc_input);
  // 只有本韌體啟用的看門狗逾時才鎖急停。拖放 UF2 燒錄後的重開機會清除此記號，
  // 不再誤判成故障而在燒錄後一律進入急停鎖定（watchdog_caused_reboot() 會包含該情況）。
  latched_input = watchdog_enable_caused_reboot() ? 1 : 0;
  stop_outputs();
#ifdef CLEANER_STANDALONE
  if (!configure(local_plan)) outcome = "invalid_local_plan";
  local_button.inhibit(now_ms());
#elif defined(CLEANER_BLE_AUTO)
  if (!local_plan[0]) outcome = "setup_required";
  else if (!configure(local_plan)) outcome = "invalid_local_plan";
#endif
  stdio_init_all();
#ifdef CLEANER_BLE_STATUS_EMBEDDED
  ble_started = init_ble_status();
#endif
  watchdog_enable(config::watchdog_ms, true);

  char line[192]{};
  unsigned length = 0;
  bool discard = false;
  while (true) {
    watchdog_update();
    const auto now = now_ms();
    const bool connected = stdio_usb_connected();
    if (!connected) {
#ifndef CLEANER_BLE_AUTO
      heartbeat_seen = false;
#ifndef CLEANER_STANDALONE
      locked_origin.reset();
#endif
#endif
    }
    if (!button_released()) {
      latched_input = 1;
      locked_origin.reset();
      if (active) finish("estop");
#ifdef CLEANER_BLE_AUTO
      if (diagnostic_tof_mask) clear_tof_diagnostics();
#endif
    }
    if (!connected) {
      length = 0;
      discard = false;
    }
#ifdef CLEANER_STANDALONE
    service_local_start(now);
#endif
    if (active && !link_ok(now)) finish("link_lost");
    if (manual_move && now >= manual_until) finish("manual_done");
#ifdef CLEANER_BLE_AUTO
    if (calib_driving) {
      if (now >= calib_until || !button_released() || !auto_ble_connected()) {
        stop_outputs();
      } else if (now >= calib_refresh) {
        // 定期重寫同一組 PWM，寫入失敗即停機。
        calib_refresh = now + 100;
        if (!write_pwm(calib_pwm)) stop_outputs();
      }
    }
    if (!active && !calib_driving && (standalone || ble_control || !stop_ack) && now >= retry_at) {
#else
    if (!active && (standalone || ble_control || !stop_ack) && now >= retry_at) {
#endif
      stop_outputs();
      retry_at = now + 100;
    }
    if (active && now >= next_cycle) {
#ifdef CLEANER_TIMED_MODE
      run_cycle_timed();
#else
      run_cycle();
#endif
      next_cycle = now + control_ms;
    }
    if (!active && prepared && now >= next_cycle) {
      sample_sensors();
      next_cycle = now + control_ms;
    }
#ifdef CLEANER_BLE_AUTO
    if (diagnostic_tof_mask && now >= next_cycle) {
      for (unsigned i = 0; i < tof::addresses.size(); ++i)
        if (diagnostic_tof_mask & (1u << i)) sample_tof(i);
      next_cycle = now + control_ms;
    }
#endif
#ifdef CLEANER_BLE_STATUS_EMBEDDED
    if (ble_started) {
#ifdef CLEANER_STANDALONE
      const bool led = active ? ((now / 250) % 2 == 0) : locked_origin.has_value();
      static bool previous_led = false;
      if (led != previous_led) {
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, led);
        previous_led = led;
      }
#endif
      poll_ble_status();
#ifdef CLEANER_BLE_AUTO
      service_bluetooth();
      update_calibration(now_ms());
      report_bluetooth();
#endif
    }
#endif

    const int ch = getchar_timeout_us(0);
    if (ch >= 0 && connected) {
      if (ch == '\n' || ch == '\r') {
        if (!discard && length) {
          line[length] = '\0';
          const std::string_view input(line, length);
          if (button_released() || input == "status" || input == "stop" || input == "estop") {
            command(input);
          }
        }
        length = 0;
        discard = false;
      } else if (!discard) {
        if (ch < 32 || ch > 126 || length >= sizeof(line) - 1) {
          if (active) finish("invalid_command");
          discard = true;
        } else {
          line[length++] = static_cast<char>(ch);
        }
      }
    }
    sleep_ms(1);
  }
}
