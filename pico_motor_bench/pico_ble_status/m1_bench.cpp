#include <algorithm>
#include <array>
#include <cstring>
#include "hardware/i2c.h"
#include "hardware/watchdog.h"
#include "mbedtls/md.h"
#include "pico/rand.h"
#include "pico/stdlib.h"
#include "ble_m1_key.h"
#include "m1_bench.h"
#include "m1_profile.h"
#include "m1_pulse.h"
#include "../pico_motor_bench/encoder_counts.h"
#include "../pico_motor_bench/motor_protocol.h"

namespace {
using Result = BleM1Pulse::Result;
constexpr uint32_t challenge_ms = 1000;
#if defined(CLEANER_BLE_FOUR_BENCH)
constexpr uint8_t drive_mask = 15;
#elif defined(CLEANER_BLE_TWO_BENCH)
constexpr uint8_t drive_mask = 5;
#else
constexpr uint8_t drive_mask = 1;
#endif
constexpr uint8_t start_operation = drive_mask == 15 ? 3 : drive_mask == 5 ? 5 : 1;
constexpr uint8_t ground_start_operation = 7;
constexpr uint8_t ground_supported_flag = 16;
constexpr uint8_t encoder_channels = drive_mask == 15 ? 4 : drive_mask == 5 ? 2 : 1;
constexpr std::array<int, 4> active_pwm = drive_mask == 15 ? BleM1Pulse::forward_pwm
    : drive_mask == 5 ? BleM1Pulse::two_forward_pwm : BleM1Pulse::m1_pwm;
BleM1Pulse pulse;
mbedtls_md_context_t mac;
bool authenticated_control = false;
bool safety_watchdog_active = false;
hci_con_handle_t link = HCI_CON_HANDLE_INVALID;
std::array<uint8_t, 16> challenge{};
uint64_t challenge_until = 0;
bool challenge_available = false;
bool zero_ack = false;
bool stop_confirmed = false;
uint8_t encoder_mask = 0;
uint8_t encoder_channel = 0;
uint8_t active_renew_operation = 0;
uint32_t run_sequence = 0;
int last_sample = 0;
std::array<uint32_t, 2> counts_before{};
std::array<uint32_t, 2> count_deltas{};
bool has_counts_before = false;
bool has_count_deltas = false;
unsigned elapsed_ms = 0;
Result result = Result::idle;
uint64_t sample_due = 0;
uint64_t stop_retry_due = 0;

uint64_t now_ms() { return time_us_64() / 1000; }
bool released() { return gpio_get(config::estop_pin); }
bool linked() { return link != HCI_CON_HANDLE_INVALID; }

bool write_motors(const std::array<int, 4>& duties) {
  motor::Packet packet{};
  return motor::encode(motor::Mode::pwm, duties, packet) &&
      i2c_write_timeout_us(i2c1, config::motor_address, packet.data(), packet.size(), false,
                           config::i2c_timeout_us) == static_cast<int>(packet.size());
}

bool read_register_word(uint8_t reg, uint16_t& word) {
  uint8_t bytes[2]{};
  if (i2c_write_timeout_us(i2c1, config::motor_address, &reg, 1, true,
                           config::i2c_timeout_us) != 1 ||
      i2c_read_timeout_us(i2c1, config::motor_address, bytes, 2, false,
                          config::i2c_timeout_us) != 2) return false;
  word = static_cast<uint16_t>((bytes[0] << 8) | bytes[1]);
  return true;
}

bool read_encoder(uint8_t channel, int& sample) {
  uint16_t word{};
  if (!read_register_word(static_cast<uint8_t>(0x10 + channel), word)) return false;
  sample = motor::decode_sample(static_cast<uint8_t>(word >> 8), static_cast<uint8_t>(word));
  return true;
}

bool read_two_counts(std::array<uint32_t, 2>& counts) {
  return motor::read_count(read_register_word, 0, counts[0]) &&
         motor::read_count(read_register_word, 2, counts[1]);
}

void stop(Result reason) {
  const uint64_t elapsed = now_ms() - pulse.started_at();
  pulse.stop();
  zero_ack = write_motors({});
  stop_confirmed = zero_ack;
  elapsed_ms = static_cast<unsigned>(std::min<uint64_t>(elapsed, 65535));
  result = reason;
  if constexpr (drive_mask == 5) {
    // 先確認寫入零輸出，再取結束計數。讀取失敗仍保留原有停止回報。
    std::array<uint32_t, 2> counts_after{};
    if (reason == Result::completed && zero_ack && has_counts_before && read_two_counts(counts_after)) {
      for (unsigned index = 0; index < count_deltas.size(); ++index) {
        count_deltas[index] = counts_after[index] - counts_before[index];
      }
      has_count_deltas = true;
    }
  }
}

void service() {
  if (safety_watchdog_active) watchdog_update();
  const uint64_t now = now_ms();
  const Result reason = pulse.stop_reason(now, released(), linked());
  if (reason != Result::idle) {
    stop(reason);
  } else if (pulse.running() && now >= sample_due) {
    int value = 0;
    const uint8_t channel = drive_mask == 5 ? encoder_channel * 2 : encoder_channel;
    if (!read_encoder(channel, value)) stop(Result::bus_error);
    else if (value != 0) {
      encoder_mask |= static_cast<uint8_t>(1u << channel);
      last_sample = value;
    }
    // 分散編碼器讀取，讓逾時和急停檢查能穿插在每兩次 I²C 讀取之間。
    encoder_channel = (encoder_channel + 1) % encoder_channels;
    sample_due = now + 20 / encoder_channels;
  } else if (!pulse.running() && !zero_ack && now >= stop_retry_due) {
    zero_ack = write_motors({});
    stop_retry_due = now + 100;
  }
}

bool authentic(const uint8_t* frame) {
  std::array<uint8_t, 32> digest{};
  if (mbedtls_md_hmac_starts(&mac, ble_m1_key, sizeof(ble_m1_key)) != 0 ||
      mbedtls_md_hmac_update(&mac, challenge.data(), challenge.size()) != 0 ||
      mbedtls_md_hmac_update(&mac, frame, 2) != 0 ||
      mbedtls_md_hmac_finish(&mac, digest.data()) != 0) return false;
  uint8_t difference = 0;
  for (unsigned i = 0; i < challenge.size(); ++i) {
    difference |= static_cast<uint8_t>(digest[i] ^ frame[i + 2]);
  }
  return difference == 0;
}

uint16_t read_challenge(hci_con_handle_t connection, uint16_t offset, uint8_t* buffer, uint16_t size) {
  if (pulse.running() || offset != 0) return 0;
  if (buffer != nullptr) {
    rng_128_t random{};
    get_rand_128(&random);
    std::memcpy(challenge.data(), random.r, challenge.size());
    link = connection;
    challenge_available = true;
    challenge_until = now_ms() + challenge_ms;
  }
  return att_read_callback_handle_blob(challenge.data(), challenge.size(), offset, buffer, size);
}
}  // namespace

void ble_m1_init() {
  // 水泵腳位全程維持低電位。
  gpio_init(config::pump_pin);
  gpio_put(config::pump_pin, false);
  gpio_set_dir(config::pump_pin, GPIO_OUT);
  gpio_init(config::estop_pin);
  gpio_pull_up(config::estop_pin);
  i2c_init(i2c1, config::bus_hz);
  gpio_set_function(config::motor_sda, GPIO_FUNC_I2C);
  gpio_set_function(config::motor_scl, GPIO_FUNC_I2C);
  gpio_pull_up(config::motor_sda);
  gpio_pull_up(config::motor_scl);
  zero_ack = write_motors({});
  mbedtls_md_init(&mac);
  const auto* info = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
  authenticated_control = info != nullptr && mbedtls_md_setup(&mac, info, 1) == 0;
}

void ble_m1_radio_ready() {
  if (safety_watchdog_active) return;
  watchdog_enable(config::watchdog_ms, true);
  safety_watchdog_active = true;
}

void ble_m1_service() { service(); }

void ble_m1_disconnected(hci_con_handle_t connection) {
  if (connection != link) return;
  link = HCI_CON_HANDLE_INVALID;
  challenge_available = false;
  if (pulse.running()) stop(Result::link_lost);
}

uint16_t ble_m1_read(hci_con_handle_t connection, uint16_t handle, uint16_t offset,
                     uint8_t* buffer, uint16_t size) {
  if (handle == ATT_CHARACTERISTIC_371CEF90_5EB8_476B_B3F3_0E52E54DEA03_01_VALUE_HANDLE) {
    return read_challenge(connection, offset, buffer, size);
  }
  if (handle != ATT_CHARACTERISTIC_371CEF90_5EB8_476B_B3F3_0E52E54DEA02_01_VALUE_HANDLE) return 0;
  constexpr uint16_t base_size = drive_mask == 5 ? 14 : drive_mask == 15 ? 13 : 12;
  uint8_t frame[drive_mask == 5 ? 22 : base_size]{};
  uint16_t frame_size = base_size;
  frame[0] = ((!pulse.running() && zero_ack && released() && authenticated_control
               && safety_watchdog_active) ? 1u : 0u) |
      (encoder_mask ? 2u : 0u) | (stop_confirmed ? 4u : 0u) | (pulse.running() ? 8u : 0u);
  if constexpr (drive_mask == 5) frame[0] |= ground_supported_flag;
  frame[1] = static_cast<uint8_t>(result);
  little_endian_store_16(frame, 2, elapsed_ms);
  little_endian_store_32(frame, 4, run_sequence);
  little_endian_store_32(frame, 8, static_cast<uint32_t>(last_sample));
  if constexpr (drive_mask != 1) frame[12] = encoder_mask;
  if constexpr (drive_mask == 5) {
    frame[13] = drive_mask;
    if (has_count_deltas) {
      little_endian_store_32(frame, 14, count_deltas[0]);
      little_endian_store_32(frame, 18, count_deltas[1]);
      frame_size = sizeof(frame);
    }
  }
  return att_read_callback_handle_blob(frame, frame_size, offset, buffer, size);
}

int ble_m1_write(hci_con_handle_t connection, uint16_t handle, uint16_t transaction,
                 uint16_t offset, uint8_t* buffer, uint16_t size) {
  if (!authenticated_control || !safety_watchdog_active ||
      handle != ATT_CHARACTERISTIC_371CEF90_5EB8_476B_B3F3_0E52E54DEA04_01_VALUE_HANDLE ||
      transaction != ATT_TRANSACTION_MODE_NONE || offset != 0 || size != 18 || connection != link) {
    return ATT_ERROR_WRITE_NOT_PERMITTED;
  }
  const uint64_t now = now_ms();
  if (pulse.running() && buffer[0] == active_renew_operation && authentic(buffer)) {
    return pulse.renew(now, buffer[1], released(), linked()) ? 0 : ATT_ERROR_WRITE_NOT_PERMITTED;
  }
  const bool ground_run = drive_mask == 5 && buffer[0] == ground_start_operation;
  if ((!ground_run && buffer[0] != start_operation) || buffer[1] != 0 || !challenge_available ||
      now >= challenge_until || pulse.running() || !authentic(buffer)) return ATT_ERROR_WRITE_NOT_PERMITTED;
  challenge_available = false;
  if (!released()) return ATT_ERROR_WRITE_NOT_PERMITTED;
  zero_ack = write_motors({});
  if constexpr (drive_mask == 5) {
    // 讀取基準時馬達維持停止，運轉計時在送出指令之前開始。
    has_counts_before = zero_ack && read_two_counts(counts_before);
  }
  if (!pulse.start(now_ms(), released(), linked(), zero_ack, active_pwm, ground_run)) {
    return ATT_ERROR_WRITE_NOT_PERMITTED;
  }
  active_renew_operation = buffer[0] + 1;
  ++run_sequence;
  elapsed_ms = 0;
  result = Result::idle;
  stop_confirmed = false;
  zero_ack = false;
  encoder_mask = 0;
  encoder_channel = 0;
  last_sample = 0;
  has_count_deltas = false;
  sample_due = now_ms();
  if (!write_motors(active_pwm)) stop(Result::bus_error);
  return 0;
}
