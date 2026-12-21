#include <array>
#include <cstdio>
#include <cstring>
#include <string_view>
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "hardware/i2c.h"
#include "hardware/adc.h"
#include "../common/battery_monitor.h"
#include "hardware/watchdog.h"
#include "config.h"
#include "motor_protocol.h"
#include "encoder_counts.h"
#include "imu_identity.h"
#include "imu_sample.h"
#include "tof_addresses.h"
#include "tof_result.h"
#include "tof_ranging.h"
#include "bench_state.h"
#include "jog_command.h"

namespace {
BenchState state;
bool configured = false;
bool tof_addressed = false;
bool tof_ranging = false;
bool tof_front_only = false;  // 單顆桌上測試只釋放前方的 XSHUT。
bool stop_ack = false;
bool output_uncertain = true;
unsigned active_channel = 0;
int last_encoder_sample = 0;
bool saw_encoder_change = false;
uint64_t next_sample_ms = 0;
bool forward_active = false;
const char* forward_result = "idle";
uint32_t forward_sequence = 0;
unsigned forward_seen_mask = 0;
unsigned forward_channel_mask = 0;
uint64_t pump_deadline_ms = 0;
const char* pump_result = "idle";
uint32_t pump_sequence = 0;

uint64_t now_ms() { return time_us_64() / 1000; }
bool button_released() { return gpio_get(config::estop_pin); }

bool write_bytes(const uint8_t* data, size_t size) {
  return i2c_write_timeout_us(i2c1, config::motor_address, data, size, false,
                              config::i2c_timeout_us) == static_cast<int>(size);
}

bool command_motor(const std::array<int, 4>& speeds) {
  motor::Packet packet{};
  constexpr auto mode = config::bench_m1_pwm ? motor::Mode::pwm : motor::Mode::speed;
  return motor::encode(mode, speeds, packet) &&
      write_bytes(packet.data(), packet.size());
}

// I2C ACK 僅證明傳輸成功，不證明機構已停或具有煞車作用。
void stop_all(bool deadline_reached = false) {
  gpio_put(config::pump_pin, false);
  if (pump_deadline_ms != 0) {
    pump_deadline_ms = 0;
    pump_result = deadline_reached ? "completed" : "interrupted";
  }
  state.stop();
  stop_ack = command_motor({0, 0, 0, 0});
  output_uncertain = !stop_ack;
  if (!stop_ack) configured = false;
  if (forward_active) {
    forward_result = deadline_reached && stop_ack ? "stopped" : "interrupted";
    forward_active = false;
  }
}

bool write_u16(uint8_t reg, uint16_t value) {
  const uint8_t data[] = {reg, static_cast<uint8_t>(value >> 8),
                         static_cast<uint8_t>(value)};
  return write_bytes(data, sizeof(data));
}

// 僅在停止時由 configure 明確觸發。依原範例留 100 ms 設定間隔。
// 設定期間不接受移動；每步前檢查按鍵、USB，避免失聯後繼續設定。
bool configure_motor() {
  if (config::bench_m1_pwm || !config::hardware_verified ||
      !config::motor_profile_verified) return false;
  stop_all();
  if (!stop_ack) return false;
  for (int step = 0; step < 5; ++step) {
    if (!button_released() || !stdio_usb_connected()) return false;
    bool ok = false;
    if (step == 0) {
      const uint8_t data[] = {0x01, config::motor_type};
      ok = write_bytes(data, sizeof(data));
    } else if (step == 1) {
      ok = write_u16(0x04, config::gear_ratio);
    } else if (step == 2) {
      ok = write_u16(0x03, config::encoder_lines);
    } else if (step == 3) {
      // Pico 的 float 為 32 位元；明確轉成原範例的小端序格式。
      static_assert(sizeof(float) == sizeof(uint32_t));
      uint32_t bits = 0;
      const float diameter = config::wheel_diameter_mm;
      std::memcpy(&bits, &diameter, sizeof(bits));
      const uint8_t data[] = {0x05, static_cast<uint8_t>(bits),
          static_cast<uint8_t>(bits >> 8), static_cast<uint8_t>(bits >> 16),
          static_cast<uint8_t>(bits >> 24)};
      ok = write_bytes(data, sizeof(data));
    } else {
      ok = write_u16(0x02, config::deadzone);
    }
    if (!ok) return false;
    watchdog_update();
    sleep_ms(100);
  }
  stop_all();
  return stop_ack && button_released() && stdio_usb_connected();
}

bool read_register_word(uint8_t reg, uint16_t& word) {
  uint8_t bytes[2]{};
  if (i2c_write_timeout_us(i2c1, config::motor_address, &reg, 1, true,
                           config::i2c_timeout_us) != 1) return false;
  if (i2c_read_timeout_us(i2c1, config::motor_address, bytes, 2, false,
                          config::i2c_timeout_us) != 2) return false;
  word = static_cast<uint16_t>((bytes[0] << 8) | bytes[1]);
  return true;
}

bool read_encoder_sample(unsigned channel, int& value) {
  uint16_t word{};
  if (!read_register_word(static_cast<uint8_t>(0x10 + channel), word)) return false;
  value = motor::decode_sample(static_cast<uint8_t>(word >> 8), static_cast<uint8_t>(word));
  return true;
}

void status() {
  // 運轉時不輸出 USB 文字，避免主機未讀取時輸出阻塞停止判斷。
  if (state.state() == BenchState::State::running) return;
  printf("state=%s configured=%d stop_write_ack=%d output_uncertain=%d "
         "last_encoder_sample=%d saw_nonzero_sample=%d "
         "profile=%s motor_type=%u gear_ratio=%u encoder_lines=%u "
         "m1_pwm_bench=%d m2_pwm_bench=%d m3_pwm_bench=%d m4_pwm_bench=%d "
         "reverse_pwm_bench=%d forward_pwm_bench=%d forward_sequence=%lu "
         "forward_result=%s forward_seen_mask=%u "
         "drive_pwm_bench=%d pump_bench=%d pump_result=%s pump_sequence=%lu estop_released=%d\n",
         state.state() == BenchState::State::ready ? "ready" : "locked",
         configured, stop_ack, output_uncertain, last_encoder_sample, saw_encoder_change,
         config::motor_profile_name,static_cast<unsigned>(config::motor_type),
         static_cast<unsigned>(config::gear_ratio),static_cast<unsigned>(config::encoder_lines),
         config::bench_m1_pwm, config::bench_m1_pwm, config::bench_m1_pwm,
         config::bench_m1_pwm, config::bench_m1_pwm,
         config::bench_forward_pwm, static_cast<unsigned long>(forward_sequence),
         forward_result, forward_seen_mask,
         config::bench_peripherals, config::bench_peripherals, pump_result,
         static_cast<unsigned long>(pump_sequence), button_released());
}

void handle_line(const char* line) {
  if (strcmp(line, "stop") == 0 || strcmp(line, "estop") == 0) {
    stop_all();
    status();
    return;
  }
  // 運轉時其他命令一律停止，不能靠重複 jog 延長短動作。
  if (state.state() == BenchState::State::running || pump_deadline_ms != 0) {
    stop_all();
    status();
    return;
  }
  constexpr std::string_view pump_command = "pump_pulse ";
  const std::string_view command(line);
  if (command.substr(0, pump_command.size()) == pump_command) {
    unsigned duration = 0;
    for (const char digit : command.substr(pump_command.size())) {
      if (digit < '0' || digit > '9') {
        duration = 0;
        break;
      }
      duration = duration * 10 + static_cast<unsigned>(digit - '0');
      if (duration > config::bench_pump_max_ms) break;
    }
    const bool was_locked = state.state() == BenchState::State::locked;
    stop_all();
    if (!config::bench_peripherals || !was_locked || duration == 0 ||
        duration > config::bench_pump_max_ms || !stop_ack ||
        !button_released() || !stdio_usb_connected()) {
      pump_result = "rejected";
      status();
      return;
    }
    pump_result = "running";
    ++pump_sequence;
    pump_deadline_ms = now_ms() + duration;
    gpio_put(config::pump_pin, true);
    return;
  }
  if (strcmp(line, "imu_id") == 0 || strcmp(line, "imu_read") == 0 ||
      strcmp(line, "tof_addr") == 0 || strcmp(line, "tof_front_addr") == 0 ||
      strcmp(line, "tof_result") == 0 ||
      strcmp(line, "tof_start") == 0 || strcmp(line, "tof_stop") == 0) {
    if (state.state() != BenchState::State::locked) {
      puts("sensor: locked state required");
      return;
    }
    const auto read = [](uint8_t address, uint8_t reg, uint8_t* bytes, int size) {
      if (i2c_write_timeout_us(i2c0, address, &reg, 1, true, config::i2c_timeout_us) != 1)
        return false;
      return i2c_read_timeout_us(i2c0, address, bytes, size, false, config::i2c_timeout_us) == size;
    };
    const auto write = [](uint8_t addr, uint8_t reg, uint8_t value) {
      const uint8_t data[] = {reg, value};
      return i2c_write_timeout_us(i2c0, addr, data, 2, false, config::i2c_timeout_us) == 2;
    };
    if (strcmp(line, "tof_addr") == 0 || strcmp(line, "tof_front_addr") == 0) {
      tof_front_only = strcmp(line, "tof_front_addr") == 0;
      tof_ranging = false;
      for (const auto pin : config::tof_xshut) {
        gpio_init(pin);
        gpio_disable_pulls(pin);
        gpio_put(pin, false);
      }
      const auto enable = [](unsigned index, bool on) {
        // 低電位重置，輸入模式由模組上拉釋放 XSHUT。
        gpio_set_dir(config::tof_xshut[index], on ? GPIO_IN : GPIO_OUT);
      };
      const auto read_id = [&](uint8_t addr,uint8_t& id) { return read(addr,0xc0,&id,1); };
      const auto wait = [] { sleep_ms(10); };
      const auto result = tof_front_only ? tof::assign_addresses<1>(enable,read_id,write,wait)
                                         : tof::assign_addresses(enable,read_id,write,wait);
      tof_addressed = result.error == nullptr;
      if (result.error) printf("tof_addr: %s index=%u\n", result.error,result.index);
      else if (tof_front_only) puts("tof_front_addr: front=0x30");
      else puts("tof_addr: front=0x30 back=0x31 left=0x32 right=0x33");
      return;
    }
    if (strcmp(line, "tof_start") == 0 || strcmp(line, "tof_stop") == 0) {
      const auto shutdown = [] {
        for (const auto pin : config::tof_xshut) {
          gpio_put(pin,false);
          gpio_set_dir(pin,GPIO_OUT);
        }
        tof_addressed = tof_ranging = false;
      };
      if (!tof_addressed) { puts("tof: run tof_addr first"); return; }
      if (strcmp(line,"tof_stop") == 0) { shutdown(); puts("tof: stopped"); return; }
      if (tof_ranging) { puts("tof: already started"); return; }
      const auto write_block = [](uint8_t addr,uint8_t reg,const uint8_t* data,int size) {
        uint8_t tx[16] = {reg};
        if (size < 1 || size >= static_cast<int>(sizeof(tx))) return false;
        std::memcpy(tx+1,data,size);
        return i2c_write_timeout_us(i2c0,addr,tx,size+1,false,config::i2c_timeout_us) == size+1;
      };
      RangeBus bus{read,write_block,now_ms,[] { return button_released() && stdio_usb_connected(); }};
      const auto service = [] { watchdog_update(); };
      const auto result = tof_front_only ? tof::start_group<1>(bus,shutdown,service)
                                         : tof::start_group(bus,shutdown,service);
      if (result.error) printf("tof_start: %s index=%u\n",result.error,result.index);
      else { tof_ranging = true; puts("tof_start: ranging"); }
      return;
    }
    if (strcmp(line, "tof_result") == 0) {
      if (!tof_addressed) {
        puts("tof_result: run tof_addr first");
        return;
      }
      constexpr const char* names[] = {"front","back","left","right"};
      const auto count = tof_front_only ? 1u : tof::addresses.size();
      for (unsigned i = 0; i < count; ++i) {
        const auto frame = tof::read_result(tof::addresses[i], read, write);
        if (frame.state == tof::ResultState::sample)
          printf("%s status=%u raw_mm=%u\n", names[i], static_cast<unsigned>(frame.device_status),
                 static_cast<unsigned>(frame.raw_mm));
        else {
          const char* label = "bus_error";
          if (frame.state == tof::ResultState::not_ready) label = "not_ready";
          if (frame.state == tof::ResultState::other_interrupt) label = "other_interrupt";
          printf("%s %s\n", names[i], label);
        }
      }
      return;
    }
    const auto results = imu::identify([&](uint8_t address, uint8_t reg, uint8_t& value) {
      return read(address, reg, &value, 1);
    });
    if (strcmp(line, "imu_read") == 0) {
      if (results[0].matches() == results[1].matches()) {
        puts("imu_read: expected_one_matching_device");
        return;
      }
      cleaner::ImuSample sample;
      const char* error = imu::read_sample(results[0].matches() ? 0x68 : 0x69, read,
                                           write, [] { sleep_ms(100); }, sample);
      if (error) printf("imu_read: %s\n", error);
      else printf("accel_g=%.3f,%.3f,%.3f gyro_dps=%.3f,%.3f,%.3f\n",
                  sample.acceleration_g[0], sample.acceleration_g[1], sample.acceleration_g[2],
                  sample.angular_velocity_dps[0], sample.angular_velocity_dps[1],
                  sample.angular_velocity_dps[2]);
      return;
    }
    for (const auto& result : results) {
      if (result.received)
        printf("imu addr=0x%02x id=0x%02x %s\n", static_cast<unsigned>(result.address),
               static_cast<unsigned>(result.value), result.matches() ? "match" : "unexpected");
      else printf("imu addr=0x%02x read_failed\n", static_cast<unsigned>(result.address));
    }
    return;
  }
  if (strcmp(line, "battery") == 0) {
    if (state.state() != BenchState::State::locked) {
      puts("battery: locked state required");
      return;
    }
    // 只換算本次讀值，供與電表比對；不代表已啟用 4S 電池保護。
    adc_select_input(config::battery_adc_input);
    const uint16_t raw = adc_read();
    const auto stamp = now_ms();
    cleaner::BatteryConfig settings;
    settings.full_scale_mv = config::battery_full_scale_mv;
    settings.max_age_ms = 1;
    cleaner::BatteryMonitor reading(settings);
    reading.report(raw, stamp, true);
    uint32_t mv = 0;
    if (reading.millivolts(stamp, mv))
      printf("battery_raw=%u battery_mv=%lu\n", static_cast<unsigned>(raw),
             static_cast<unsigned long>(mv));
    else printf("battery_raw=%u battery_mv=invalid\n", static_cast<unsigned>(raw));
    return;
  }
  if (strcmp(line, "counts") == 0) {
    if (state.state() != BenchState::State::locked) {
      puts("counts: locked state required");
      return;
    }
    std::array<uint32_t, 4> counts{};
    if (!motor::read_counts(read_register_word, counts)) puts("counts: read failed");
    else printf("counts_hex M1=%08lx M2=%08lx M3=%08lx M4=%08lx\n",
                static_cast<unsigned long>(counts[0]), static_cast<unsigned long>(counts[1]),
                static_cast<unsigned long>(counts[2]), static_cast<unsigned long>(counts[3]));
    return;
  }
  constexpr std::array<const char*, 4> encoder_jogs{
      "m1_encoder_jog", "m2_encoder_jog", "m3_encoder_jog", "m4_encoder_jog"};
  constexpr std::array<const char*, 4> reverse_jogs{
      "m1_encoder_reverse_jog", "m2_encoder_reverse_jog",
      "m3_encoder_reverse_jog", "m4_encoder_reverse_jog"};
  const bool two_motor_drive = strcmp(line, "drive_forward_jog") == 0;
  if (two_motor_drive || strcmp(line, "forward_direction_jog") == 0) {
    const auto& values = two_motor_drive ? config::bench_drive_duty :
                                         config::bench_forward_duty;
    const bool enabled = two_motor_drive ? config::bench_peripherals :
                                           config::bench_forward_pwm;
    stop_all();
    if (!state.arm(enabled, true, button_released(), stdio_usb_connected(),
                   stop_ack, config::bench_m1_duty) ||
        !state.jog_active(values, config::bench_m1_duration_ms, now_ms(),
                          config::bench_m1_duration_ms)) {
      stop_all();
      printf("%s: rejected\n", line);
      return;
    }
    output_uncertain = true;
    if (!command_motor(values)) {
      stop_all();
      printf("%s: write failed\n", line);
      return;
    }
    forward_active = true;
    forward_result = "running";
    ++forward_sequence;
    forward_seen_mask = 0;
    forward_channel_mask = two_motor_drive ? config::bench_drive_encoder_mask : 0x0f;
    active_channel = 0;
    saw_encoder_change = false;
    last_encoder_sample = 0;
    next_sample_ms = now_ms();
    return;
  }
  int encoder_channel = 0;
  int encoder_duty = config::bench_m1_duty;
  if (config::bench_m1_pwm) {
    for (unsigned index = 0; index < encoder_jogs.size(); ++index) {
      const bool reverse = strcmp(line, reverse_jogs[index]) == 0;
      if (reverse || strcmp(line, encoder_jogs[index]) == 0) {
        encoder_channel = static_cast<int>(index) + 1;
        encoder_duty = reverse ? -config::bench_m1_duty : config::bench_m1_duty;
        break;
      }
    }
  }
  if (encoder_channel != 0) {
    // 每次明確呼叫才短轉。先確認 PWM 零值寫入成功。
    stop_all();
    if (!state.arm(true, true, button_released(), stdio_usb_connected(),
                   stop_ack, config::bench_m1_duty) ||
        !state.jog(encoder_channel, encoder_duty, config::bench_m1_duration_ms,
                   now_ms(), config::bench_m1_duration_ms)) {
      stop_all();
      printf("%s: rejected\n", line);
      status();
      return;
    }
    active_channel = static_cast<unsigned>(encoder_channel - 1);
    saw_encoder_change = false;
    last_encoder_sample = 0;
    next_sample_ms = now_ms();
    output_uncertain = true;
    std::array<int, 4> values{};
    values[active_channel] = encoder_duty;
    if (!command_motor(values)) {
      stop_all();
      printf("%s: write failed\n", line);
      status();
    }
    return;
  }
  if (strcmp(line, "configure") == 0) {
    configured = configure_motor();
    stop_all();
  } else if (strcmp(line, "arm") == 0) {
    stop_all();
    state.arm(!config::bench_m1_pwm && config::hardware_verified,
              configured, button_released(),
              stdio_usb_connected(), stop_ack, config::bench_speed_limit);
  } else if (strcmp(line, "status") == 0) {
    // 僅顯示狀態，不解除鎖定。
  } else {
    int channel = 0, speed = 0;
    unsigned duration = 0;
    if (parse_jog(line, channel, speed, duration) &&
        button_released() && stdio_usb_connected() &&
        state.jog(channel, speed, duration, now_ms(), config::max_jog_ms)) {
      std::array<int, 4> values{};
      values[static_cast<unsigned>(channel - 1)] = speed;
      active_channel = static_cast<unsigned>(channel - 1);
      saw_encoder_change = false;
      last_encoder_sample = 0;
      next_sample_ms = now_ms();
      output_uncertain = true;  // 指令可能只部分送達，失敗時仍需嘗試停止。
      if (!command_motor(values)) stop_all();
    } else {
      stop_all();
      puts("rejected");
    }
  }
  status();
}
}  // namespace

#ifdef CLEANER_BLE_STATUS_EMBEDDED
bool init_ble_status();
void poll_ble_status();
#endif

int main() {
  // 先設定關泵與急停輸入，再啟動通訊。
  gpio_init(config::pump_pin);
  gpio_put(config::pump_pin, false);
  gpio_set_dir(config::pump_pin, GPIO_OUT);
  gpio_init(config::estop_pin);
  gpio_set_dir(config::estop_pin, GPIO_IN);
  gpio_pull_up(config::estop_pin);
  i2c_init(i2c1, config::bus_hz);
  gpio_set_function(config::motor_sda, GPIO_FUNC_I2C);
  gpio_set_function(config::motor_scl, GPIO_FUNC_I2C);
  gpio_pull_up(config::motor_sda);
  gpio_pull_up(config::motor_scl);
  stop_all();
  // 感測器共用 I2C0。識別查詢由 USB 命令觸發。
  i2c_init(i2c0, config::sensor_bus_hz);
  gpio_set_function(config::sensor_sda, GPIO_FUNC_I2C);
  gpio_set_function(config::sensor_scl, GPIO_FUNC_I2C);
  gpio_pull_up(config::sensor_sda);
  gpio_pull_up(config::sensor_scl);
  adc_init();
  adc_gpio_init(config::battery_pin);
  stdio_init_all();
#ifdef CLEANER_BLE_STATUS_EMBEDDED
  const bool ble_running = init_ble_status();
#endif
  watchdog_enable(config::watchdog_ms, true);
  char line[64]{};
  unsigned length = 0;
  bool discard_line = false;
  uint64_t retry_ms = 0;
  while (true) {
    watchdog_update();
    const uint64_t tick = now_ms();
    const bool connected = stdio_usb_connected();
    const bool released = button_released();
    if (state.needs_stop(tick, released, connected)) stop_all(released && connected);
    if (pump_deadline_ms != 0 &&
        (!released || !connected || tick >= pump_deadline_ms)) {
      stop_all(released && connected);
    }
    if (!connected || !button_released()) {
      length = 0;
      discard_line = false;
    }
    // 停止寫入失敗時鎖定，限頻重試；不宣稱 I2C 斷線時可保證停機。
    if (state.state() == BenchState::State::locked && output_uncertain && tick >= retry_ms) {
      stop_all();
      retry_ms = tick + 100;
    }
    if (state.state() == BenchState::State::running && tick >= next_sample_ms) {
      const bool sampling_forward = forward_active;
      if (!read_encoder_sample(active_channel, last_encoder_sample)) {
        stop_all();
      } else if (last_encoder_sample != 0) {
        saw_encoder_change = true;
        if (sampling_forward) forward_seen_mask |= 1u << active_channel;
      }
      // 一次讀一顆，讓每一輪都回到停止期限與急停檢查。
      if (sampling_forward) {
        do {
          active_channel = (active_channel + 1) % 4;
        } while ((forward_channel_mask & (1u << active_channel)) == 0);
      }
      next_sample_ms = tick + (sampling_forward ? 5 : 20);
    }
    // 每輪最多一字元，持續回到急停與動作期限檢查；超長命令丟棄到換行。
    const int ch = getchar_timeout_us(0);
    if (ch >= 0 && connected && button_released()) {
      if (ch == '\r' || ch == '\n') {
        if (!discard_line && length > 0) {
          line[length] = '\0';
          handle_line(line);
        }
        length = 0;
        discard_line = false;
      } else if (!discard_line) {
        if (ch < 32 || ch > 126 || length >= sizeof(line) - 1) {
          stop_all();
          length = 0;
          discard_line = true;
        } else line[length++] = static_cast<char>(ch);
      }
    }
#ifdef CLEANER_BLE_STATUS_EMBEDDED
    // BLE 僅回報狀態。輸出期間優先照顧 USB、急停與本機停止期限。
    if (ble_running && state.state() == BenchState::State::locked && pump_deadline_ms == 0) {
      poll_ble_status();
    }
#endif
    sleep_ms(1);
  }
}
