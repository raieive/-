#pragma once
#include "../common/sensor_monitor.h"

namespace imu {
constexpr uint8_t grounded_ad0_address = 0x68;

// 自動清潔版在停止輸出時設定 MPU-6050。AD0 必須接地。
template<class Read, class Write, class Wait>
const char* initialize(Read read, Write write, Wait wait) {
  constexpr uint8_t addr = grounded_ad0_address;
  uint8_t identity = 0;
  if (!read(addr, 0x75, &identity, 1)) return "imu_no_ack_at_0x68";
  if (identity != 0x68) return "imu_wrong_identity";
  if (!write(addr, 0x6b, 0x01) || !write(addr, 0x6c, 0x00))
    return "imu_wake_failed";
  wait();
  // DLPF 44 Hz，1 kHz / (1+9) = 100 Hz，±250 °/s、±2 g。
  if (!write(addr, 0x19, 9) || !write(addr, 0x1a, 3) ||
      !write(addr, 0x1b, 0) || !write(addr, 0x1c, 0) ||
      !write(addr, 0x37, 0) || !write(addr, 0x38, 1))
    return "imu_config_write_failed";
  uint8_t settings[4]{}, power[2]{}, interrupt[2]{};
  if (!read(addr, 0x19, settings, 4) || !read(addr, 0x6b, power, 2) ||
      !read(addr, 0x37, interrupt, 2) || settings[0] != 9 || settings[1] != 3 ||
      settings[2] != 0 || settings[3] != 0 || power[0] != 1 || power[1] != 0 ||
      interrupt[0] != 0 || interrupt[1] != 1)
    return "imu_config_unconfirmed";
  wait();
  return nullptr;
}

// 由呼叫端確認位址與識別碼後讀取。完整成功才更新六軸輸出。
template<class Read, class Write, class Wait>
const char* read_sample(uint8_t addr, Read read, Write write, Wait wait,
                        cleaner::ImuSample& output) {
  uint8_t power[2]{};
  if (!read(addr, 0x6b, power, 2)) return "power_read_failed";
  if ((power[0] & 0xa0) || (power[0] & 7) == 7 || (power[1] & 0x3f))
    return "unsupported_power_mode";
  if (power[0] & 0x40) {
    if (!write(addr, 0x6b, power[0] & 0xbf)) return "wake_failed";
    wait();
    if (!read(addr, 0x6b, power, 2) || (power[0] & 0xe0) ||
        (power[0] & 7) == 7 || (power[1] & 0x3f)) return "wake_unconfirmed";
  }
  uint8_t config[2]{}, ready = 0, frame[14]{};
  if (!read(addr, 0x1b, config, 2)) return "range_read_failed";
  if ((config[0] | config[1]) & 0xe0) return "self_test_active";
  if (!read(addr, 0x3a, &ready, 1)) return "status_read_failed";
  if (!(ready & 1)) return "not_ready";
  if (!read(addr, 0x3b, frame, 14)) return "sample_read_failed";
  constexpr float accel_scale[] = {16384,8192,4096,2048};
  constexpr float gyro_scale[] = {131,65.5f,32.8f,16.4f};
  const auto signed_word = [&](unsigned offset) {
    const int raw = (static_cast<int>(frame[offset]) << 8) | frame[offset+1];
    return raw >= 32768 ? raw - 65536 : raw;
  };
  // frame[6:8] 是溫度。陀螺儀三軸從第 8 個位元組偏移開始。
  for (unsigned axis = 0; axis < 3; ++axis) {
    output.acceleration_g[axis] = signed_word(2*axis) / accel_scale[(config[1] >> 3) & 3];
    output.angular_velocity_dps[axis] = signed_word(8+2*axis) / gyro_scale[(config[0] >> 3) & 3];
  }
  return nullptr;
}
}  // namespace imu
