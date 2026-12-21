#pragma once

#include <cstdint>

// 未指定時採用目前暫用的舊 TT；選擇設定不代表硬體已通過驗證。
#ifndef CLEANER_MOTOR_PROFILE_ID
#define CLEANER_MOTOR_PROFILE_ID 0
#endif

namespace motor_profiles {

struct Profile {
  const char* name;
  uint8_t motor_type;
  uint16_t gear_ratio;
  uint16_t encoder_lines;
};

inline constexpr Profile legacy_tt_90{"legacy_tt_90",3,90,13};
inline constexpr Profile gm37_270_type1{"gm37_270_type1",1,270,11};
inline constexpr Profile gm37_270_type2{"gm37_270_type2",2,270,11};

#if CLEANER_MOTOR_PROFILE_ID == 0
inline constexpr const Profile& selected = legacy_tt_90;
#elif CLEANER_MOTOR_PROFILE_ID == 1
inline constexpr const Profile& selected = gm37_270_type1;
#elif CLEANER_MOTOR_PROFILE_ID == 2
inline constexpr const Profile& selected = gm37_270_type2;
#else
#error "Unknown CLEANER_MOTOR_PROFILE_ID; expected 0, 1 or 2"
#endif

}  // namespace motor_profiles
