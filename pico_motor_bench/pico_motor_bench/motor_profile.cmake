# 使用者目前以舊馬達測其他功能；新馬達兩種 type 均須明確選擇。
set(CLEANER_MOTOR_PROFILE "legacy_tt_90" CACHE STRING "Motor parameter profile")
set_property(CACHE CLEANER_MOTOR_PROFILE PROPERTY STRINGS
    legacy_tt_90 gm37_270_type1 gm37_270_type2)
if(CLEANER_MOTOR_PROFILE STREQUAL "legacy_tt_90")
  set(CLEANER_MOTOR_PROFILE_ID 0)
elseif(CLEANER_MOTOR_PROFILE STREQUAL "gm37_270_type1")
  set(CLEANER_MOTOR_PROFILE_ID 1)
elseif(CLEANER_MOTOR_PROFILE STREQUAL "gm37_270_type2")
  set(CLEANER_MOTOR_PROFILE_ID 2)
else()
  message(FATAL_ERROR "Unknown CLEANER_MOTOR_PROFILE: ${CLEANER_MOTOR_PROFILE}")
endif()
message(STATUS "Motor profile: ${CLEANER_MOTOR_PROFILE} (output remains locked by config.h)")
