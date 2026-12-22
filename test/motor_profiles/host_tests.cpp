#include <cassert>
#include <cstdio>
#include "config.h"
#include "bench_state.h"

int main() {
  BenchState state;
  // 切換任何一組參數，都不可繞過實際 config 的三個獨立鎖定條件。
  assert(!state.arm(config::hardware_verified,true,true,true,true,100));
  assert(!state.arm(true,config::motor_profile_verified,true,true,true,100));
  assert(!state.arm(true,true,true,true,true,config::bench_speed_limit));
  assert(state.state() == BenchState::State::locked);
  assert(!state.jog(1,10,100,0,config::max_jog_ms));
  std::printf("PASS: profile=%s type=%u ratio=%u lines=%u; verified gates remain locked\n",
              config::motor_profile_name,static_cast<unsigned>(config::motor_type),
              static_cast<unsigned>(config::gear_ratio),static_cast<unsigned>(config::encoder_lines));
}
