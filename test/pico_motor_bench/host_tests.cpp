#include <cassert>
#include <cstdio>
#include "motor_protocol.h"
#include "bench_state.h"
#include "jog_command.h"
#include "config.h"

int main() {
  int channel = 0, speed = 0;
  unsigned duration = 0;
  assert(parse_jog("jog 4 -100 250", channel, speed, duration));
  assert(channel == 4 && speed == -100 && duration == 250);
  for (const char* bad : {"jog 1 2", "jog 1 2 3 extra", "jog 1 2 -1", "jog 1 2 0",
       "jog 1 2.1 3", "jog 1 2 99999999999999999999999999999999", "jog 5 1 1",
       "jog 1 -1001 1", "jog 1 1001 1", "jog1 2 3", "jog 1 2 3jog"}) {
    assert(!parse_jog(bad, channel, speed, duration));
  }
  motor::Packet p{};
  assert(motor::encode(motor::Mode::speed, {-1000, 0, 1000, -1}, p));
  assert((p == motor::Packet{0x06, 0xfc, 0x18, 0, 0, 3, 0xe8, 0xff, 0xff}));
  assert(!motor::encode(motor::Mode::speed, {1001, 0, 0, 0}, p));
  assert(!motor::encode(motor::Mode::speed, {-1001, 0, 0, 0}, p));
  assert(motor::encode(motor::Mode::pwm, {-3600, 3600, 0, 0}, p));
  assert(p[0] == 7 && p[1] == 0xf1 && p[2] == 0xf0 && p[3] == 0x0e && p[4] == 0x10);
  assert(!motor::encode(motor::Mode::pwm, {0, 0, 3601, 0}, p));
  assert(!motor::encode(motor::Mode::pwm, {0, 0, -3601, 0}, p));
  assert(motor::encode(motor::Mode::pwm, {config::bench_m1_duty, 0, 0, 0}, p));
  assert((p == motor::Packet{0x07, 0x02, 0xd0, 0, 0, 0, 0, 0, 0}));
  assert(motor::encode(motor::Mode::pwm, {0, config::bench_m1_duty, 0, 0}, p));
  assert((p == motor::Packet{0x07, 0, 0, 0x02, 0xd0, 0, 0, 0, 0}));
  assert(motor::encode(motor::Mode::pwm, {0, 0, config::bench_m1_duty, 0}, p));
  assert((p == motor::Packet{0x07, 0, 0, 0, 0, 0x02, 0xd0, 0, 0}));
  assert(motor::encode(motor::Mode::pwm, {0, 0, 0, config::bench_m1_duty}, p));
  assert((p == motor::Packet{0x07, 0, 0, 0, 0, 0, 0, 0x02, 0xd0}));
  assert(motor::encode(motor::Mode::pwm, {0, 0, 0, -config::bench_m1_duty}, p));
  assert((p == motor::Packet{0x07, 0, 0, 0, 0, 0, 0, 0xfd, 0x30}));
  assert(motor::decode_sample(0xff, 0xff) == -1);
  assert(motor::decode_sample(0x80, 0) == -32768);
  assert(motor::decode_sample(0x7f, 0xff) == 32767);
  assert(motor::decode_sample(0, 0) == 0);

  BenchState s;
  assert(s.state() == BenchState::State::locked);
  assert(!s.jog(1, 10, 100, 0, 500));
  for (int missing = 0; missing < 5; ++missing) {
    bool flags[] = {true, true, true, true, true};
    flags[missing] = false;
    assert(!s.arm(flags[0], flags[1], flags[2], flags[3], flags[4], 100));
  }
  assert(!s.arm(true, true, true, true, true, 0));
  assert(!s.arm(true, true, true, true, true, 1001));
  assert(s.arm(true, true, true, true, true, 100));
  assert(!s.jog(0, 10, 100, 0, 500));
  assert(!s.jog(5, 10, 100, 0, 500));
  assert(!s.jog(1, 101, 100, 0, 500));
  assert(!s.jog(1, -101, 100, 0, 500));
  assert(!s.jog(1, 0, 100, 0, 500));
  assert(!s.jog(1, 10, 0, 0, 500));
  assert(!s.jog(1, 10, 501, 0, 500));
  assert(s.jog(4, -100, 500, 1000, 500));
  assert(!s.jog(1, 10, 100, 1100, 500));
  assert(!s.arm(true, true, true, true, true, 100));
  assert(!s.needs_stop(1499, true, true));
  assert(s.needs_stop(1500, true, true));
  assert(s.needs_stop(1100, false, true));
  assert(s.needs_stop(1100, true, false));
  s.stop();
  assert(!s.jog(1, 10, 100, 1501, 500));
  assert(s.arm(true, true, true, true, true, 100));
  assert(s.needs_stop(1600, true, false));
  assert(s.needs_stop(1600, false, true));
  s.stop();
  // 模擬用方向；實機設定由安裝後的方向核對決定。
  constexpr std::array<int, 4> forward{720, -720, 720, -720};
  assert(motor::encode(motor::Mode::pwm, forward, p));
  assert((p == motor::Packet{0x07, 0x02, 0xd0, 0xfd, 0x30, 0x02, 0xd0, 0xfd, 0x30}));
  assert(motor::encode(motor::Mode::pwm, {0, 0, 0, 0}, p));
  assert((p == motor::Packet{0x07, 0, 0, 0, 0, 0, 0, 0, 0}));
  assert(!s.jog_all(forward, 150, 2000, 150));
  assert(s.arm(true, true, true, true, true, 720));
  assert(!s.jog_all({720, -720, 0, -720}, 150, 2000, 150));
  assert(!s.jog_all({720, -721, 720, -720}, 150, 2000, 150));
  assert(!s.jog_all(forward, 151, 2000, 150));
  assert(s.jog_all(forward, 150, 2000, 150));
  assert(!s.jog_all(forward, 150, 2001, 150));
  assert(!s.needs_stop(2149, true, true));
  assert(s.needs_stop(2150, true, true));
  assert(s.needs_stop(2001, false, true));
  assert(s.needs_stop(2001, true, false));
  puts("PASS: packet bounds/sign/channel order; encoder signs; arm gates; finite jog; estop/link/deadline; no implicit resume");
}
