// C++17 主機端測試。加 --trace 時逐週期輸出給 TypeScript 版本重播。
#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <string_view>

#include "timed_cleaning_task.h"

namespace {
using cleaner::TimedCleaningTask;
using Phase = cleaner::BleCleaningPhase;
using Motion = cleaner::BleCleaningMotion;
constexpr int tick = 40;
constexpr double width = 2000, height = 1000, half = 105;

struct Board {
  double x, y, angle;
  bool sides = true, rear = true;

  // 僅模擬理想幾何，不含打滑及轉角誤差。
  int ray(double offset) const {
    const double rad = (angle + offset) * std::acos(-1.) / 180.;
    const auto reach = [](double pos, double limit, double v) {
      return v > 1e-6 ? (limit - pos) / v : v < -1e-6 ? -pos / v : 1e9;
    };
    const double r = std::min(reach(x, width, std::cos(rad)), reach(y, height, std::sin(rad)));
    return std::clamp(static_cast<int>(std::lround(r - half)), 1, 2000);
  }

  void move(Motion motion) {
    if (motion == Motion::forward) {
      const double rad = angle * std::acos(-1.) / 180.;
      x += std::cos(rad) * 6.;
      y += std::sin(rad) * 6.;
      assert(x >= half && x <= width - half && y >= half && y <= height - half);
    } else if (motion == Motion::stop) {
      angle = std::round(angle / 90.) * 90.;
    } else {
      angle += motion == Motion::right ? 3.6 : -3.6;
    }
  }
};

TimedCleaningTask configured() {
  TimedCleaningTask t;
  t.config = {0, 1000, 1400};
  return t;
}

void run(Board b, Phase first, bool trace) {
  auto t = configured();
  const auto left = [&]() { return b.sides ? b.ray(270) : 0; };
  const auto right = [&]() { return b.sides ? b.ray(90) : 0; };
  const int back = b.rear ? b.ray(180) : 0;
  assert(t.start(64, true, 0, b.ray(0), back, left(), right()));
  assert(t.phase == first);
  if (trace) std::printf("S %d %d %d %d %d\n", b.ray(0), back, left(), right(), int(t.phase));
  bool stopped = true, transit = false, spray = false;
  double min_y = height, max_y = 0;
  for (int ms = tick; ms <= 900000 && t.phase != Phase::complete; ms += tick) {
    const int f = b.ray(0), l = left(), r = right();
    const Motion motion = t.step(ms, f, l, r, stopped);
    const bool pump = t.pump(ms, motion != Motion::stop);
    if (trace) {
      std::printf("T %d %d %d %d %d %d %d %u %u %d\n", ms, f, l, r, int(stopped),
                  int(motion), int(t.phase), t.completed, t.sweep(), int(pump));
    }
    assert(t.phase != Phase::fault && t.phase != Phase::blocked);
    if (pump) {
      assert(motion != Motion::stop);  // 只在確定移動時噴。
      spray = true;
    }
    if (t.phase == Phase::transit) transit = true;
    if (t.phase == Phase::straight && motion == Motion::forward) {
      min_y = std::min(min_y, b.y);
      max_y = std::max(max_y, b.y);
    }
    stopped = motion == Motion::stop;
    b.move(motion);
  }
  assert(t.phase == Phase::complete && stopped && spray && transit && t.sweep() == 1);
  constexpr double reach = half + TimedCleaningTask::trigger_mm + 10;  // 到邊時車身中心離框最近距離＋容差。
  assert(min_y <= reach && max_y >= height - reach);
}

void limits() {
  static_assert(TimedCleaningTask::trigger_mm == 250);
  auto t = configured();
  assert(!t.start(1, false, 0, 500));
  assert(!t.start(0, true, 0, 500) && !t.start(65, true, 0, 500));
  assert(t.start(1, true, 0, 251));
  // 移動一開始就噴：開 2 秒、關 2 秒；停下後關泵，下一段移動重新從「開」開始。
  assert(!t.pump(0, false) && t.pump(10, true) && t.pump(2009, true) && !t.pump(2010, true) &&
         !t.pump(4009, true) && t.pump(4010, true) && !t.pump(4100, false) && t.pump(4140, true) &&
         !t.pump(6140, true));
  assert(t.step(5040, 120, 0, 0, false) == Motion::stop && t.phase == Phase::complete);
  assert(t.start(2, true, 0, 500));
  assert(t.step(40, 0, 0, 0, false) == Motion::stop && t.phase == Phase::fault);
  assert(t.start(2, true, 0, 500));
  assert(t.step(180000, 500, 0, 0, false) == Motion::stop && t.phase == Phase::fault);
  assert(t.start(2, true, 0, 120));
  for (unsigned i = 1; i <= 3; ++i) {  // 出發轉向不加停頓：轉 1000 ms，重測停 1000 ms。
    assert(t.step(2000 * i - 1000, 120, 0, 0, false) == Motion::stop);
    assert(t.step(2000 * i, 120, 0, 0, true) == Motion::stop);
  }
  assert(t.phase == Phase::blocked && !t.resume(6000, 0., 120, true));
  assert(!t.resume(6000, 0., 251, false) && t.resume(6000, 0., 251, true));
  assert(t.start(3, true, 0, 500));
  t.step(40, 120, 0, 0, false);  // 到邊：先停 1 秒再轉。
  assert(t.step(1039, 500, 0, 0, false) == Motion::stop);
  assert(t.step(1040, 500, 0, 0, false) != Motion::stop);
  t.step(2040, 500, 0, 0, false);
  assert(t.step(3039, 500, 0, 0, false) == Motion::stop && t.phase != Phase::fault);
  t.step(3040, 500, 0, 0, false);  // 停頓滿 1 秒仍未確認停車。
  assert(t.phase == Phase::fault);
}
}  // namespace

int main(int argc, char** argv) {
  const bool trace = argc == 2 && std::string_view(argv[1]) == "--trace";
  limits();
  run({900, 550, 0}, Phase::straight, trace);
  run({1855, 500, 0}, Phase::around, trace);
  run({1855, 135, 0, false, false}, Phase::right, trace);
  run({700, 125, 0}, Phase::straight, trace);
  run({900, 550, 0, false, true}, Phase::straight, trace);
  std::fprintf(stderr, "PASS: five boards, spray, stop, search, fault, resume and limits\n");
}
