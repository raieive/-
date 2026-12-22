#include <cassert>

#include "ble_cleaning_task.h"

int main() {
  using cleaner::BleCleaningMotion;
  using cleaner::BleCleaningPhase;
  cleaner::BleCleaningTask task;
  assert(!task.start(2, false, 10));
  assert(!task.start(65, true, 10));
  assert(task.start(2, true, 10));
  assert(task.step(20, 0, 0, 400, true, true) == BleCleaningMotion::forward);
  assert(!task.spray(15, 0));
  assert(!task.spray(20, 1));
  assert(!task.spray(1019, 2));
  assert(task.spray(1020, 3));
  assert(!task.spray(3020, 4));
  assert(task.spray(5020, 5));
  assert(task.step(5040, 199, 0, 200, true, false) == BleCleaningMotion::stop);
  assert(task.completed == 0);
  assert(task.step(5080, 199, 0, 200, true, true) == BleCleaningMotion::right);
  assert(task.step(5100, 199, -90, 200, true, false) == BleCleaningMotion::stop);
  assert(task.step(5300, 199, -90, 200, true, true) == BleCleaningMotion::stop);
  assert(task.phase == BleCleaningPhase::check_right);
  assert(task.step(5340, 199, -90, 200, true, true) == BleCleaningMotion::stop);
  assert(task.step(5380, 199, -90, 200, true, true) == BleCleaningMotion::left);
  assert(task.step(5420, 199, 89, 200, true, false) == BleCleaningMotion::left);
  assert(task.step(5460, 199, 90, 200, true, false) == BleCleaningMotion::stop);
  assert(task.step(5700, 199, 90, 200, true, true) == BleCleaningMotion::stop);
  assert(task.phase == BleCleaningPhase::blocked);
  assert(task.step(5740, 199, 90, 250, true, true) == BleCleaningMotion::stop);
  assert(!task.resume(5740, 199, 0, true));
  assert(!task.resume(5740, 199, 200, true));
  assert(!task.resume(5740, 199, 201, false));
  assert(task.resume(5740, 199, 201, true));
  assert(task.step(5780, 199, 90, 600, true, true) == BleCleaningMotion::forward);
  assert(!task.spray(5780, 199));
  assert(!task.spray(5781, 200));
  assert(task.spray(6781, 201));
  assert(task.step(6800, 398, 90, 600, true, false) == BleCleaningMotion::forward);
  assert(task.completed == 0);
  assert(task.step(6840, 399, 90, 600, true, false) == BleCleaningMotion::forward);
  assert(task.completed == 1);
  assert(task.step(9000, 599, 90, 600, true, false) == BleCleaningMotion::stop);
  assert(task.completed == 2 && task.phase == BleCleaningPhase::complete);

  assert(task.start(1, true, 9000));
  assert(task.step(9040, 0, 0, 100, true, true) == BleCleaningMotion::stop);
  assert(task.step(9080, 0, 0, 100, false, true) == BleCleaningMotion::stop);
  assert(task.phase == BleCleaningPhase::fault);
}
