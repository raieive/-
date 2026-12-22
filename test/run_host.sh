#!/usr/bin/env bash
# 離線測試，不開啟 USB 或藍牙。可傳入一個路徑儲存重播資料。
set -euo pipefail
cd "$(dirname "$0")/.."
dir="$(mktemp -d)"
trap 'rm -f "$dir/check"; rmdir "$dir"' EXIT
check() {
  g++ -std=c++17 -Wall -Wextra -Werror -pedantic -I pico_motor_bench/pico_motor_bench "$@" -o "$dir/check"
  "$dir/check"
}
for src in test/tof_*/*.cpp; do check "$src" pico_motor_bench/vendor/vl53l0x-1.3.1/VL53L0X.cpp; done
for src in test/pico_motor_bench/*.cpp; do check "$src"; done
for profile in 0 1 2; do check "-DCLEANER_MOTOR_PROFILE_ID=$profile" test/motor_profiles/host_tests.cpp; done
check test/timed_cleaning_task/host_tests.cpp
if [[ $# -gt 0 ]]; then "$dir/check" --trace > "$1"; fi
