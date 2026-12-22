#!/usr/bin/env bash
# 在 WSL 或 Linux 建置。不要將輸出放入網頁根目錄。
set -euo pipefail
umask 077
repo="$(cd "$(dirname "$0")/../.." && pwd)"
work="${ZZ_BUILD_DIR:-$HOME/blackboard-zigzag}"
mkdir -p "$work"
work="$(cd "$work" && pwd)"
sdk="${PICO_SDK_PATH:-$HOME/pico-sdk}"
test -f "$sdk/external/pico_sdk_import.cmake" || { echo "Set PICO_SDK_PATH to the Pico SDK with submodules" >&2; exit 1; }
# 指定外部金鑰時絕不覆寫。沒有團隊檔案才建立獨立的本機配對。
if [[ -n "${CLEANER_BLE_AUTO_KEY_FILE:-}" ]]; then
  key="$(realpath -e "$CLEANER_BLE_AUTO_KEY_FILE")"
elif [[ -f "$repo/private/ble-auto-key.bin" ]]; then
  key="$repo/private/ble-auto-key.bin"
else
  key="$work/ble-auto-key.bin"
  if [[ ! -e "$key" ]]; then
    python3 - "$key" <<'PY'
import secrets
import sys
from pathlib import Path

with Path(sys.argv[1]).open("xb") as output:
    output.write(secrets.token_bytes(32))
PY
  fi
fi
[[ -f "$key" && "$(wc -c < "$key")" -eq 32 ]] || { echo "Expected a 32-byte BLE key" >&2; exit 1; }
# 每次取乾淨的副本，避免 WSL 的路徑空格及上次編譯快取影響結果。
run="$(mktemp -d "$work/run-XXXXXXXX")"
cp -R "$repo/pico_motor_bench" "$run/src"
options=()
if [[ -n "${picotool_DIR:-}" ]]; then options+=("-Dpicotool_DIR=$picotool_DIR"); fi
for mode in ON OFF; do
  build="$run/build-$mode"
  cmake -S "$run/src/pico_motor_bench" -B "$build" \
    -DPICO_SDK_PATH="$sdk" "${options[@]}" \
    -DCLEANER_MOTOR_PROFILE=gm37_270_type2 -DCLEANER_BLE_AUTO_KEY_FILE="$key" \
    -DCLEANER_TIMED_MODE="$mode" -DCLEANER_GROUND_TEST=OFF -DCLEANER_STANDALONE=OFF
  cmake --build "$build" -j "${JOBS:-6}" --target pico_auto_cleaner
done
cp "$run/build-ON/pico_auto_cleaner.uf2" "$work/pico_ble_zigzag.uf2"
printf 'Zigzag UF2: %s\nPairing file: %s\nKeep both private.\n' "$work/pico_ble_zigzag.uf2" "$key"
