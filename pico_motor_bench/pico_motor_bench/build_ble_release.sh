#!/usr/bin/env bash
# 建置可行駛的 BLE 自動清潔韌體（pico_auto_cleaner）。
# 用法（在 WSL Ubuntu 執行）：
#   bash build_ble_release.sh            # 黑板實機版
#   bash build_ble_release.sh ground     # 地面台架測試版（略過貼板姿態判斷，不可上黑板）
# 計畫檔：web-hmi/.wrangler/pico-startup/auto-plan.txt，只放 14 個整數，以空白分隔。
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PLAN_FILE="$ROOT/web-hmi/.wrangler/pico-startup/auto-plan.txt"
KEY_FILE="$ROOT/web-hmi/.wrangler/pico-startup/ble-auto-key.bin"
SDK="${PICO_SDK_PATH:-$HOME/pico-sdk}"
MODE="${1:-board}"
BUILD="$HOME/pico-ble-release-$MODE"

[ -f "$PLAN_FILE" ] || { echo "找不到計畫檔：$PLAN_FILE"; exit 1; }
[ -f "$KEY_FILE" ]  || { echo "找不到 BLE 金鑰檔：$KEY_FILE"; exit 1; }
# 去掉換行與多餘空白，只留 14 個整數。
PLAN="$(tr -s ' \r\n\t' ' ' < "$PLAN_FILE" | sed 's/^ //; s/ $//')"
COUNT=$(wc -w <<< "$PLAN")
[ "$COUNT" -eq 14 ] || { echo "計畫檔需要 14 個整數，目前有 $COUNT 個：$PLAN"; exit 1; }

EXTRA=()
if [ "$MODE" = "ground" ]; then
  EXTRA+=(-DCLEANER_GROUND_TEST=ON)
  echo "!! 地面台架測試版：已略過貼板姿態判斷，不可用於黑板實機 !!"
elif [ "$MODE" != "board" ]; then
  echo "模式只能是 board 或 ground"; exit 1
fi

mkdir -p "$BUILD"
cd "$BUILD"
cmake -DPICO_SDK_PATH="$SDK" \
      -DCLEANER_MOTOR_PROFILE=gm37_270_type2 \
      -DCLEANER_BLE_AUTO_KEY_FILE="$KEY_FILE" \
      -DCLEANER_LOCAL_PLAN="$PLAN" \
      -DCLEANER_BLE_CALIBRATION_VERIFIED=ON \
      -DCLEANER_GROUND_TEST=OFF "${EXTRA[@]}" \
      "$ROOT/firmware/pico_motor_bench"
make -j"$(nproc)" pico_auto_cleaner

OUT="$ROOT/outputs/pico_ble_release_${MODE}_$(date +%Y%m%d_%H%M).uf2"
cp pico_auto_cleaner.uf2 "$OUT"
echo "完成：$OUT"
echo "計畫：$PLAN"
echo "注意：UF2 內含 BLE 金鑰，請勿外流。"
