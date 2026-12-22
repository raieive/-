# 水洗黑板清潔機器人｜Pico W 韌體

搭配 [網頁控制台的 zigzag-console 分支](https://github.com/raieive/-hmi/tree/zigzag-console)。開發請先讀 [實機檢查表](docs/實機檢查表.md) 與 [Z 字韌體驗證](docs/Z字韌體驗證.md)。[舊交接紀錄](HANDOFF.md) 中的目錄及建置方式僅供追溯。

**曾有上電後馬達持續轉動的回報，原因未查明。** 先切斷馬達和泵浦的動力，確認能獨立斷電，僅測控制板與感測器。此版具備驅動能力，尚未實機驗收。禁止直接上板或帶載試跑。

## 同學拿到檔案後

1. 團隊配對檔是 `private/ble-auto-key.bin`，配套的 Pico W 韌體是 `private/pico_ble_zigzag.uf2`。兩者都含控制憑證，只供授權組員使用。不可放進網頁目錄、公開發布或轉成公開庫。若曾外洩，請換新金鑰、重建並更新板子，刪除檔案無法撤銷歷史版本。
2. 在本庫根目錄執行 `python test/verify_pair.py private/pico_ble_zigzag.uf2 private/ble-auto-key.bin`。預期看到 RP2040 和 matching BLE file。此項只查格式及配對，不能驗證實機安全或韌體來源。
3. 依檢查表隔離動力後，若需更新韌體，在 Pico W 斷電時按住 BOOTSEL 接上 USB，待出現 RPI-RP2 後放開。只複製上述 UF2 到該磁碟，板子會重新啟動。不要將 .bin 複製進磁碟。
4. 在網頁庫依 README 啟動首頁，用 Chrome 選取配對檔和裝置。先用「只測距」。舊版單頁 [tof-test.html](tof-test.html) 也能直接以本機 Chrome 開啟選檔測距，兩個控制頁請擇一使用。不可在韌體庫根目錄架設 HTTP 伺服器。
5. 紀錄四向距離與方向、斷線及重新上電結果。連線成功不代表可以行駛。請勿猜測轉向、換行或里程校正值。

## 從原始碼建置

在 Ubuntu 或 WSL 安裝 Git、CMake、Python 3、g++、Arm GNU 工具鏈以及含子模組的 Pico SDK。以下從本庫根目錄執行。已安裝 SDK 時略過 clone，設定 PICO_SDK_PATH 即可。

```bash
sudo apt update
sudo apt install git build-essential cmake python3 gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib libusb-1.0-0-dev pkg-config
git clone --branch 2.3.0 --recurse-submodules https://github.com/raspberrypi/pico-sdk.git "$HOME/pico-sdk"
export PICO_SDK_PATH="$HOME/pico-sdk"
bash test/run_host.sh
bash test/timed_cleaning_task/build_wsl.sh
```

測試環境為 Pico SDK 2.3.0 與 arm-none-eabi-gcc 10.3.1。如已有 picotool，可設定 `picotool_DIR` 指向其 CMake 設定目錄。否則首次建置可能需要連網。記憶體不足可先設定 `export JOBS=2`。

腳本先使用環境變數 `CLEANER_BLE_AUTO_KEY_FILE` 指定的 32 位元組檔案，其次使用團隊配對檔。兩者都沒有時，在 `$HOME/blackboard-zigzag` 首次產生本機隨機配對檔並重複使用。輸出 `$HOME/blackboard-zigzag/pico_ble_zigzag.uf2`，終端會顯示對應配對檔路徑。兩個 BLE 模式都編譯，僅複製 Z 字版。舊版 build_ble_release.sh 需要另外校正的計畫檔，不用於此流程。

## 修改入口

| 位置 | 用途 |
|---|---|
| pico_motor_bench/pico_motor_bench/auto_main.cpp | 控制迴圈、BLE 指令、感測器及停機 |
| 同目錄的 timed_cleaning_task.h、config.h | Z 字階段、出力與接腳設定 |
| pico_motor_bench/common、pico_motor_bench/pico_ble_status | 共用狀態與 BLE 協定 |
| pico_motor_bench/vendor/vl53l0x-1.3.1 | 測距驅動及授權 |
| test/ | 主機測試、交叉編譯和配對檢查 |

Web Bluetooth 直接連線，不需要 ROS 2 節點、資料庫或 USB 橋接。若變動協定或任務邏輯，請同步調整網頁庫並跑兩端重播。
