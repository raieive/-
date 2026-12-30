# Codex 接續工作：ROS 2 橋接（B 方案）

最後更新：2026-12-24。**請先讀完本檔，再讀 `ros2/README.md`。**後者寫的是架構、安全規則和 ROS 介面。

## 背景（一段話）

這是水洗黑板清潔機器人，主控是 Pico W，用 ToF 加時間控制走 Z 字路徑。原本是網頁直接用 Web Bluetooth 控制 Pico。團隊決定改走 **B 方案**：Pico 韌體不改，也不使用 micro-ROS；筆電上的 ROS 2 透過「Windows 藍牙閘道」來控制 Pico，目的是讓系統更容易擴充。

這台筆電的環境是 Windows 11 加 WSL2，ROS 2 要裝在 WSL 的 Ubuntu 24.04 上，版本是 Jazzy。WSL2 不能直接使用筆電的藍牙，所以藍牙這一段（閘道）放在 Windows 端跑。

## 倉庫與分支

| 倉庫 | 本機路徑 | 工作分支 | 備份（不要改） |
|---|---|---|---|
| https://github.com/raieive/-（韌體＋`ros2/`） | `C:\Users\andre\Downloads\pico_ble_tof_timed_20261216` | `ros2-bridge` | 標籤 `pre-ros2-2026-12-24`、分支 `pre-ros2`、`main` |
| https://github.com/raieive/-hmi（網頁） | `...\pico_ble_tof_timed_20261216\web-hmi (2)\web-hmi` | `ros2-bridge` | 標籤 `pre-ros2-2026-12-24`、分支 `pre-ros2`、`zigzag-console` |

所有改動都提交到 `ros2-bridge`。**不要動 `main`、`zigzag-console`、`pre-ros2`，也不要動備份標籤。**

## 絕對不能做的事

1. **不可提交金鑰或 UF2。**`水洗黑板機器人_韌體與網頁_組內交接/zigzag-firmware/private/` 裡面的 `ble-auto-key.bin` 和 `pico_ble_zigzag.uf2` 已被 `.gitignore` 排除。測試一律用隨機產生的測試金鑰。
2. **不可讓實機上黑板行駛。**實體急停 GP14 在實機上**沒有作用**，原因還沒查出來；另外曾經發生上電後馬達一直轉。測真機只能在**隔離馬達與水泵動力**的狀態下，並且只用 `prepare`（只測距）。
3. **不可讓閘道自己產生心跳。**心跳只能來自 ROS 端的操作者（`/cleaner/heartbeat`），這是整套安全設計的核心。
4. **不可移除以下任何一條停車機制**（詳見 README 的安全規則表）：
   - 「無操作者時拒絕開始」；
   - 「操作者心跳中斷時停車」；
   - 「上游斷線時送停止」；
   - 「停止忙碌超過 0.3 秒就斷開藍牙」。

## 這台電腦已裝好的工具

| 工具 | 路徑或指令 |
|---|---|
| Node 24.24 | `C:\Users\andre\AppData\Roaming\fnm\node-versions\v24.24.0\installation\node.exe`（PATH 裡沒有 `node`） |
| Python 3.12 | `C:\Users\andre\AppData\Local\Programs\Python\Python312\python.exe`（PATH 裡的 `python` 是 Microsoft Store 捷徑，不能用），已裝 bleak 3.1 |
| 韌體工具鏈 | Pico SDK 2.3.0 `C:\Users\andre\pico-sdk`、Arm GCC 14.2、CMake 4.5、Ninja、WinLibs g++ 16、picotool `C:\Users\andre\pico-tools\picotool` |
| WSL | 3.0.5，虛擬化已正常（`HypervisorPresent=True`）。2026-12-24 已開始安裝 `Ubuntu-24.04`，用 `wsl -l -v` 確認是否完成 |
| PowerShell 5.1 | 腳本檔要存成 **UTF-8 with BOM**，否則中文會變亂碼 |

## 已完成並驗證

- `ros2/gateway/cleaner_protocol.py`：BLE 協定（HMAC 簽章、狀態 v4、校正 v2），和網頁的 `app/pico/auto-ble-client.ts` 逐欄位對應。
- `ros2/gateway/cleaner_gateway.py`：Windows 閘道。有 BLE 模式（bleak）和模擬模式（`--fake`），上游用 TCP 8770 傳送 JSON lines。
- `ros2/src/cleaner_bridge/cleaner_bridge/core.py`：橋接核心，不依賴 ROS。
- `ros2/sim/fake-pico.mjs`：模擬 Pico，沿用網頁庫的 `app/pico/demo-link.ts`，並加上挑戰碼和 HMAC 驗證。網頁庫的 `ros2-bridge` 分支已讓 demo-link 輸出原始位元組。
- `ros2/test/test_bridge_e2e.py`：端對端測試，**18/18 通過**。執行方式：
  ```powershell
  & "C:\Users\andre\AppData\Local\Programs\Python\Python312\python.exe" ros2\test\test_bridge_e2e.py --node "C:\Users\andre\AppData\Roaming\fnm\node-versions\v24.24.0\installation\node.exe"
  ```

## 已在 ROS 2 Jazzy 上驗證（2026-12-24 下午）

- `ros2/src/cleaner_interfaces/`（`CleanerStatus.msg`、`CleanerCommand.srv`）
- `ros2/src/cleaner_bridge/cleaner_bridge/node.py`（rclpy 節點）
- `ros2/src/cleaner_bridge/launch/bridge.launch.py`
- `ros2/setup_wsl.sh`

以上都已在 WSL 的 ROS 2 Jazzy 上 `colcon build` 並通過 `run_ros_sim.ps1 -Rosbridge`（ROS 2 14/14、rosbridge 9/9）。**閘道的 BLE 模式仍未接過真的 Pico。**

## 在另一台電腦（Windows＋WSL）重建環境

本檔的絕對路徑都是原筆電的，換電腦時依下面步驟，並在腳本參數中改成新路徑。

1. **兩個倉庫的相對位置要對**：`ros2/sim/fake-pico.mjs` 預設在 `<韌體庫>/web-hmi (2)/web-hmi` 找網頁庫。
   ```powershell
   git clone -b ros2-bridge https://github.com/raieive/-.git cleaner-firmware
   git clone -b ros2-bridge https://github.com/raieive/-hmi.git "cleaner-firmware\web-hmi (2)\web-hmi"
   ```
   如果放在別的地方，執行前設定 `$env:WEB_HMI_DIR = "<網頁庫路徑>"`。
2. **Windows 端**：
   - Node.js 24（例如 `winget install Schniz.fnm` 再 `fnm install 24`）；
   - Python 3.10 以上，加 `pip install bleak`（只有接真機才需要 bleak）；
   - 打開藍牙（接真機時才需要）。
3. **WSL 端**：
   - 需要 Ubuntu 24.04，ROS 2 Jazzy 只支援 24.04。
   - 若已有 ROS 2 Jazzy，`setup_wsl.sh` 會跳過安裝，只補裝 rosbridge 並建置。
   - 執行：
     ```powershell
     wsl -d Ubuntu-24.04 -- bash -lc "cp -r '/mnt/<韌體庫的 WSL 路徑>/ros2' ~/cleaner_ros2 && cd ~/cleaner_ros2 && find . -type f -exec sed -i 's/\r$//' {} + && bash setup_wsl.sh"
     ```
   - 會用到 `sudo`，需要輸入該 WSL 帳號的密碼。
4. **執行測試**（參數要換成新電腦的路徑）：
   ```powershell
   powershell -ExecutionPolicy Bypass -File ros2\test\run_ros_sim.ps1 -Rosbridge `
     -Node "<node.exe 路徑>" -Python "<python.exe 路徑>" `
     -Distro Ubuntu-24.04 -WslUser <WSL 使用者> -WslWorkspace /home/<WSL 使用者>/cleaner_ros2
   ```
   預期結果：ROS 2 14/14、rosbridge 9/9。
5. 不用 ROS 的快速測試：
   ```powershell
   python ros2\test\test_bridge_e2e.py --node <node.exe>
   ```
   預期 18/18。
6. **每次改了 `ros2/` 的程式**，都要重新複製到 WSL、去掉 CRLF，再 `colcon build --symlink-install`。`run_ros_sim.ps1` 不會自動同步。

## 2026-12-24 下午進度更新

- 待辦 1、2 **已完成**：WSL 已有 `Ubuntu-24.04`（從驗證過的 `C:\Users\andre\wsl-images\ubuntu-24.04.5-wsl-amd64.wsl` 安裝，以 root 使用，尚未建立一般帳號），ROS 2 Jazzy＋rosbridge 已裝，工作區在 WSL 的 `/root/cleaner_ros2`（從 Windows 的 `ros2/` 複製，修改後要重新複製、去掉 CRLF、`colcon build`）。
- 一鍵測試：`powershell -ExecutionPolicy Bypass -File ros2\test\run_ros_sim.ps1 -Rosbridge` → ROS 2 14/14、rosbridge 9/9。
- 修正：閘道↔橋接加 `welcome` 交握（WSL localhost 轉送的假連線問題）；橋接 1 Hz 保底發布狀態；`setup_wsl.sh` 的 `set -u` 問題。
- **待辦 3 已完成**。見 [網頁庫測試與操作](https://github.com/raieive/-hmi/blob/ros2-bridge/docs/ROS2.md)。控制台在本機 39122，使用 rosbridge 9090。已用 Chrome、WSL Jazzy、Windows 閘道與模擬 Pico 驗證。
- **待辦 4 尚待實機驗收**。已比對韌體並修正模擬挑戰碼，新增隔離測距工具。請先確認在場、動力隔離與獨立斷電，再看 [實機檢查](../docs/ros2-isolated-tof.md)。模擬數據不得當成實機驗收。

## 待辦（依順序，每完成一項就提交並推送到 `ros2-bridge`）

### 1. WSL 安裝 ROS 2 並建置

```powershell
wsl -l -v                                   # 確認 Ubuntu-24.04 已安裝
wsl -d Ubuntu-24.04 -u root -- bash /mnt/c/Users/andre/Downloads/pico_ble_tof_timed_20261216/ros2/setup_wsl.sh
```

注意事項：
- `setup_wsl.sh` 用的是 `sudo`；用 root 執行時 `sudo` 仍然存在，可以直接跑。
- 若要建立一般使用者帳號，請使用者自己執行 `wsl -d Ubuntu-24.04`，並自己設定密碼。
- 建議把工作區**複製到 WSL 的家目錄**再建置（例如 `cp -r /mnt/c/.../ros2 ~/cleaner_ros2`），避免在 `/mnt/c` 上 `colcon build` 的速度和權限問題。

**驗收**：`colcon build` 成功；`ros2 interface show cleaner_interfaces/msg/CleanerStatus` 有輸出。

### 2. 讓 ROS 節點在模擬模式跑通

1. Windows 端啟動模擬 Pico：
   ```powershell
   node.exe ros2\sim\fake-pico.mjs --key <測試金鑰> --port 8771 --speed 10
   ```
2. Windows 端啟動閘道：
   ```powershell
   python ros2\gateway\cleaner_gateway.py --key <同一把測試金鑰> --fake 127.0.0.1:8771
   ```
3. WSL 端啟動橋接：
   ```bash
   ros2 launch cleaner_bridge bridge.launch.py
   ```
4. 閘道會連 `127.0.0.1:8770`，這需要 Windows 能連到 WSL。如果連不到：在 launch 加 `listen_port`，或在 `node.py` 參數加 `listen_host:=0.0.0.0`，或在 `.wslconfig` 設定 `networkingMode=mirrored`。
5. 依 README 的範例指令操作（heartbeat、prepare、lock_origin、start、estop）。

**驗收**：`/cleaner/status` 的 `phase` 會變化，最後 `stop_reason_text` 是 `done`；停發 heartbeat 後約 1 秒內停車。

**建議**：寫一個 `ros2/test/test_ros_launch.py`（launch_testing 或 pytest），把上面這個流程自動化。

### 3. 網頁改走 rosbridge（網頁庫的 `ros2-bridge` 分支）

- 在 `app/pico/use-cleaner-ble.ts` 的 `Link` 介面加一種實作 `ros-link.ts`，直接寫 rosbridge v2 的 JSON 協定，不需要新增依賴：
  - `read()`：回傳最新一筆 `/cleaner/status_raw`（`std_msgs/UInt8MultiArray`），用現有的 `decodeStatus(new DataView(...))` 解碼。
  - `readCalibration()`：同上，改用 `/cleaner/calibration_raw` 和 `decodeCalibration`。
  - `send(op, arg)`：`op === 5`（心跳）時改成發布 `/cleaner/heartbeat`；其他指令呼叫服務 `/cleaner/command`，`action` 名稱用 `cleaner_protocol.OPS` 的反查表。
  - 注意：hook 的 `issue()` 自己會比對序號，所以 `send()` 等服務回覆完成即可。
- `zigzag-console.tsx` 加一個「透過 ROS 2 連線（ws://localhost:9090）」按鈕。
- 測試：新環境先執行 `npm ci`，再用 Node 24 的 `node --test test/ros-link.test.mjs` 測試假的 WebSocket 物件。

### 4. 閘道接真的 Pico（需要使用者在場）

- 2026 年 12 月 24 日已連到唯一符合的 Pico W，`prepare` 與 `stop` 均獲接受，前、左、右有有限距離，後方 5 筆均為 65535，尚待近距離標的重測。詳見 [實機紀錄](../docs/ros2-isolated-tof.md)。下次請重新確認在場、馬達和水泵動力隔離與獨立斷電，再用 Windows 單次測試工具呼叫閘道：
  ```powershell
  python ros2\test\check_isolated_tof.py --isolated --key "<交接包>\private\ble-auto-key.bin"
  ```
  此工具使用 `cleaner_gateway.py`，不啟動上游。只呼叫 `prepare`，確認四向 ToF 有讀值，然後呼叫 `stop`。記錄讀值及停止回覆後再更新驗收狀態。
- 已對照 `pico_motor_bench/pico_ble_status/auto_ble.cpp`。模擬 Pico 每次讀取挑戰碼時換新，期限 1.5 秒，單次使用，連線結束即失效。

### 5. 其他

- 另見 [轉向影片分析與離線對照頁](../docs/turn-review.md)。影片中未完成換行，尚無同步遙測可確認原因，未改動韌體轉向參數。
- **2026-12-25 到邊門檻 120 → 180 mm**（使用者回報 12 cm 太近）。韌體 `TimedCleaningTask::trigger_mm` 與網頁 `triggerMm`（`timed-logic.ts`、`zigzag-task.ts`）已同步，測試的涵蓋範圍改由門檻推算。原地轉時四角餘裕約 137 mm；代價是靠框約 175 mm 寬的帶狀區域車身不會經過。**尚未重新編譯 UF2、未上板驗證**；轉 90° 與換行時間仍未校正。
- **2026-12-27 急停更正**：機器**沒有實體急停按鈕**，GP14 未接（內部上拉，讀值恆為放開）。「急停沒作用」指的是**網頁急停**（BLE op 7）在行駛中沒讓馬達停。停止路徑：Pico → I²C1（GP2/GP3）→ 馬達板 0x26 寫零；馬達板會維持最後的 PWM。實測：接電池（約 15.1 V）時靜止狀態按網頁急停，`stop_ack=true`、`estop=true`，路徑正常。推測行駛中馬達雜訊卡住 I²C 導致送零失敗；`94a1153` 在送零失敗時解鎖馬達匯流排（9 個 SCL＋STOP、重新初始化）再重送，閒置時每 100 ms 重試。已用 BOOTSEL 燒錄到 P91382C（USB 1200 baud 重開無法使用，只能 BOOTSEL）。**尚未驗證行駛中急停**：需架空、履帶離地，用校正前進時按網頁急停。建議硬體加馬達電源開關。
- **2026-12-27 到邊每個動作之間停 1 秒**（使用者要求，方便現場觀察）。`TimedCleaningTask::pause_ms = 1000`／網頁 `pauseMs`：行進中到邊先停 1 秒再轉；轉彎後的重測停頓由 240 ms 改為 1 秒；轉彎與換行計時從停頓結束才開始。網頁測試 `at the edges every action is separated by a 1 s stop` 驗證整趟最短停頓。已交叉編譯，**未燒錄、未上板**。

- **2026-12-28 鍵盤遙控＋到邊 250 mm**：網頁「前方 ToF 走勢」下方加 WASD 遙控（每次按住送 0.5 s 的校正動作，放開 0.5 s 內停）。新增 op 20 `calib_reverse`（後退）。到邊門檻 180 → 250 mm。兩者都已燒錄到 P91382C。轉彎是原地差速（一輪前進一輪後退），使用者回報轉彎時有一側不動，原因待查。
- **2026-12-30 Wi-Fi 控制通道（尚未上板）**：Pico W 以 station 模式加入熱點，TCP 8771 提供與模擬 Pico 相同的一行 JSON 請求，UDP 8772 回應 `CLEANER?` 尋找。驗證直接呼叫 `auto_ble_read/auto_ble_write`（每條 TCP 連線用 0x1000 起的連線代號），所以 HMAC、一次一個控制端、斷線停車（link_lost）都與藍牙相同；3 s 沒有請求或熱點斷線就關閉連線。藍牙保留。
  - 建置：多加 `-DCLEANER_WIFI_FILE=<兩行檔：熱點名稱、密碼>`（`zigzag-firmware/private/wifi.txt`，不進版控），會改用 `pico_cyw43_arch_lwip_poll`。熱點名稱比對 ASCII 不分大小寫。另開建置資料夾（例如 `build-wifi`）；不加此選項時韌體與原本完全相同。
  - 閘道：`python cleaner_gateway.py --key ble-auto-key.bin --wifi`（自動尋找）或 `--wifi 172.20.10.5`。iPhone 熱點要開「最大化相容性」（2.4 GHz）。
  - 測試：`test/wifi_line/host_tests.cpp`（解析器）；閘道對模擬 Pico 的尋找、簽章、錯誤簽章拒絕已手動驗證；e2e 18/18。
  - 已燒錄並上線：Pico 連上 iPhone 熱點（DHCP 172.20.10.2），閘道 `--wifi` 讀狀態中位數 10 ms。
- **2026-12-30 水泵與噴水總開關**：GP17 改為馬達確定在動才噴（任何移動，每段一開始就噴，開 2 s 關 2 s）。新增 op 21 `set_spray`（0/1，運轉中與急停時閘道都放行）。`CleanerStatus.msg` 加 `spray_enabled`、`pump_on`（已 `colcon build`）。網頁水泵卡片改讀 Pico 回報並加總開關。e2e 21/21。
- `cleaner_protocol.py` 和 `auto-ble-client.ts` 是同一個協定的兩份實作。修改協定時兩邊都要改，並重跑 e2e 測試。
- 實體急停修好前，任務只到「隔離動力測試」為止。

## 檔案地圖

見 `ros2/README.md` 最後的「檔案」一節。
