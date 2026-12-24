# ROS 2 橋接（B 方案）

讓 ROS 2 能監看與控制 Pico W 黑板清潔機器人。**Pico 韌體完全不用改**（不使用 micro-ROS），沿用現有的簽章 BLE 協定與 Pico 端的安全機制。

不想用 ROS 時，直接回到備份：兩個倉庫的標籤 `pre-ros2-2026-12-24`（或分支 `pre-ros2`）就是只用網頁＋藍牙的版本，對應已驗證的 `pico_ble_zigzag_04a2ee7.uf2`。

## 架構

```
            Windows                                   WSL Ubuntu 24.04（ROS 2 Jazzy）
┌─────────────────────────────┐   TCP 8770    ┌─────────────────────────────────────────┐
│ gateway/cleaner_gateway.py  │◀────────────▶│ cleaner_bridge 節點                       │
│  · bleak 連 Pico（BLE）      │  JSON 一行一筆 │  · /cleaner/status、/cleaner/tof/*       │
│  · 金鑰只在這裡，負責簽章     │              │  · /cleaner/command 服務                 │
│  · 確認 Pico 是否接受指令     │              │  · 訂閱 /cleaner/heartbeat（操作者在場）  │
└──────────────▲──────────────┘              │  · rosbridge ws://localhost:9090（網頁）  │
               │ BLE                          └─────────────────────────────────────────┘
          Pico W（不用改）
```

WSL 2 無法直接使用筆電的藍牙，所以藍牙這一段放在 Windows 端。Windows 的 `127.0.0.1` 會自動轉送到 WSL 的連接埠。

## 安全規則（任何一層掛掉，Pico 都會停）

| 狀況 | 結果 | 由誰保證 |
|---|---|---|
| 沒有操作者心跳（`/cleaner/heartbeat` 超過 0.6 秒沒更新）時要求開始／繼續 | 拒絕 | 橋接節點 |
| 行駛中操作者心跳中斷 | 橋接節點立刻送停止（測試約 0.6～0.75 秒停下） | 橋接節點 |
| ROS 端或 WSL 當掉 | 閘道偵測到斷線，送停止；就算閘道也掛了，Pico 1 秒收不到心跳也會自己停 | 閘道＋韌體 |
| 藍牙斷線 | Pico 以 link_lost 停車；閘道自動重連，**重連後不會自動繼續** | 韌體 |
| 停止／急停時連線忙碌超過 0.3 秒 | 閘道直接斷開藍牙，讓 Pico 停車 | 閘道＋韌體 |
| 參數超出範圍（例如開始 0 行） | 在閘道就擋下，不送到 Pico | 閘道 |

閘道從不自行產生心跳，心跳一定來自 ROS 端的操作者，所以「沒有人在看」時機器人一定會停。**實體急停 GP14 目前在實機上沒有作用，修好並實測前不要讓機器人上黑板行駛。**

## ROS 介面

| 名稱 | 類型 | 說明 |
|---|---|---|
| `/cleaner/status` | `cleaner_interfaces/CleanerStatus` | 連線、階段、行數、四向 ToF、電池、停止原因、操作者是否在場（約 6 Hz） |
| `/cleaner/tof/front`、`back`、`left`、`right` | `sensor_msgs/Range` | 公尺；超出量程 `+inf`，沒有讀值 `nan`（REP 117） |
| `/cleaner/status_raw`、`/cleaner/calibration_raw` | `std_msgs/UInt8MultiArray` | 原始特徵值 07／08，網頁可直接用現有的解碼程式 |
| `/cleaner/heartbeat` | `std_msgs/Empty`（訂閱） | 操作者每秒至少發 4 次；停發就停車 |
| `/cleaner/command` | `cleaner_interfaces/CleanerCommand` | `prepare`、`lock_origin`、`start`（arg＝最多行數）、`resume`、`stop`、`estop`、`reset`、`set_turn90`、`set_shift`、`set_duty` 等 |

範例（WSL）：

```bash
ros2 topic pub -r 5 /cleaner/heartbeat std_msgs/msg/Empty {}        # 另開一個終端，保持執行
ros2 service call /cleaner/command cleaner_interfaces/srv/CleanerCommand "{action: prepare}"
ros2 service call /cleaner/command cleaner_interfaces/srv/CleanerCommand "{action: lock_origin}"
ros2 service call /cleaner/command cleaner_interfaces/srv/CleanerCommand "{action: start, arg: 64}"
ros2 topic echo /cleaner/status
ros2 service call /cleaner/command cleaner_interfaces/srv/CleanerCommand "{action: estop}"
```

## 使用步驟

1. **WSL 安裝（一次）**：`bash ros2/setup_wsl.sh`。已經裝好 ROS 2 Jazzy 的電腦只會建置本工作區。
2. **WSL 啟動橋接**：`source /opt/ros/jazzy/setup.bash && source ros2/install/setup.bash && ros2 launch cleaner_bridge bridge.launch.py`
3. **Windows 啟動閘道**（Python 3.12＋`pip install bleak`，打開藍牙）：
   - 實機：`python ros2\gateway\cleaner_gateway.py --key <與 UF2 配對的 ble-auto-key.bin>`
   - 模擬：先 `node ros2\sim\fake-pico.mjs --key test.bin --port 8771 --speed 10`，再 `python ros2\gateway\cleaner_gateway.py --key test.bin --fake 127.0.0.1:8771`
4. 如果 Windows 連不到 WSL 的 8770 或 9090：橋接加 `listen_host:=0.0.0.0` 參數，或在 `%UserProfile%\.wslconfig` 設定 `[wsl2] networkingMode=mirrored`。

## 不用 ROS 的端對端測試

```powershell
python ros2\test\test_bridge_e2e.py --node <node.exe 路徑>
```

模擬 Pico（沿用網頁的 Z 字模擬，含挑戰碼與 HMAC 驗證）、閘道、橋接核心三者真的透過 TCP 串起來，由測試扮演 ROS 操作者。2026-12-24 結果 **18/18 通過**：協定簽章與防重放、無操作者拒絕開始、中央／貼邊／角落三種起點完整 Z 字、急停鎖定與解除、操作者心跳中斷停車、ROS 端斷線停車、藍牙斷線停車且不自動繼續、參數驗證、全程沒有簽章被拒。

## 已知問題與對策

- WSL 校時往回跳時，預設 ROS 計時器可能延遲。測試端曾量到兩次心跳相隔 1.568 秒，觸發保護停車。`ros_sim_check.py` 的模擬操作者改用 `STEADY_TIME` 每 0.2 秒發布一次。橋接端的 0.6 秒期限不變，閘道仍不得自送心跳。以 `run_ros_sim.ps1 -Rosbridge` 同時驗證完整路徑、心跳消失時的停車與無操作者時拒絕啟動。

- WSL 在 Windows 端的 localhost 轉送會在 WSL 內程式還沒監聽時就先接受連線，造成「假連線」。閘道與橋接之間因此有 `welcome` 交握，閘道 2 秒內沒收到就重連。
- rosbridge 會把 `uint8[]`（`/cleaner/status_raw`）轉成 base64 字串，網頁端要先解碼。
- 橋接每秒至少發布一次 `/cleaner/status`，沒有閘道時 `link_state` 為 `no_gateway`。

## 驗證進度

[黑板轉向測試與影片時間點](../docs/turn-review.md) 記錄了未完成換行的現象。影片分析與下列隔離測距是兩次不同的測試。

- [x] ROS 2 Jazzy 已裝在 WSL Ubuntu-24.04（`/root/cleaner_ros2`），`colcon build` 通過。`powershell -ExecutionPolicy Bypass -File ros2\test\run_ros_sim.ps1 -Rosbridge`：ROS 2 檢查 14/14、rosbridge 檢查 9/9（2026-12-24，連跑多次穩定）。
- [x] [網頁走 rosbridge](https://github.com/raieive/-hmi/blob/ros2-bridge/docs/ROS2.md)。已驗證原始狀態、校正解碼、服務回覆與操作者心跳。閘道連線時勿再使用網頁直連藍牙。
- [x] 對照 `auto_ble.cpp` 修正模擬器的挑戰碼時序。執行 `python ros2/test/test_fake_challenge.py -v` 驗證，Node 24 須在 PATH。
- [ ] [實機隔離測距](../docs/ros2-isolated-tof.md) 已確認 BLE 連線、準備和停止回覆。後方 5 筆均為 65535，四向有限距離尚未通過。只能在操作者在場且馬達及水泵已斷電時執行。
- [ ] `cleaner_protocol.py` 與網頁 `auto-ble-client.ts` 是同一協定的兩份實作，改協定時兩邊都要改。

## 檔案

| 路徑 | 內容 |
|---|---|
| `gateway/cleaner_protocol.py` | 協定：簽章、狀態與校正封包解碼（與 `auto-ble-client.ts` 逐欄位對應） |
| `gateway/cleaner_gateway.py` | Windows 閘道（BLE 或模擬） |
| `src/cleaner_interfaces/` | `CleanerStatus.msg`、`CleanerCommand.srv` |
| `src/cleaner_bridge/cleaner_bridge/core.py` | 橋接核心（不依賴 ROS，可單獨測試） |
| `src/cleaner_bridge/cleaner_bridge/node.py` | ROS 2 節點外殼 |
| `src/cleaner_bridge/launch/bridge.launch.py` | 啟動橋接與 rosbridge |
| `sim/fake-pico.mjs` | 模擬 Pico（使用網頁庫 `app/pico/demo-link.ts`） |
| `test/test_bridge_e2e.py` | 端對端測試 |
| `test/check_isolated_tof.py` | 單次測距與停止，不接收上游指令 |
| `test/test_fake_challenge.py` | 模擬挑戰碼與測距流程回歸測試 |
| `setup_wsl.sh` | WSL 安裝與建置腳本 |
