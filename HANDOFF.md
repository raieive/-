# 交接：水洗黑板清潔機器人（Pico W，ToF＋時間 Z 字模式）

> 續作更新：已在完整專案完成兩種 BLE 交叉編譯、主機測試及網頁逐週期比對，並修正測距恢復與斷線處理。以下為原交接紀錄，最新結果請見 [Z 字韌體驗證](docs/Z字韌體驗證.md)。尚未燒錄。

最後更新：2026-12-21。本文件寫給接手的程式代理（Codex）。先讀完「限制」再動手。

## 專案概要

- 機器人：Raspberry Pi Pico W（RP2040，Pico SDK 2.3.0）。機身 21 × 21 cm 方形，左右履帶差速驅動，原地轉向。
  - 馬達：M1 是左履帶，M3 是右履帶，兩路的 PWM 都是負值代表前進。
  - 感測器：四顆 VL53L0X ToF，前方 GP13、後方 GP10、左側 GP11、右側 GP12，接在 I²C0。
  - 安全與輸出：GP14 急停，另有一顆水泵。
- 控制方式：網頁用 Web Bluetooth 連 Pico。每個指令都用 HMAC-SHA256 簽章，Pico 會在狀態封包中回覆指令是否被接受。
- 目前採用的模式：`CLEANER_TIMED_MODE`。不使用編碼器與 IMU，轉 90° 與換行前進都靠實測時間控制，到邊靠前方 ToF 判斷（前方 ≤ 250 mm）。
- 原始進度紀錄：`整合問題與修正_2026-12-16.md`，最後一節是 12-21 的改動。

## 倉庫

| 倉庫 | 本機路徑 | 分支 | 內容 |
| --- | --- | --- | --- |
| https://github.com/raieive/- | `pico_ble_tof_timed_20261216/` | `main` | 韌體 `pico_motor_bench/pico_motor_bench/`、`tof-test.html`、本文件、進度紀錄 |
| https://github.com/raieive/-hmi | `pico_ble_tof_timed_20261216/web-hmi (2)/web-hmi/` | `zigzag-console` | 新版網頁控制台。`main` 分支是改版前的舊版 |

韌體倉庫的 `.gitignore` 排除了 `web-hmi (2)/` 與 `*.uf2`。

## 限制（重要）

1. **韌體在這個倉庫裡無法建置。** `CMakeLists.txt` 引用了三個不在倉庫裡的目錄：`../pico_ble_status/`（含 `auto_ble.cpp`）、`../common/`（`sensor_monitor.h`、`battery_monitor.h`）、`../vendor/vl53l0x-1.3.1/`。這三個目錄在使用者 WSL 的完整專案裡。建置需要 pico-sdk 和 arm-none-eabi-gcc。
2. **BLE 指令編號不能新增。** 指令解析在 `auto_ble.cpp`，它不在倉庫裡，所以 Z 字模式沿用了現有編號（見下文「BLE 協定」）。
3. **C++ 主機端單元測試 `test/timed_cleaning_task/host_tests.cpp` 不在倉庫裡。** 它測的是舊的「右轉、左轉 180°」流程，現在的 `step()` 與 `start()` 簽名已經改變，一定會編譯失敗，需要依新流程重寫或刪除。
4. **網頁需要 Node.js 24 才能建置。** Node 23.11 在 Vinext 的 RSC 建置階段會當掉。使用者電腦上用 `fnm exec --using 24 ...` 執行。
5. **BLE 金鑰在 `web-hmi/.wrangler/pico-startup/ble-auto-key.bin`，不可提交。** `.wrangler/` 已被忽略。
6. 先前的工作環境（Windows，沒有 Node、C++ 編譯器或 WSL）**完全沒有編譯或執行過以下任何程式碼**。所有改動都只經過人工檢查。

## 已完成（未驗證）

### 韌體 `pico_motor_bench/pico_motor_bench/`

- `timed_cleaning_task.h`：Z 字狀態機。
  - **到邊**：直行清洗，前方 ≤ 250 mm 時為一行結束。停 1 秒後轉 90°，再停 1 秒重測（`pause_ms`，2026-12-27 起每個動作之間都停 1 秒，方便現場觀察）：淨空就換行前進 `shift_ms`（途中前方 ≤ 250 mm 會提早結束），再同方向轉 90°，然後往回清；下一行到邊時改向另一側轉。
  - **第一次到邊時方向未定**：左右 ToF 都有讀值時，轉向空間較大的一側。沒有讀值時先右轉，擋住就掉頭 180°；兩側都擋住則進入 `blocked`。
  - **一側清到邊**（第一次轉彎後前方仍 ≤ 250 mm）：掉頭 180°，接著 `transit` 沿邊直行回程（不噴水），到另一端後轉入行開始第二趟。第二趟**不計算行數**，一路清到邊緣後 `complete`。
  - **出發時前方 ≤ 250 mm**（車頭貼邊）：先原地轉向找淨空方向（`Purpose::start_search`）。後方淨空就掉頭；否則轉向左右較大的一側；都沒有讀值就同向試轉 90°，最多轉 3 次，仍擋住則 `blocked`。
  - **噴水**（2026-12-30）：馬達確定在動（本週期 PWM 寫入成功）才噴，直行、轉向、換行、回程都算；每段移動一開始就噴，開 2 秒、關 2 秒循環，停頓或停車時關泵。另有**噴水總開關** op 21 `set_spray`（0/1，運轉中也接受，開機預設關）。校正特徵 08 的旗標 bit4 = 總開關、bit5 = GP17 此刻輸出（行駛中也更新）。
- `ble_cleaning_task.h`：`BleCleaningPhase` 在最後追加 9～15：`shift`、`second_right`、`second_left`、`check_second`、`around`、`check_around`、`transit`。原有編號不變。
- `auto_main.cpp`（`CLEANER_TIMED_MODE` 分支）：
  - `prepare_timed()`：先嘗試四顆 ToF 一起啟用。後、左、右任一顆失敗就排除後重試，最多 4 次；前方失敗才算準備失敗。成功啟用的顆數記在 `timed_tof_mask`。
  - `sample_sensors()`：讀前方，以及 `timed_tof_mask` 中啟用的其他方向。`recover_front_tof()` 會把 mask 重設為只有前方。
  - `report_bluetooth()`：時間模式回報每顆啟用 ToF 在 250 ms 內的讀值。超出量程回報 `0xFFFF`，沒有讀值回報 0。
  - `start_timed()`：前方有讀值即可起步（貼邊也可以），四向距離傳給 `ble_task.start(...)`。
  - `run_cycle_timed()`：把左右距離傳給 `step()`。
  - 預設值：轉 90° 1000 ms、換行 1000 ms、出力 100%。
- 尚未完成的韌體事項見下文「待辦」。

### 網頁 `web-hmi`（分支 `zigzag-console`）

- 首頁 `app/page.tsx` 改為 `app/pico/zigzag-console.tsx`。
  - **控制區**：安全列（停止、急停、繼續、解除急停）、任務步驟與「還不能開始」原因、出發貼邊提示 `startHints()`、事件紀錄。
  - **顯示**：黑板地圖 `board-map.tsx`、前方 ToF 走勢 `front-trace.tsx`。
  - **設定**：行駛設定與黑板、機身尺寸 `drive-settings.tsx`，用 `settings-store.ts` 存在 localStorage。
- `use-cleaner-ble.ts`：BLE 連線、160 ms 輪詢、只在本頁開始的任務送心跳、指令確認、自動重連（只恢復監看，不自動行駛）、背景分頁斷線。
- `timed-logic.ts`：純邏輯，不依賴 React。內容有設定與指令參數換算、啟動條件、四向 ToF 定位 `estimatePosition()`，以及位置與清潔覆蓋紀錄 `BoardTracker`。
- `zigzag-task.ts`：韌體 `timed_cleaning_task.h` 的 TypeScript 鏡像，**兩邊行為必須保持一致**。`demo-link.ts` 用它模擬 Pico，對應首頁的「模擬模式」按鈕。
- `auto-ble-client.ts`：新增階段 9～15 的解碼、`zigzag`／`shiftMs` 解碼，連線拆成 `requestCleaner`、`importControlKey`、`openSession`。
- 新增測試：`tests/timed-logic.test.mjs`、`tests/zigzag-task.test.mjs`（虛擬黑板跑完整 Z 字），以及 `tests/auto-ble-client.test.mjs` 末段的 Z 字封包測試。`tests/rendered-html.test.mjs` 的首頁測試已改寫。
- 舊元件 `auto-ble-controls.tsx`、`timed-settings.tsx`、`calibration-panel.tsx` 已不再使用。`auto-ble-controls.tsx` 只補了新階段的標籤，讓型別檢查能通過。

### 獨立測試頁 `tof-test.html`（韌體倉庫根目錄）

- 單一 HTML 檔，用 Chrome 直接開啟，不需要 Node。連線後送「準備」（op 1），顯示四向 ToF 距離。不會驅動馬達。
- 尚未用實機測過。另外不確定從 `file://` 開啟時 Web Bluetooth 能不能使用；若不行，改用 localhost 靜態伺服器提供這個檔案。

## BLE 協定（Z 字模式）

- 服務 `371cef90-5eb8-476b-b3f3-0e52e54deaa0`。特徵 05 是挑戰碼（16 位元組）、06 是指令、07 是狀態、08 是校正封包。
- **指令格式**（18 位元組）：`[op, arg, HMAC 前 16 位元組]`。HMAC 計算範圍是 `nonce(16) || op || arg`。
- **狀態封包 v4**（21 位元組）：
  - [1] 旗標：bit0 已準備、bit1 行駛中、bit2 停止寫入已確認、bit3 急停、bit4 起點已鎖定、bit6 忙碌、bit7 已設定時間。
  - [2] 完成行數、[3] 上限、[4] 序號、[5] 是否接受、[6] 階段。
  - [7..8] 前方距離、[11..18] 四向距離、[19] ToF 啟用 mask、[20] 錯誤方向。
- **校正封包 v2**（33 位元組）：
  - [25] 模式：**2 = Z 字**，1 = 舊時間模式。
  - [26] 出力、[27] 每行上限 × 100 ms、[28..29] 轉 90° ms、[30..31] **換行 ms**、[32] 停止原因。
- **指令沿用編號**：14 設定每行上限、15 設定轉 90°、**16 設定換行時間**（原本是左轉 180°）、17 設定出力、18／19 測試右／左轉（× 20 ms）、13 測試直行（× 100 ms）。其餘指令：1 準備、2 鎖定起點、9 開始（參數是最多行數 1～64）、10 繼續、5 心跳、6 停止、7 急停、8 解除急停。

## 待辦（依優先順序）

1. **網頁建置與測試**（Node 24，於 `web-hmi`）：
   ```
   npx tsc --noEmit -p .
   npm run lint
   node --test tests/auto-ble-client.test.mjs tests/timed-logic.test.mjs tests/zigzag-task.test.mjs tests/simulation.test.mjs
   npm test        # 會先 vinext build，再跑 rendered-html 測試
   ```
   修正型別與 lint 錯誤。使用者要求：**無法修好的測試直接刪除。** `db/`、`worker/` 原本就有的 Cloudflare 型別錯誤不用處理。
2. **韌體交叉編譯**（在含 `pico_ble_status`、`common`、`vendor` 的完整專案中）：
   ```
   cmake -DPICO_SDK_PATH=$HOME/pico-sdk -DCLEANER_MOTOR_PROFILE=gm37_270_type2 \
     -DCLEANER_BLE_AUTO_KEY_FILE=<web-hmi>/.wrangler/pico-startup/ble-auto-key.bin \
     -DCLEANER_TIMED_MODE=ON <專案>/firmware/pico_motor_bench
   make pico_auto_cleaner
   ```
   要求零警告。檢查以下幾點：
   - `prepare_timed()` 的 lambda 與 `tof::assign_selected`／`start_selected` 的型別是否相符。
   - `report_bluetooth()` 在 `#ifdef` 兩個分支下都沒有未使用變數。
   - 輸出 `.uf2` 給使用者燒錄。
3. **C++ 主機測試**：`test/timed_cleaning_task/host_tests.cpp` 依新流程重寫，或依使用者要求刪除。可以參考 `web-hmi/tests/zigzag-task.test.mjs` 的五個情境：中間出發、車頭貼邊、角落無側邊 ToF、側面貼邊、無側邊 ToF。
4. **確認 `zigzag-task.ts` 與 `timed_cleaning_task.h` 一致**：任何邏輯修改兩邊都要同步改。
5. **實機驗收**（使用者操作，代理提供步驟即可）：
   - 用 `tof-test.html` 確認四向 ToF 都有讀值。
   - 在「行駛設定」實測轉 90° 與換行 21 cm 的時間，寫入 Pico。
   - 在黑板上跑一次完整 Z 字。
   - 確認貼邊出發時的行為。

## 已知風險與設計取捨

- 時間控制的轉彎與換行會受出力、電池電壓與摩擦影響，誤差會逐行累積。網頁的車頭方向是依轉彎階段推算的，假設每次剛好轉 90°。
- 第二趟不計行數，會再經過第一趟清過的區域。這是使用者的決定。
- 方形機身原地轉向時四角會多掃出約 43 mm。側面或後方離邊框小於 43 mm 時，轉向可能擦到邊框，程式無法解決。
- 後、左、右三顆 ToF 只用於定位與第一次選擇轉向，**不參與停車判斷**。停車只看前方。
- 前方 ToF 超過 250 ms 沒有新讀值時停車，並自動恢復最多 3 次，之後以 `tof_fault` 停止。
