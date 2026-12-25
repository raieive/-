# Z 字韌體驗證

以 04a2ee7 為基準。韌體與 TypeScript 保留原有的 Z 字階段、到邊條件（2026-12-25 由 120 mm 改為 180 mm）及 BLE 指令編號。

## 修正

- 準備時清除上次的 prepared，避免本次初始化失敗仍顯示已準備。
- 恢復前方 ToF 前必須收到停止寫入確認，並確認沒有急停。恢復成功後維持停止，先讓主迴圈處理排隊的 BLE 事件，下個週期再檢查實際心跳與聯鎖。移除僅靠連線狀態自行延長心跳的行為。
- 校正移動時發生 BLE 斷線也走停止流程。沒有改變手動啟動要求。
- 第一輪在 SDK 的 BTstack sm.c 遇到未使用函式警告。第三方 SDK 原始碼現使用其預設旗標，專案的 auto_main.cpp、BLE main.cpp 及 auto_ble.cpp 使用 -Wall -Wextra -Werror。SDK 本身未修改，該上游函式仍存在。兩個最終建置均沒有輸出警告。

```mermaid
flowchart TD
  A[40 ms 控制週期] --> B{前方距離有效}
  B -->|是| C[檢查聯鎖並執行 Z 字任務]
  B -->|否| D[停泵及馬達送零]
  D --> E{寫入確認且未急停}
  E -->|否| F[結束任務]
  E -->|是| G[重設前方測距]
  G -->|失敗或超出次數| F
  G -->|成功| H[保持零輸出並處理藍牙事件]
  H --> A
```

主機測試以模擬輸入驗證狀態機，不驗證實體 I²C 或 BLE。沒有增加 ROS 2 Topic 或 BLE API。實機仍需隔離動力驗證上電、停止、失聯、ToF 失效及急停。先前異常轉動的硬體原因未確認。禁止將含本機簽章金鑰的 UF2、金鑰檔及建置目錄放到公開儲存庫。

## 重現

單頁 tof-test.html 改用配對檔選擇器。先前讀取狀態時會把「開啟」按鈕持續停用，現依連線、裝置忙碌、任務與急停狀態判斷。在有 Chrome 和 Node.js 24 的電腦，於本庫執行 `npm install --no-save --package-lock=false playwright`、`node test/tof_page.cjs`。可設定 CHROME_PATH。虛擬 GATT 已通過檔案長度、心跳、測距、聯鎖及停止測試，全程不讀取團隊配對檔。

從本庫根目錄執行。下例假設網頁庫放在相鄰的 zigzag-console 目錄，使用 Node.js 24。建置工具安裝方式見 [README](../README.md)。

```bash
bash test/run_host.sh /tmp/zz-trace.txt
node ../zigzag-console/test/replay.mjs < /tmp/zz-trace.txt
bash test/timed_cleaning_task/build_wsl.sh
```

離線測試也涵蓋四向 ToF 定址、單顆及四顆初始化、讀值、逾時、失敗清理、馬達封包、急停及三組馬達設定的台架鎖定。

已通過板面中央、車頭貼邊、角落缺少後方和兩側讀值、側面貼邊、沒有側面讀值五組模擬。另測試噴水週期、門檻、行數上限、受阻、繼續條件及資料失效。14,216 個逐週期動作和網頁狀態機一致。Z 字及非定時 BLE 模式均已交叉編譯，只輸出 Z 字版供本機留存。
