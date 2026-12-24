# Windows 閘道隔離測距

實體急停 GP14 尚未修復，曾出現上電持續轉動。**只限人員在場、馬達和水泵已實體斷電、可獨立切斷電源的狀態。** 不上黑板，不帶載，不燒錄，測試結束後保持隔離。

## 單次流程

```text
check_isolated_tof.py → Gateway → BlePico → Windows BLE → Pico W
                               ↘ TcpPico → 本機 fake-pico（模擬）

確認唯一服務 → 讀狀態 → prepare → 前後左右各取 5 筆 → stop → 讀停止狀態 → 斷線
```

沿用閘道的 `read_status()` 與 `execute(action, 1)`。這項檢查直接呼叫 Windows 閘道，不啟動 TCP 上游，不連 ROS Topic 或 Service，不送心跳。完整 ROS 路徑另用 [ROS 模擬測試](../ros2/README.md) 驗證。

- 只連接唯一廣播自動控制服務的 Pico。若為 0 台，請確認供電、確認其他網頁與手機已斷開直連。若有多台，不會自行選取。
- 忙碌、行駛中、急停或不支援四向狀態的裝置略過準備。即使讀取失敗也會嘗試送停止，最後斷線。
- 讀值依序為前、後、左、右，單位為 mm。最後一筆需為準備完成、遮罩 15，且四向均有有限距離。0 為無資料，65535 為超出量程。
- 需收到獨立的停止指令回覆，並確認 `stop_ack=True`、`active=False`、`busy=False`。這只代表控制器狀態，無法證明機械停車或實體急停正常。若失敗，不要恢復動力。

## 驗證方法

在韌體庫根目錄，使用可執行 Node 24 的 PowerShell。

```powershell
python ros2/test/test_fake_challenge.py -v
```

測試自動建立隨機配對檔、在本機臨時連接埠啟動模擬 Pico，結束後清理。6 項測試已通過，涵蓋讀取更新、單次使用、1.5 秒期限、斷線失效、只測距及停止、讀取失敗後嘗試停止。未驗收實機四向讀值。

同次回歸通過閘道端對端 18／18、ROS 2 14／14、rosbridge 9／9，以及 Chrome 至模擬 Pico 的監看、測距、啟停和重連測試。實機檢查結果為 `Matching Pico W devices: 0`，因此未建立連線或送出指令。

確認上述實體條件後，在裝有 bleak 的 Windows Python 環境中執行下列指令。配對檔必須是該板對應的本機交接檔，勿提交或複製到網頁庫。關閉其他閘道與直連藍牙頁面。

```powershell
python ros2/test/check_isolated_tof.py --isolated --key "<本機交接資料夾>\private\ble-auto-key.bin"
```

單獨測試模擬器時，將 `--isolated` 改成 `--fake 8771` 並指定與該模擬器相同的隨機測試檔。兩種模式互斥。
