# VL53L0X 驅動來源

VL53L0X.h、VL53L0X.cpp 與 LICENSE.txt 來自 [Pololu VL53L0X 1.3.1](https://github.com/pololu/vl53l0x-arduino/tree/1.3.1)。原始著作權與使用條款見同目錄 LICENSE.txt。

此專案的移植將 Arduino Wire 與 millis 改為 RangeBus 的暫存器讀寫及毫秒時鐘。建構時傳入已分配的七位元位址。一次匯流排錯誤會保留失敗狀態，使後續操作停止，等待迴圈亦可因失去授權或超過單顆處理期限結束。

初始化沿用原驅動的裝置設定、參考 SPAD 資訊讀取、調校暫存器、VHV 及相位參考校正。群組流程依現有對應腳位先完成改址，初始化四顆後才逐顆啟動連續量測。
