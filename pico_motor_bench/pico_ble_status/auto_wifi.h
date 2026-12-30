#pragma once
// Wi-Fi 控制通道（2026-12-30）：Pico W 以 station 模式加入現場網路（例如手機熱點），
// 在 TCP 8771 提供與藍牙相同的讀寫（挑戰碼、狀態、校正、控制），並在 UDP 8772 回應尋找。
// 驗證完全沿用 auto_ble.cpp：每條 TCP 連線用一個不會和藍牙衝突的連線代號，
// 同時間只有一個控制端（藍牙或 Wi-Fi）能下指令；連線中斷時與藍牙斷線一樣停車（link_lost）。

void auto_wifi_init(const char* name);
void auto_wifi_service();
