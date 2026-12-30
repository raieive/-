#include "auto_wifi.h"

#include <array>
#include <cstdio>
#include <cstring>
#include <string_view>

#include "auto_ble.h"
#include "auto_profile.h"
#include "auto_wifi_credentials.h"  // 建置時由私有檔產生（wifi_ssid、wifi_password），不進版控。
#include "lwip/ip_addr.h"
#include "lwip/netif.h"
#include "lwip/pbuf.h"
#include "lwip/tcp.h"
#include "lwip/udp.h"
#include "pico/cyw43_arch.h"
#include "pico/time.h"
#include "wifi_line.h"

namespace {
constexpr uint16_t tcp_port = 8771;
constexpr uint16_t discovery_port = 8772;
constexpr uint32_t idle_ms = 3000;          // 閘道每 160 ms 讀一次狀態；3 s 沒有請求視為斷線。
constexpr uint32_t retry_ms = 3000;         // 找不到熱點或加入失敗後，隔 3 s 再掃描。
constexpr uint32_t join_timeout_ms = 20000;
constexpr std::size_t max_line = 200;

enum class State { idle, scanning, joining, up };
State state = State::idle;
uint32_t state_at = 0;
std::array<char, 33> ssid{};  // 掃描到的實際名稱（大小寫可能與設定檔不同）。
bool found = false;
const char* board_name = "P000000";

tcp_pcb* listener = nullptr;
tcp_pcb* client = nullptr;
udp_pcb* discovery = nullptr;
hci_con_handle_t handle = HCI_CON_HANDLE_INVALID;
uint16_t next_handle = 0;
std::array<char, max_line + 1> line{};
std::size_t length = 0;
bool discard = false;
bool close_requested = false;
uint32_t last_rx = 0;

uint32_t now_ms() { return to_ms_since_boot(get_absolute_time()); }

void enter(State next) {
  state = next;
  state_at = now_ms();
}

// 關閉目前的 TCP 連線，並與藍牙斷線同樣通知控制層（行駛中會以 link_lost 停車）。
void drop_client() {
  if (client) {
    tcp_arg(client, nullptr);
    tcp_recv(client, nullptr);
    tcp_err(client, nullptr);
    if (tcp_close(client) != ERR_OK) tcp_abort(client);
    client = nullptr;
  }
  if (handle != HCI_CON_HANDLE_INVALID) auto_ble_disconnected(handle);
  handle = HCI_CON_HANDLE_INVALID;
  length = 0;
  discard = close_requested = false;
}

void reply(const char* text, std::size_t size) {
  if (!client) return;
  if (tcp_write(client, text, static_cast<u16_t>(size), TCP_WRITE_FLAG_COPY) != ERR_OK) {
    close_requested = true;  // 送出緩衝滿了：連線已失去回應，交給 service() 關閉。
    return;
  }
  tcp_output(client);
}

void answer(std::string_view request) {
  std::array<char, 24> id{};
  const auto id_text = wifi_line::field(request, "id").substr(0, id.size() - 1);
  std::memcpy(id.data(), id_text.data(), id_text.size());
  if (id_text.empty()) id[0] = '0';
  std::array<char, 160> out{};
  const auto op = wifi_line::field(request, "op");
  const auto target = wifi_line::field(request, "char");
  int n = 0;
  if (op == "read") {
    uint16_t gatt = 0;
    if (target == "challenge") gatt = ATT_CHARACTERISTIC_371CEF90_5EB8_476B_B3F3_0E52E54DEA05_01_VALUE_HANDLE;
    if (target == "status") gatt = ATT_CHARACTERISTIC_371CEF90_5EB8_476B_B3F3_0E52E54DEA07_01_VALUE_HANDLE;
    if (target == "calibration") gatt = ATT_CHARACTERISTIC_371CEF90_5EB8_476B_B3F3_0E52E54DEA08_01_VALUE_HANDLE;
    if (!gatt) {
      n = std::snprintf(out.data(), out.size(), "{\"id\":%s,\"error\":\"unknown characteristic\"}\n", id.data());
    } else {
      std::array<uint8_t, 48> data{};
      const uint16_t size = auto_ble_read(handle, gatt, 0, data.data(), data.size());
      n = std::snprintf(out.data(), out.size(), "{\"id\":%s,\"hex\":\"", id.data());
      n += static_cast<int>(wifi_line::hex(data.data(), size, out.data() + n));
      n += std::snprintf(out.data() + n, out.size() - n, "\"}\n");
    }
  } else if (op == "write" && target == "control") {
    std::array<uint8_t, 18> frame{};
    const bool ok = wifi_line::unhex(wifi_line::field(request, "hex"), frame.data(), frame.size()) &&
        auto_ble_write(handle, ATT_CHARACTERISTIC_371CEF90_5EB8_476B_B3F3_0E52E54DEA06_01_VALUE_HANDLE,
                       ATT_TRANSACTION_MODE_NONE, 0, frame.data(), frame.size()) == 0;
    n = ok ? std::snprintf(out.data(), out.size(), "{\"id\":%s,\"ok\":true}\n", id.data()) :
        std::snprintf(out.data(), out.size(), "{\"id\":%s,\"error\":\"write not permitted\"}\n", id.data());
  } else {
    n = std::snprintf(out.data(), out.size(), "{\"id\":%s,\"error\":\"unknown request\"}\n", id.data());
  }
  if (n > 0) reply(out.data(), static_cast<std::size_t>(n));
}

err_t on_receive(void*, tcp_pcb* pcb, pbuf* p, err_t error) {
  if (pcb != client) {  // 舊連線的殘餘資料。
    if (p) pbuf_free(p);
    return ERR_OK;
  }
  if (!p || error != ERR_OK) {  // 對方關閉連線。
    if (p) pbuf_free(p);
    close_requested = true;
    return ERR_OK;
  }
  last_rx = now_ms();
  for (const pbuf* q = p; q; q = q->next) {
    const auto* bytes = static_cast<const char*>(q->payload);
    for (u16_t i = 0; i < q->len; ++i) {
      const char c = bytes[i];
      if (c == '\n') {
        if (!discard) answer(std::string_view(line.data(), length));
        length = 0;
        discard = false;
      } else if (!discard) {
        if (length >= max_line) discard = true;  // 過長的請求整行丟棄。
        else line[length++] = c;
      }
    }
  }
  tcp_recved(pcb, p->tot_len);
  pbuf_free(p);
  return ERR_OK;
}

void on_error(void*, err_t) {  // lwIP 已釋放連線物件，只需通知控制層。
  client = nullptr;
  drop_client();
}

err_t on_accept(void*, tcp_pcb* pcb, err_t error) {
  if (error != ERR_OK || !pcb) return ERR_VAL;
  drop_client();  // 一次只服務一個閘道；新的連線取代舊的（舊的若在行駛會先停車）。
  client = pcb;
  handle = static_cast<hci_con_handle_t>(0x1000 + (next_handle++ & 0x0fff));  // 藍牙代號 ≤ 0x0eff。
  last_rx = now_ms();
  tcp_nagle_disable(pcb);  // 指令與回覆都很短，關掉 Nagle 降低延遲。
  tcp_recv(pcb, on_receive);
  tcp_err(pcb, on_error);
  return ERR_OK;
}

// UDP 尋找：收到 "CLEANER?" 就回 "CLEANER <名稱> <TCP 埠>"，閘道據此取得 Pico 的 IP。
void on_discovery(void*, udp_pcb* pcb, pbuf* p, const ip_addr_t* from, u16_t port) {
  if (!p) return;
  constexpr char query[] = "CLEANER?";
  const bool match = p->tot_len >= sizeof(query) - 1 &&
      pbuf_memcmp(p, 0, query, sizeof(query) - 1) == 0;
  pbuf_free(p);
  if (!match) return;
  std::array<char, 40> text{};
  const int n = std::snprintf(text.data(), text.size(), "CLEANER %s %u\n", board_name, tcp_port);
  if (n <= 0) return;
  pbuf* out = pbuf_alloc(PBUF_TRANSPORT, static_cast<u16_t>(n), PBUF_RAM);
  if (!out) return;
  std::memcpy(out->payload, text.data(), static_cast<std::size_t>(n));
  udp_sendto(pcb, out, from, port);
  pbuf_free(out);
}

int on_scan(void*, const cyw43_ev_scan_result_t* result) {
  if (result && !found && result->ssid_len < ssid.size() &&
      wifi_line::same_ssid(std::string_view(reinterpret_cast<const char*>(result->ssid), result->ssid_len),
                           wifi_ssid)) {
    std::memcpy(ssid.data(), result->ssid, result->ssid_len);
    ssid[result->ssid_len] = '\0';
    found = true;
  }
  return 0;
}

void open_servers() {
  if (!listener) {
    tcp_pcb* pcb = tcp_new_ip_type(IPADDR_TYPE_V4);
    if (pcb && tcp_bind(pcb, IP_ANY_TYPE, tcp_port) == ERR_OK) {
      listener = tcp_listen_with_backlog(pcb, 1);
      if (listener) tcp_accept(listener, on_accept);
    } else if (pcb) {
      tcp_close(pcb);
    }
  }
  if (!discovery) {
    discovery = udp_new_ip_type(IPADDR_TYPE_V4);
    if (discovery && udp_bind(discovery, IP_ANY_TYPE, discovery_port) == ERR_OK) {
      udp_recv(discovery, on_discovery, nullptr);
    } else if (discovery) {
      udp_remove(discovery);
      discovery = nullptr;
    }
  }
}
}  // namespace

void auto_wifi_init(const char* name) {
  board_name = name;
  cyw43_arch_enable_sta_mode();
  cyw43_wifi_pm(&cyw43_state, CYW43_NONE_PM);  // 關閉省電，避免每筆指令多等數百毫秒。
  enter(State::idle);
  state_at -= retry_ms;  // 開機立即掃描。
}

void auto_wifi_service() {
  const uint32_t now = now_ms();
  if (client && (close_requested || now - last_rx >= idle_ms)) drop_client();
  const int link = cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA);
  switch (state) {
    case State::idle:
      if (now - state_at >= retry_ms) {
        found = false;
        cyw43_wifi_scan_options_t options{};
        if (cyw43_wifi_scan(&cyw43_state, &options, nullptr, on_scan) == 0) enter(State::scanning);
        else enter(State::idle);
      }
      break;
    case State::scanning:
      if (cyw43_wifi_scan_active(&cyw43_state)) break;
      if (!found) {
        std::printf("# wifi: hotspot not found\n");
        enter(State::idle);
      } else if (cyw43_arch_wifi_connect_async(ssid.data(), wifi_password, CYW43_AUTH_WPA2_AES_PSK) == 0) {
        enter(State::joining);
      } else {
        enter(State::idle);
      }
      break;
    case State::joining:
      if (link == CYW43_LINK_UP) {
        open_servers();
        std::printf("# wifi: joined, ip %s, tcp %u\n", ip4addr_ntoa(netif_ip4_addr(netif_default)), tcp_port);
        enter(State::up);
      } else if (link < 0 || now - state_at >= join_timeout_ms) {
        std::printf("# wifi: join failed (%d)\n", link);
        cyw43_wifi_leave(&cyw43_state, CYW43_ITF_STA);
        enter(State::idle);
      }
      break;
    case State::up:
      if (link != CYW43_LINK_UP) {  // 熱點消失或被踢出：關掉連線（行駛中會停車）再重新掃描。
        std::printf("# wifi: link lost (%d)\n", link);
        drop_client();
        cyw43_wifi_leave(&cyw43_state, CYW43_ITF_STA);
        enter(State::idle);
      }
      break;
  }
}
