#include <array>
#include <cstdint>
#include <cstring>
#include "btstack.h"
#include "pico/cyw43_arch.h"
#include "pico/stdlib.h"
#include "pico/unique_id.h"
#ifdef CLEANER_BLE_M1_BENCH
#include "m1_bench.h"
#include "m1_profile.h"
#elif defined(CLEANER_BLE_AUTO)
#include "auto_ble.h"
#include "auto_profile.h"
#ifdef CLEANER_WIFI
#include "auto_wifi.h"
#endif
#else
#include "status.h"
#endif

namespace {
pico_unique_board_id_t board_id;
#ifdef CLEANER_WIFI
char wifi_name[8] = "P000000";  // 與藍牙廣播名稱相同，供 Wi-Fi 尋找回覆使用。
#endif
btstack_packet_callback_registration_t events;

// 服務 UUID 以 little-endian 廣播。名稱的後六碼取自同一個 Pico 識別碼。
uint8_t advertising[] = {
    2, 0x01, 0x06,
#ifdef CLEANER_BLE_AUTO
    17, 0x07, 0xa0, 0xea,
#else
    17, 0x07, 0x00, 0xea,
#endif
    0x4d, 0xe5, 0x52, 0x0e, 0xf3, 0xb3,
    0x6b, 0x47, 0xb8, 0x5e, 0x90, 0xef, 0x1c, 0x37,
    8, 0x09, 'P', '0', '0', '0', '0', '0', '0',
};

uint16_t read_status(hci_con_handle_t connection, uint16_t handle, uint16_t offset,
                     uint8_t* buffer, uint16_t buffer_size) {
  if (handle != ATT_CHARACTERISTIC_371CEF90_5EB8_476B_B3F3_0E52E54DEA01_01_VALUE_HANDLE) {
#ifdef CLEANER_BLE_M1_BENCH
    return ble_m1_read(connection, handle, offset, buffer, buffer_size);
#elif defined(CLEANER_BLE_AUTO)
    return auto_ble_read(connection, handle, offset, buffer, buffer_size);
#else
    static_cast<void>(connection);
    return 0;
#endif
  }
  static_assert(PICO_UNIQUE_BOARD_ID_SIZE_BYTES == 8);
  std::array<uint8_t, 17> frame{1};
  std::memcpy(frame.data() + 1, board_id.id, sizeof(board_id.id));
  const uint64_t uptime = time_us_64() / 1000;
  for (unsigned i = 0; i < sizeof(uptime); ++i) {
    frame[9 + i] = static_cast<uint8_t>(uptime >> (i * 8));
  }
  return att_read_callback_handle_blob(frame.data(), frame.size(), offset, buffer, buffer_size);
}

void handle_event(uint8_t packet_type, uint16_t, uint8_t* packet, uint16_t) {
  if (packet_type != HCI_EVENT_PACKET) return;
  switch (hci_event_packet_get_type(packet)) {
    case BTSTACK_EVENT_STATE:
      if (btstack_event_state_get_state(packet) == HCI_STATE_WORKING) {
#ifdef CLEANER_BLE_M1_BENCH
        ble_m1_radio_ready();
#endif
        gap_advertisements_enable(1);
      }
      break;
    case HCI_EVENT_DISCONNECTION_COMPLETE:
#ifdef CLEANER_BLE_M1_BENCH
      ble_m1_disconnected(hci_event_disconnection_complete_get_connection_handle(packet));
#elif defined(CLEANER_BLE_AUTO)
      auto_ble_disconnected(hci_event_disconnection_complete_get_connection_handle(packet));
#endif
      gap_advertisements_enable(1);
      break;
    default:
      break;
  }
}
}  // namespace

bool init_ble_status() {
  pico_get_unique_board_id(&board_id);
  char serial[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
  pico_get_unique_board_id_string(serial, sizeof(serial));
  std::memcpy(advertising + sizeof(advertising) - 6, serial + sizeof(serial) - 7, 6);
#ifdef CLEANER_BLE_M1_BENCH
  ble_m1_init();
#endif
  if (cyw43_arch_init() != 0) return false;

  l2cap_init();
  sm_init();
#ifdef CLEANER_BLE_M1_BENCH
  att_server_init(profile_data, read_status, ble_m1_write);
#elif defined(CLEANER_BLE_AUTO)
  att_server_init(profile_data, read_status, auto_ble_write);
#else
  att_server_init(profile_data, read_status, nullptr);
#endif
  bd_addr_t any{};
  gap_advertisements_set_params(0x0060, 0x0090, 0, 0, any, 0x07, 0);
  gap_advertisements_set_data(sizeof(advertising), advertising);
  events.callback = handle_event;
  hci_add_event_handler(&events);
  hci_power_control(HCI_POWER_ON);
#ifdef CLEANER_WIFI
  std::memcpy(wifi_name, advertising + sizeof(advertising) - 7, 7);
  auto_wifi_init(wifi_name);
#endif
  return true;
}

#ifdef CLEANER_BLE_STATUS_EMBEDDED
void poll_ble_status() {
  cyw43_arch_poll();
#ifdef CLEANER_WIFI
  auto_wifi_service();
#endif
}
#else
int main() {
  if (!init_ble_status()) return 1;
#ifdef CLEANER_BLE_M1_BENCH
  // 藍牙與馬達狀態共用單一執行緒。每次輪詢前後都檢查停止條件。
  for (;;) {
    ble_m1_service();
    cyw43_arch_poll();
    ble_m1_service();
    sleep_ms(1);
  }
#else
  btstack_run_loop_execute();
#endif
}
#endif
