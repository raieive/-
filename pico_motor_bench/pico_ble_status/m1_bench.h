#pragma once

#include "btstack.h"

void ble_m1_init();
void ble_m1_radio_ready();
void ble_m1_service();
void ble_m1_disconnected(hci_con_handle_t connection);
uint16_t ble_m1_read(hci_con_handle_t connection, uint16_t handle, uint16_t offset,
                     uint8_t* buffer, uint16_t size);
int ble_m1_write(hci_con_handle_t connection, uint16_t handle, uint16_t transaction,
                 uint16_t offset, uint8_t* buffer, uint16_t size);
