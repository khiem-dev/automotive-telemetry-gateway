#ifndef HAL_BLE_ADV_H
#define HAL_BLE_ADV_H

#include <stdbool.h>
#include <stdint.h>

// Initializes ESP32-S3 BLE in non-connectable undirected advertising mode (ADV_NONCONN_IND).
// Device name should be <= 11 chars so Name + Flags + 10B Manufacturer Data fit inside 31 bytes.
bool hal_ble_adv_init(const char *device_name);

// Updates the 10-byte Manufacturer Specific Data payload (Company ID 0xFFFF) and restarts ADV.
// Payload layout (Little-Endian, inspectable in nRF Connect):
//   [0..1] 0xFFFF (Test Company ID)
//   [2..3] uint16_t rpm
//   [4..5] int16_t  coolant_c_x10
//   [6..7] uint16_t dtc_bitmask
//   [8]    uint8_t  sample_rate
//   [9]    uint8_t  fault_btn (0/1)
void hal_ble_adv_update(uint16_t rpm, int16_t coolant_c_x10, uint16_t dtc_bitmask,
                        uint8_t sample_rate, bool fault_btn);

#endif  // HAL_BLE_ADV_H
