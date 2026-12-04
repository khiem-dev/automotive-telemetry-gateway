#include "hal_ble_adv.h"

#include <BLEAdvertising.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <string>

static constexpr uint16_t BLE_TEST_COMPANY_ID = 0xFFFFU;
static constexpr uint16_t BLE_ADV_MIN_ITVL    = 160U;  // 160 * 0.625 ms = 100 ms
static constexpr uint16_t BLE_ADV_MAX_ITVL    = 320U;  // 320 * 0.625 ms = 200 ms

typedef struct __attribute__((packed)) {
    uint16_t company_id;
    uint16_t rpm;
    int16_t  coolant_c_x10;
    uint16_t dtc_bitmask;
    uint8_t  sample_rate;
    uint8_t  fault_btn;
} ble_mfg_payload_t;

static_assert(sizeof(ble_mfg_payload_t) == 10U, "BLE manufacturer payload must be 10 bytes");

static BLEAdvertising *g_adv         = nullptr;
static std::string     g_device_name = "AUTO-ECU-01";
static bool            g_ble_inited  = false;

bool hal_ble_adv_init(const char *device_name) {
    if (g_ble_inited) {
        return true;
    }

    if (device_name != nullptr && device_name[0] != '\0') {
        g_device_name = device_name;
    }

    BLEDevice::init(g_device_name);
    g_adv = BLEDevice::getAdvertising();
    if (g_adv == nullptr) {
        return false;
    }

    g_adv->setAdvertisementType(ADV_TYPE_NONCONN_IND);
    g_adv->setMinInterval(BLE_ADV_MIN_ITVL);
    g_adv->setMaxInterval(BLE_ADV_MAX_ITVL);

    g_ble_inited = true;
    hal_ble_adv_update(0U, 400, 0U, 50U, false);
    return true;
}

void hal_ble_adv_update(uint16_t rpm, int16_t coolant_c_x10, uint16_t dtc_bitmask,
                        uint8_t sample_rate, bool fault_btn) {
    if (!g_ble_inited || g_adv == nullptr) {
        return;
    }

    ble_mfg_payload_t payload = {};
    payload.company_id    = BLE_TEST_COMPANY_ID;
    payload.rpm           = rpm;
    payload.coolant_c_x10 = coolant_c_x10;
    payload.dtc_bitmask   = dtc_bitmask;
    payload.sample_rate   = sample_rate;
    payload.fault_btn     = fault_btn ? 1U : 0U;

    BLEAdvertisementData adv_data;
    adv_data.setFlags(ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT);
    adv_data.setName(g_device_name);
    adv_data.setManufacturerData(
        std::string(reinterpret_cast<const char *>(&payload), sizeof(payload)));

    g_adv->stop();
    g_adv->setAdvertisementData(adv_data);
    g_adv->start();
}
