#include <Arduino.h>
#include <string.h>

#include "board_pins.h"
#include "hal_adc_sensors.h"
#include "hal_ble_adv.h"
#include "hal_button.h"
#include "hal_mpu6050.h"
#include "hal_spi_slave.h"
#include "protocol.h"

static constexpr uint32_t SERIAL_BAUD_RATE      = 115200U;
static constexpr uint8_t  DEFAULT_SAMPLE_RATE   = SAMPLE_RATE_50HZ;
static constexpr uint32_t BLE_ADV_PERIOD_MS     = 1000U;                   // 1 Hz BLE update (F03)
static constexpr uint32_t LOG_EVERY_N_SAMPLES   = 10U;                     // Print at 5 Hz (at 50 Hz)
static constexpr int16_t  FAULT_INJECT_TEMP_X10 = 1250;                    // 125.0 C (> 105.0 C P0118)
static constexpr int16_t  FAULT_INJECT_SHOCK_MG = 3000;                    // 3.0 g (> 2.5 g C0035)
static constexpr char     BLE_DEVICE_NAME[]     = "AUTO-ECU-01";

typedef struct {
    uint16_t rpm;
    int16_t  coolant_c_x10;
    uint16_t dtc_bitmask;
    uint8_t  sample_rate;
    bool     fault_btn;
} ble_snapshot_t;

static QueueHandle_t     xFrameQueue              = nullptr;
static QueueHandle_t     xBleQueue                = nullptr;
static bool              g_mpu_ready              = false;
static bool              g_spi_ready              = false;
static bool              g_ble_ready              = false;
static volatile uint32_t g_spi_tx_cnt             = 0U;
static volatile uint8_t  g_sample_rate_hz         = DEFAULT_SAMPLE_RATE;
static volatile uint16_t g_inject_crc_remaining   = 0U;
static volatile uint32_t g_inject_temp_until_ms   = 0U;
static volatile uint8_t  g_inject_shock_remaining = 0U;

static bool is_valid_sample_rate(uint8_t rate) {
    return (rate == SAMPLE_RATE_10HZ || rate == SAMPLE_RATE_20HZ || rate == SAMPLE_RATE_50HZ);
}

// ==================== TASK 1: SENSOR SAMPLING (10/20/50 Hz, Core 1) ====
static void vSensorTask(void *pvParameters) {
    (void)pvParameters;
    TickType_t last_wake_tick = xTaskGetTickCount();
    uint16_t   seq_num        = 0U;

    for (;;) {
        const uint8_t  rate_hz   = g_sample_rate_hz;
        const uint32_t period_ms = 1000U / (is_valid_sample_rate(rate_hz) ? rate_hz : DEFAULT_SAMPLE_RATE);

        // Exact periodic sampling without cumulative drift (20 ms @ 50 Hz, 50 ms @ 20 Hz, 100 ms @ 10 Hz)
        vTaskDelayUntil(&last_wake_tick, pdMS_TO_TICKS(period_ms));

        const uint32_t now_ms = millis();

        mpu6050_accel_mg_t accel = {};
        bool mpu_ok = g_mpu_ready ? hal_mpu6050_read_accel_mg(&accel) : false;

        adc_sensors_data_t analog = {};
        hal_adc_sensors_read(&analog);

        bool fault_edge    = hal_button_update(now_ms);
        bool fault_pressed = hal_button_is_pressed();
        if (fault_edge) {
            Serial.println("[BTN] Fault button pressed -> injecting over-temp (125.0 C)");
        }

        const uint32_t inject_until = g_inject_temp_until_ms;
        const bool sw_temp_fault =
            (inject_until != 0U) && (static_cast<int32_t>(inject_until - now_ms) > 0);
        if (inject_until != 0U && !sw_temp_fault) {
            g_inject_temp_until_ms = 0U;
        }

        int16_t ax_mg = mpu_ok ? accel.x_mg : 0;
        int16_t ay_mg = mpu_ok ? accel.y_mg : 0;
        int16_t az_mg = mpu_ok ? accel.z_mg : 0;
        if (g_inject_shock_remaining > 0U) {
            ax_mg = FAULT_INJECT_SHOCK_MG;
            g_inject_shock_remaining--;
        }

        auto_frame_t frame;
        memset(&frame, 0, sizeof(frame));
        frame.msg_type      = MSG_TELEMETRY;
        frame.seq_num       = seq_num++;
        frame.timestamp_ms  = now_ms;
        frame.rpm           = analog.rpm;
        frame.coolant_c_x10 = (fault_pressed || sw_temp_fault) ? FAULT_INJECT_TEMP_X10 : analog.coolant_c_x10;
        frame.accel_x_mg    = ax_mg;
        frame.accel_y_mg    = ay_mg;
        frame.accel_z_mg    = az_mg;
        frame.dtc_bitmask   = 0U;
        frame.sample_rate   = rate_hz;
        auto_frame_finalize(&frame);

        // Length-1 queue with overwrite ensures SPI always sends the freshest telemetry
        // and SensorTask never stalls if ESP2 is temporarily disconnected.
        xQueueOverwrite(xFrameQueue, &frame);

        if (xBleQueue != nullptr) {
            uint16_t ble_dtc = 0U;
            if (frame.coolant_c_x10 > 1050) {
                ble_dtc |= DTC_BIT_P0118;
            }
            if (frame.rpm > 6500U) {
                ble_dtc |= DTC_BIT_P0219;
            }
            ble_snapshot_t snap = {
                frame.rpm,
                frame.coolant_c_x10,
                ble_dtc,
                frame.sample_rate,
                fault_pressed || sw_temp_fault,
            };
            xQueueOverwrite(xBleQueue, &snap);
        }

        if ((frame.seq_num % LOG_EVERY_N_SAMPLES) == 0U) {
            Serial.printf(
                "[ESP1 %2uHz] #%05u | RPM=%4u | Temp=%5.1fC | Acc=(%5d,%5d,%5d)mg [%s] | BTN=%s | SPI_TX=%lu\n",
                rate_hz,
                frame.seq_num,
                frame.rpm,
                frame.coolant_c_x10 / 10.0f,
                frame.accel_x_mg,
                frame.accel_y_mg,
                frame.accel_z_mg,
                mpu_ok ? "OK" : "ERR",
                (fault_pressed || sw_temp_fault) ? "FAULT" : "IDLE",
                static_cast<unsigned long>(g_spi_tx_cnt));
        }
    }
}

// ==================== HANDLE FULL-DUPLEX SPI COMMANDS (T3.2/T3.3) ===
static void handle_spi_command(const auto_frame_t &cmd) {
    switch (cmd.msg_type) {
        case MSG_CMD_SETRATE:
            if (is_valid_sample_rate(cmd.sample_rate)) {
                g_sample_rate_hz = cmd.sample_rate;
                Serial.printf("[CMD] Sample rate updated -> %u Hz\n", cmd.sample_rate);
            }
            break;

        case MSG_CMD_CLEAR:
            g_inject_crc_remaining   = 0U;
            g_inject_temp_until_ms   = 0U;
            g_inject_shock_remaining = 0U;
            Serial.println("[CMD] Clear DTC received -> reset software fault injectors");
            break;

        case MSG_CMD_INJECT: {
            const uint8_t mode  = cmd.reserved[0];
            const uint8_t param = cmd.reserved[1];
            if (mode == FAULT_INJECT_CRC_FLIP) {
                g_inject_crc_remaining = (param == 0U) ? 1U : param;
                Serial.printf("[CMD] Inject 1-bit CRC flip on next %u frame(s)\n",
                              static_cast<unsigned>(g_inject_crc_remaining));
            } else if (mode == FAULT_INJECT_OVER_TEMP) {
                const uint32_t dur_s = (param == 0U) ? 3U : param;
                g_inject_temp_until_ms = millis() + (dur_s * 1000U);
                Serial.printf("[CMD] Inject over-temp (125.0 C) for %lu s\n",
                              static_cast<unsigned long>(dur_s));
            } else if (mode == FAULT_INJECT_SHOCK) {
                g_inject_shock_remaining = (param == 0U) ? 1U : param;
                Serial.printf("[CMD] Inject harsh shock (3.0 g) on next %u frame(s)\n",
                              static_cast<unsigned>(g_inject_shock_remaining));
            }
            break;
        }

        default:
            break;
    }
}

// ==================== TASK 2: SPI SLAVE DMA + DRDY (Core 0) ======
static void vSpiSlaveTask(void *pvParameters) {
    (void)pvParameters;
    auto_frame_t tx_frame;
    auto_frame_t rx_frame;

    for (;;) {
        if (xQueueReceive(xFrameQueue, &tx_frame, portMAX_DELAY) == pdTRUE) {
            // T3.3: Software CRC Fault Injection (flip 1 bit of CRC-16 before SPI DMA TX)
            if (g_inject_crc_remaining > 0U) {
                tx_frame.crc16 ^= 0x0001U;
                g_inject_crc_remaining--;
            }

            if (hal_spi_slave_exchange(&tx_frame, &rx_frame)) {
                g_spi_tx_cnt++;
                // T3.2: Validate and apply any 32-byte command clocked in from ESP2 MOSI
                if (auto_frame_validate(&rx_frame)) {
                    handle_spi_command(rx_frame);
                }
            }
        }
    }
}

// ==================== TASK 3: BLE ADVERTISING (1 Hz, Core 0) =====
static void vBleAdvTask(void *pvParameters) {
    (void)pvParameters;
    ble_snapshot_t snap = {};

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(BLE_ADV_PERIOD_MS));
        if (xQueuePeek(xBleQueue, &snap, 0) == pdTRUE) {
            hal_ble_adv_update(snap.rpm, snap.coolant_c_x10, snap.dtc_bitmask,
                               snap.sample_rate, snap.fault_btn);
        }
    }
}

void setup() {
    Serial.begin(SERIAL_BAUD_RATE);
    delay(500);  // Give CH343P USB-to-UART adapter time to attach

    Serial.println("\n=== ESP1 ECU | T1.3 + T2.1 + T2.4: 50Hz Sensors + SPI DMA + BLE 1Hz ===");

    g_mpu_ready = hal_mpu6050_init(PIN_I2C_SDA, PIN_I2C_SCL);
    if (!g_mpu_ready) {
        Serial.println("[ERR] MPU6050 init failed! Check SDA=GPIO8, SCL=GPIO9, 3V3, GND.");
    } else {
        uint8_t who_am_i = 0U;
        if (hal_mpu6050_read_who_am_i(&who_am_i)) {
            Serial.printf("[OK] MPU6050 ready (WHO_AM_I = 0x%02X)\n", who_am_i);
        }
    }

    hal_adc_sensors_init(PIN_ADC_RPM, PIN_ADC_TEMP);
    Serial.printf("[OK] ADC1 sensors ready (RPM=GPIO%u, TEMP=GPIO%u)\n", PIN_ADC_RPM, PIN_ADC_TEMP);

    hal_button_init(PIN_BTN_FAULT);
    Serial.printf("[OK] Fault button ready (BTN=GPIO%u)\n", PIN_BTN_FAULT);

    g_spi_ready = hal_spi_slave_init(PIN_SPI_SCLK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_SPI_CS, PIN_SPI_DRDY);
    if (g_spi_ready) {
        Serial.printf("[OK] SPI2 Slave DMA ready (CS=%u MOSI=%u SCLK=%u MISO=%u DRDY=%u)\n",
                      PIN_SPI_CS, PIN_SPI_MOSI, PIN_SPI_SCLK, PIN_SPI_MISO, PIN_SPI_DRDY);
    } else {
        Serial.println("[ERR] SPI2 Slave init failed!");
    }

    g_ble_ready = hal_ble_adv_init(BLE_DEVICE_NAME);
    if (g_ble_ready) {
        Serial.printf("[OK] BLE Advertising ready (name=%s, ADV_NONCONN_IND, 1 Hz)\n", BLE_DEVICE_NAME);
    } else {
        Serial.println("[ERR] BLE Advertising init failed!");
    }

    xFrameQueue = xQueueCreate(1, sizeof(auto_frame_t));
    xBleQueue   = xQueueCreate(1, sizeof(ble_snapshot_t));

    xTaskCreatePinnedToCore(vSensorTask, "SensorTask", 4096, nullptr, 3, nullptr, 1);
    if (g_spi_ready) {
        xTaskCreatePinnedToCore(vSpiSlaveTask, "SpiSlaveTask", 4096, nullptr, 3, nullptr, 0);
    }
    if (g_ble_ready) {
        xTaskCreatePinnedToCore(vBleAdvTask, "BleAdvTask", 4096, nullptr, 1, nullptr, 0);
    }
}

void loop() {
    vTaskDelay(portMAX_DELAY);
}
