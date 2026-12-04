#include <Arduino.h>
#include <string.h>

#include "board_pins.h"
#include "hal_adc_sensors.h"
#include "hal_button.h"
#include "hal_mpu6050.h"
#include "hal_spi_slave.h"
#include "protocol.h"

static constexpr uint32_t SERIAL_BAUD_RATE      = 115200U;
static constexpr uint8_t  SAMPLE_RATE_HZ        = 50U;
static constexpr uint32_t SAMPLE_PERIOD_MS      = 1000U / SAMPLE_RATE_HZ;  // 20 ms (50 Hz)
static constexpr uint32_t LOG_EVERY_N_SAMPLES   = 10U;                     // Print at 5 Hz
static constexpr int16_t  FAULT_INJECT_TEMP_X10 = 1250;                    // 125.0 C (> 105.0 C P0118)

static QueueHandle_t    xFrameQueue    = nullptr;
static bool             g_mpu_ready    = false;
static bool             g_spi_ready    = false;
static volatile uint32_t g_spi_tx_cnt  = 0U;

// ==================== TASK 1: SENSOR SAMPLING (50 Hz, Core 1) ====
static void vSensorTask(void *pvParameters) {
    (void)pvParameters;
    TickType_t last_wake_tick = xTaskGetTickCount();
    uint16_t   seq_num        = 0U;

    for (;;) {
        // Exact 20 ms period (50 Hz) without cumulative drift
        vTaskDelayUntil(&last_wake_tick, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));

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

        auto_frame_t frame;
        memset(&frame, 0, sizeof(frame));
        frame.msg_type      = MSG_TELEMETRY;
        frame.seq_num       = seq_num++;
        frame.timestamp_ms  = now_ms;
        frame.rpm           = analog.rpm;
        frame.coolant_c_x10 = fault_pressed ? FAULT_INJECT_TEMP_X10 : analog.coolant_c_x10;
        frame.accel_x_mg    = mpu_ok ? accel.x_mg : 0;
        frame.accel_y_mg    = mpu_ok ? accel.y_mg : 0;
        frame.accel_z_mg    = mpu_ok ? accel.z_mg : 0;
        frame.dtc_bitmask   = 0U;
        frame.sample_rate   = SAMPLE_RATE_HZ;
        auto_frame_finalize(&frame);

        // Length-1 queue with overwrite ensures SPI always sends the freshest telemetry
        // and SensorTask never stalls if ESP2 is temporarily disconnected.
        xQueueOverwrite(xFrameQueue, &frame);

        if ((frame.seq_num % LOG_EVERY_N_SAMPLES) == 0U) {
            Serial.printf(
                "[ESP1 50Hz] #%05u | RPM=%4u | Temp=%5.1fC | Acc=(%5d,%5d,%5d)mg [%s] | BTN=%s | SPI_TX=%lu\n",
                frame.seq_num,
                frame.rpm,
                frame.coolant_c_x10 / 10.0f,
                frame.accel_x_mg,
                frame.accel_y_mg,
                frame.accel_z_mg,
                mpu_ok ? "OK" : "ERR",
                fault_pressed ? "PRESSED" : "IDLE",
                static_cast<unsigned long>(g_spi_tx_cnt));
        }
    }
}

// ==================== TASK 2: SPI SLAVE DMA + DRDY (Core 0) ======
static void vSpiSlaveTask(void *pvParameters) {
    (void)pvParameters;
    auto_frame_t tx_frame;
    auto_frame_t rx_frame;

    for (;;) {
        if (xQueueReceive(xFrameQueue, &tx_frame, portMAX_DELAY) == pdTRUE) {
            if (hal_spi_slave_exchange(&tx_frame, &rx_frame)) {
                g_spi_tx_cnt++;
                // rx_frame holds any 32-byte command clocked in from ESP2 MOSI (handled in T3.2)
            }
        }
    }
}

void setup() {
    Serial.begin(SERIAL_BAUD_RATE);
    delay(500);  // Give CH343P USB-to-UART adapter time to attach

    Serial.println("\n=== ESP1 ECU | T1.3 + T2.1: 50Hz Sensors + SPI Slave DMA ===");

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

    xFrameQueue = xQueueCreate(1, sizeof(auto_frame_t));

    xTaskCreatePinnedToCore(vSensorTask, "SensorTask", 4096, nullptr, 3, nullptr, 1);
    if (g_spi_ready) {
        xTaskCreatePinnedToCore(vSpiSlaveTask, "SpiSlaveTask", 4096, nullptr, 3, nullptr, 0);
    }
}

void loop() {
    vTaskDelay(portMAX_DELAY);
}
