#include <Arduino.h>

#include "board_pins.h"
#include "hal_mpu6050.h"
#include "protocol.h"

static constexpr uint32_t SERIAL_BAUD_RATE    = 115200U;
static constexpr uint32_t SAMPLE_PERIOD_MS    = 20U;     // 50 Hz sampling per spec (F01)
static constexpr uint32_t LOG_EVERY_N_SAMPLES = 10U;     // Print at 5 Hz so Serial Monitor stays readable

static TickType_t g_last_wake_tick = 0;
static uint32_t   g_sample_count   = 0;

void setup() {
    Serial.begin(SERIAL_BAUD_RATE);
    delay(500);  // Give USB-to-UART adapter time to attach before printing boot logs

    Serial.println("\n=== ESP1 ECU | Milestone 1.2: MPU6050 I2C HAL Test ===");

    if (!hal_mpu6050_init(PIN_I2C_SDA, PIN_I2C_SCL)) {
        Serial.println("[ERR] MPU6050 init failed! Check SDA=GPIO8, SCL=GPIO9, 3V3, GND.");
    } else {
        uint8_t who_am_i = 0;
        if (hal_mpu6050_read_who_am_i(&who_am_i)) {
            Serial.printf("[OK] MPU6050 ready (WHO_AM_I = 0x%02X)\n", who_am_i);
        } else {
            Serial.println("[WARN] MPU6050 woke up, but WHO_AM_I read failed.");
        }
    }

    g_last_wake_tick = xTaskGetTickCount();
}

void loop() {
    // vTaskDelayUntil keeps an exact 20 ms period regardless of how long I2C read takes.
    vTaskDelayUntil(&g_last_wake_tick, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));

    mpu6050_accel_mg_t accel = {};
    bool ok = hal_mpu6050_read_accel_mg(&accel);
    g_sample_count++;

    if ((g_sample_count % LOG_EVERY_N_SAMPLES) == 0U) {
        if (ok) {
            Serial.printf("[MPU6050] #%lu | Ax=%5d mg | Ay=%5d mg | Az=%5d mg\n",
                          static_cast<unsigned long>(g_sample_count),
                          accel.x_mg, accel.y_mg, accel.z_mg);
        } else {
            Serial.println("[ERR] MPU6050 read failed (I2C timeout or NACK)");
        }
    }
}
