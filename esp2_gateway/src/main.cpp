#include <Arduino.h>
#include <SPI.h>
#include <string.h>

#include "board_pins.h"
#include "dtc_engine.h"
#include "hal_led_mil.h"
#include "protocol.h"

// Set to 1 for human-readable Serial Monitor logs & T1.4 self-test;
// set to 0 to stream raw 32-byte binary frames to the Python PC Host (T2.3).
#define DEBUG_TEXT_MODE 0

static constexpr uint32_t UART_BAUD_RATE       = 115200U;
static constexpr uint32_t SPI_CLOCK_HZ         = 1000000U;  // 1 MHz per spec (F04)
static constexpr uint32_t DRDY_TIMEOUT_MS      = 1000U;     // U0100 timeout threshold
static constexpr UBaseType_t UART_TX_QUEUE_LEN = 16U;
static constexpr UBaseType_t SPI_CMD_QUEUE_LEN = 4U;

// Official CRC-16/CCITT-FALSE check value for ASCII "123456789" (crccalc.com)
static constexpr uint16_t CRC16_STANDARD_CHECK = 0x29B1U;

static SPIClass          spiMaster(FSPI);
static SemaphoreHandle_t xDrdySem     = nullptr;
static QueueHandle_t     xUartTxQueue = nullptr;
static QueueHandle_t     xSpiCmdQueue = nullptr;
static volatile uint32_t g_crc_err_cnt = 0U;

static void embed_gw_status(auto_frame_t *frame) {
    const uint16_t err16  = static_cast<uint16_t>(g_crc_err_cnt & 0xFFFFU);
    const uint16_t live16 = dtc_engine_get_live_bitmask();
    frame->reserved[0] = static_cast<uint8_t>(err16 & 0xFFU);
    frame->reserved[1] = static_cast<uint8_t>((err16 >> 8) & 0xFFU);
    frame->reserved[2] = static_cast<uint8_t>(live16 & 0xFFU);
    frame->reserved[3] = static_cast<uint8_t>((live16 >> 8) & 0xFFU);
}

// External interrupt triggered on rising edge of DRDY from ESP1
static void IRAM_ATTR onDrdyRising() {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xSemaphoreGiveFromISR(xDrdySem, &xHigherPriorityTaskWoken);
    if (xHigherPriorityTaskWoken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

// ==================== T1.4: BOOT SELF-TEST =======================
// Verifies CRC-16/CCITT-FALSE test vector, 32-byte frame validation, and MIL LED hardware.
static bool run_gateway_self_test() {
    // 1. Standard CRC-16/CCITT-FALSE vector: "123456789" -> 0x29B1
    const uint8_t test_vec[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    const uint16_t crc_actual = calc_crc16_ccitt(test_vec, sizeof(test_vec));
    const bool crc_ok = (crc_actual == CRC16_STANDARD_CHECK);

    // 2. Binary frame finalize & validate round-trip + 1-bit corruption detection
    auto_frame_t sample;
    memset(&sample, 0, sizeof(sample));
    sample.msg_type      = MSG_TELEMETRY;
    sample.seq_num       = 1U;
    sample.timestamp_ms  = 12345U;
    sample.rpm           = 3200U;
    sample.coolant_c_x10 = 925;  // 92.5 C
    sample.accel_z_mg    = 1000;
    sample.sample_rate   = 50U;
    auto_frame_finalize(&sample);
    const bool valid_ok = auto_frame_validate(&sample);

    // Flip 1 bit in payload and confirm auto_frame_validate() rejects it
    sample.rpm ^= 0x0001U;
    const bool corrupt_rejected = !auto_frame_validate(&sample);

    // 3. Power-on MIL lamp check (2 pulses, then OFF)
    hal_led_mil_blink_test(2U, 150U);

#if DEBUG_TEXT_MODE
    Serial.println("\n=== ESP2 Gateway | T1.4 Self-Test (CRC-16, UART0, LED MIL) ===");
    Serial.printf("[%s] CRC-16(\"123456789\") = 0x%04X (expected 0x%04X)\n",
                  crc_ok ? "PASS" : "FAIL", crc_actual, CRC16_STANDARD_CHECK);
    Serial.printf("[%s] auto_frame_t (%u B) finalize + validate\n",
                  valid_ok ? "PASS" : "FAIL", static_cast<unsigned>(sizeof(auto_frame_t)));
    Serial.printf("[%s] 1-bit flip corruption detection\n",
                  corrupt_rejected ? "PASS" : "FAIL");
    Serial.printf("[OK]   LED MIL lamp check completed (GPIO%u)\n", PIN_LED_MIL);
#endif

    return (crc_ok && valid_ok && corrupt_rejected);
}

// ==================== TASK 1: SPI MASTER + CHECK CRC =============
static void vSpiMasterTask(void *pvParameters) {
    (void)pvParameters;
    uint8_t tx_buf[FRAME_SIZE] = {0};
    uint8_t rx_buf[FRAME_SIZE] = {0};
    uint32_t ok_cnt = 0U;

    // If ESP1 already armed a frame before ESP2 booted, DRDY is already HIGH (no rising edge).
    if (digitalRead(PIN_SPI_DRDY) == HIGH) {
        xSemaphoreGive(xDrdySem);
    }

    for (;;) {
        // Wait for DRDY signal (1000 ms timeout detects ECU loss -> U0100)
        if (xSemaphoreTake(xDrdySem, pdMS_TO_TICKS(DRDY_TIMEOUT_MS)) == pdTRUE) {
            // T3.2: Pop pending PC command for Full-Duplex MOSI transfer, else send zeros
            auto_frame_t cmd_frame;
            if (xSpiCmdQueue != nullptr && xQueueReceive(xSpiCmdQueue, &cmd_frame, 0) == pdTRUE) {
                memcpy(tx_buf, &cmd_frame, FRAME_SIZE);
            } else {
                memset(tx_buf, 0, FRAME_SIZE);
            }

            spiMaster.beginTransaction(SPISettings(SPI_CLOCK_HZ, MSBFIRST, SPI_MODE0));
            digitalWrite(PIN_SPI_CS, LOW);
            spiMaster.transferBytes(tx_buf, rx_buf, FRAME_SIZE);
            digitalWrite(PIN_SPI_CS, HIGH);
            spiMaster.endTransaction();

            auto_frame_t frame;
            memcpy(&frame, rx_buf, FRAME_SIZE);

            if (auto_frame_validate(&frame)) {
                ok_cnt++;
                // Evaluate DTC rules (P0118/P0219 2s debounce, C0035 instant) and re-seal CRC
                dtc_engine_evaluate(&frame, millis());
                embed_gw_status(&frame);
                auto_frame_finalize(&frame);
                // Physical MIL LED tracks live active faults (auto-clears when fault condition ends)
                hal_led_mil_set(dtc_engine_get_live_bitmask() != 0U);
                xQueueSend(xUartTxQueue, &frame, 0);
            } else {
                g_crc_err_cnt++;
#if DEBUG_TEXT_MODE
                Serial.printf("[CRC ERR] total=%lu | SOF=0x%02X EOF=0x%02X\n",
                              static_cast<unsigned long>(g_crc_err_cnt), frame.sof, frame.eof);
#endif
            }
        } else if (digitalRead(PIN_SPI_DRDY) == HIGH) {
            // Recover automatically if a rising edge was missed during reconnect/reset
            xSemaphoreGive(xDrdySem);
        } else {
            // ECU communication timeout (> 1000 ms) -> latch U0100, light MIL, notify PC
            dtc_engine_set_comm_timeout();
            hal_led_mil_set(true);

            auto_frame_t dtc_frame;
            memset(&dtc_frame, 0, sizeof(dtc_frame));
            dtc_frame.msg_type     = MSG_DTC_EVENT;
            dtc_frame.timestamp_ms = millis();
            dtc_frame.dtc_bitmask  = dtc_engine_get_bitmask();
            embed_gw_status(&dtc_frame);
            auto_frame_finalize(&dtc_frame);
            xQueueSend(xUartTxQueue, &dtc_frame, 0);
#if DEBUG_TEXT_MODE
            Serial.println("[TIMEOUT] No DRDY from ESP1 (>1000ms) -> U0100");
#endif
        }
    }
}

// ==================== TASK 2: FORWARD FRAMES OVER UART0 ==========
static void vUartTxTask(void *pvParameters) {
    (void)pvParameters;
    auto_frame_t frame;

    for (;;) {
        if (xQueueReceive(xUartTxQueue, &frame, portMAX_DELAY) == pdTRUE) {
#if DEBUG_TEXT_MODE
            if ((frame.seq_num % 10U) == 0U) {
                Serial.printf("[ESP2 RX OK] #%05u | RPM=%4u | Temp=%5.1fC | Acc=(%5d,%5d,%5d)\n",
                              frame.seq_num,
                              frame.rpm,
                              frame.coolant_c_x10 / 10.0f,
                              frame.accel_x_mg,
                              frame.accel_y_mg,
                              frame.accel_z_mg);
            }
#else
            Serial.write(reinterpret_cast<const uint8_t *>(&frame), FRAME_SIZE);
#endif
        }
    }
}

// ==================== TASK 3: UART0 RX COMMANDS FROM PC (T3.2) ===
static void handle_pc_command(const auto_frame_t &cmd) {
    switch (cmd.msg_type) {
        case MSG_CMD_CLEAR: {
            dtc_engine_clear_all();
            hal_led_mil_set(false);

            // Immediate confirmation event back to PC for <100 ms Round-Trip Latency (TC-04)
            auto_frame_t ack;
            memset(&ack, 0, sizeof(ack));
            ack.msg_type     = MSG_DTC_EVENT;
            ack.seq_num      = cmd.seq_num;
            ack.timestamp_ms = millis();
            ack.dtc_bitmask  = dtc_engine_get_bitmask();
            embed_gw_status(&ack);
            auto_frame_finalize(&ack);
            xQueueSend(xUartTxQueue, &ack, 0);

            // Forward to ESP1 so any active software fault injector is also cleared
            if (xSpiCmdQueue != nullptr) {
                xQueueSend(xSpiCmdQueue, &cmd, 0);
            }
            break;
        }

        case MSG_CMD_SETRATE:
            if (cmd.sample_rate == SAMPLE_RATE_10HZ ||
                cmd.sample_rate == SAMPLE_RATE_20HZ ||
                cmd.sample_rate == SAMPLE_RATE_50HZ) {
                if (xSpiCmdQueue != nullptr) {
                    xQueueSend(xSpiCmdQueue, &cmd, 0);
                }
            }
            break;

        case MSG_CMD_INJECT:
            if (xSpiCmdQueue != nullptr) {
                xQueueSend(xSpiCmdQueue, &cmd, 0);
            }
            break;

        default:
            break;
    }
}

static void vUartRxTask(void *pvParameters) {
    (void)pvParameters;
    uint8_t buf[FRAME_SIZE * 2U];
    size_t  len = 0U;

    for (;;) {
        while (Serial.available() > 0 && len < sizeof(buf)) {
            int b = Serial.read();
            if (b < 0) {
                break;
            }
            buf[len++] = static_cast<uint8_t>(b);
        }

        // Sliding-window binary frame extraction (0xAA .. 0x55 + CRC-16)
        while (len >= FRAME_SIZE) {
            size_t sof_idx = 0U;
            while (sof_idx < len && buf[sof_idx] != FRAME_SOF) {
                sof_idx++;
            }
            if (sof_idx > 0U) {
                len -= sof_idx;
                memmove(buf, buf + sof_idx, len);
                if (len < FRAME_SIZE) {
                    break;
                }
            }

            if (buf[FRAME_SIZE - 1U] != FRAME_EOF) {
                len--;
                memmove(buf, buf + 1U, len);
                continue;
            }

            auto_frame_t cmd;
            memcpy(&cmd, buf, FRAME_SIZE);
            if (!auto_frame_validate(&cmd)) {
                len--;
                memmove(buf, buf + 1U, len);
                continue;
            }

            len -= FRAME_SIZE;
            memmove(buf, buf + FRAME_SIZE, len);
            handle_pc_command(cmd);
        }

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void setup() {
    Serial.begin(UART_BAUD_RATE);
    delay(500);  // Give CH343P USB-to-UART adapter time to attach

    hal_led_mil_init(PIN_LED_MIL);
    dtc_engine_init();

    // Run T1.4 self-test before starting SPI Master & UART bridge tasks
    run_gateway_self_test();

    // Physical MIL LED starts OFF until a live fault occurs (stored DTCs remain in NVS for PC)
    hal_led_mil_set(false);

    pinMode(PIN_SPI_CS, OUTPUT);
    digitalWrite(PIN_SPI_CS, HIGH);
    spiMaster.begin(PIN_SPI_SCLK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_SPI_CS);

    xDrdySem     = xSemaphoreCreateBinary();
    xUartTxQueue = xQueueCreate(UART_TX_QUEUE_LEN, sizeof(auto_frame_t));
    xSpiCmdQueue = xQueueCreate(SPI_CMD_QUEUE_LEN, sizeof(auto_frame_t));

    pinMode(PIN_SPI_DRDY, INPUT_PULLDOWN);
    attachInterrupt(digitalPinToInterrupt(PIN_SPI_DRDY), onDrdyRising, RISING);

    xTaskCreatePinnedToCore(vSpiMasterTask, "SpiMasterTask", 4096, nullptr, 3, nullptr, 1);
    xTaskCreatePinnedToCore(vUartTxTask,    "UartTxTask",    4096, nullptr, 2, nullptr, 0);
    xTaskCreatePinnedToCore(vUartRxTask,    "UartRxTask",    4096, nullptr, 2, nullptr, 0);
}

void loop() {
    vTaskDelay(portMAX_DELAY);
}
