#include <Arduino.h>
#include <SPI.h>
#include "protocol.h"

// ==================== PINOUT MKE-K01 ESP32-S3 ====================
#define PIN_SPI_CS      10
#define PIN_SPI_MOSI    11
#define PIN_SPI_SCLK    12
#define PIN_SPI_MISO    13
#define PIN_SPI_DRDY    14
#define PIN_LED_MIL     16

// De 1 de test xem log chu tren Serial Monitor; doi thanh 0 de chay voi Python
#define DEBUG_TEXT_MODE  1

static SPIClass spiMaster(FSPI);
static SemaphoreHandle_t xDrdySem = nullptr;
static QueueHandle_t xUartTxQueue = nullptr;

// Ngat ngoai bat canh len (RISING) cua chan DRDY tu ESP1
static void IRAM_ATTR onDrdyRising() {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xSemaphoreGiveFromISR(xDrdySem, &xHigherPriorityTaskWoken);
    if (xHigherPriorityTaskWoken) {
        portYIELD_FROM_ISR();
    }
}

// ==================== TASK 1: SPI MASTER + CHECK CRC =============
static void vSpiMasterTask(void *pvParameters) {
    uint8_t tx_buf[FRAME_SIZE] = {0};
    uint8_t rx_buf[FRAME_SIZE] = {0};
    uint32_t ok_cnt = 0, crc_err_cnt = 0;

    for (;;) {
        // Cho tin hieu DRDY (timeout 1000ms de phat hien mat ket noi ECU)
        if (xSemaphoreTake(xDrdySem, pdMS_TO_TICKS(1000)) == pdTRUE) {
            spiMaster.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
            digitalWrite(PIN_SPI_CS, LOW);
            spiMaster.transferBytes(tx_buf, rx_buf, FRAME_SIZE);
            digitalWrite(PIN_SPI_CS, HIGH);
            spiMaster.endTransaction();

            auto_frame_t frame;
            memcpy(&frame, rx_buf, FRAME_SIZE);

            // Kiem tra SOF, EOF va CRC-16
            uint16_t calc_crc = calc_crc16_ccitt(rx_buf, 29);
            if (frame.sof == FRAME_SOF && frame.eof == FRAME_EOF && frame.crc16 == calc_crc) {
                ok_cnt++;
                digitalWrite(PIN_LED_MIL, (frame.dtc_bitmask != 0) ? HIGH : LOW);
                xQueueSend(xUartTxQueue, &frame, 0);
            } else {
                crc_err_cnt++;
#if DEBUG_TEXT_MODE
                Serial.printf("[CRC ERR] total=%lu | SOF=0x%02X EOF=0x%02X\n",
                              crc_err_cnt, frame.sof, frame.eof);
#endif
            }
        } else {
#if DEBUG_TEXT_MODE
            Serial.println("[TIMEOUT] Khong nhan duoc DRDY tu ESP1 (>1000ms) -> U0100");
#endif
            digitalWrite(PIN_LED_MIL, HIGH);
        }
    }
}

// ==================== TASK 2: DAY DU LIEU RA UART0 ===============
static void vUartTxTask(void *pvParameters) {
    auto_frame_t frame;
    for (;;) {
        if (xQueueReceive(xUartTxQueue, &frame, portMAX_DELAY) == pdTRUE) {
#if DEBUG_TEXT_MODE
            if (frame.seq_num % 10 == 0) {
                Serial.printf("[ESP2 RX OK] #%05u | RPM=%4u | Temp=%5.1fC | Acc=(%5d,%5d,%5d)\n",
                              frame.seq_num, frame.rpm, frame.coolant_c_x10 / 10.0f,
                              frame.accel_x_mg, frame.accel_y_mg, frame.accel_z_mg);
            }
#else
            Serial.write((const uint8_t *)&frame, FRAME_SIZE);
#endif
        }
    }
}

void setup() {
    Serial.begin(115200);
    pinMode(PIN_LED_MIL, OUTPUT);
    digitalWrite(PIN_LED_MIL, LOW);

    pinMode(PIN_SPI_CS, OUTPUT);
    digitalWrite(PIN_SPI_CS, HIGH);
    spiMaster.begin(PIN_SPI_SCLK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_SPI_CS);

    xDrdySem     = xSemaphoreCreateBinary();
    xUartTxQueue = xQueueCreate(16, sizeof(auto_frame_t));

    pinMode(PIN_SPI_DRDY, INPUT_PULLDOWN);
    attachInterrupt(digitalPinToInterrupt(PIN_SPI_DRDY), onDrdyRising, RISING);

    xTaskCreatePinnedToCore(vSpiMasterTask, "SpiMasterTask", 4096, nullptr, 3, nullptr, 1);
    xTaskCreatePinnedToCore(vUartTxTask,    "UartTxTask",    4096, nullptr, 2, nullptr, 0);
}

void loop() {
    vTaskDelay(portMAX_DELAY);
}