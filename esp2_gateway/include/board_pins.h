#ifndef BOARD_PINS_H
#define BOARD_PINS_H

#include <stdint.h>

// Centralized GPIO mapping for ESP2 Central Gateway (MKE-K01 ESP32-S3 N4).
// Avoids GPIO35-37 (reserved for Octal PSRAM/Flash on some ESP32-S3 modules).

constexpr uint8_t PIN_SPI_CS   = 10U;
constexpr uint8_t PIN_SPI_MOSI = 11U;
constexpr uint8_t PIN_SPI_SCLK = 12U;
constexpr uint8_t PIN_SPI_MISO = 13U;
constexpr uint8_t PIN_SPI_DRDY = 14U;  // External interrupt input from ESP1

constexpr uint8_t PIN_LED_MIL  = 16U;  // Malfunction Indicator Lamp (active-HIGH)

#endif  // BOARD_PINS_H
