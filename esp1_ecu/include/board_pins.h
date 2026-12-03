#ifndef BOARD_PINS_H
#define BOARD_PINS_H

#include <stdint.h>

// Centralized GPIO mapping for MKE-K01 (ESP32-S3 N4) so hardware changes only touch one file.
// ADC1 channels (GPIO1, GPIO2) are required because ADC2 conflicts with the BLE radio.

constexpr uint8_t PIN_I2C_SDA   = 8U;
constexpr uint8_t PIN_I2C_SCL   = 9U;

constexpr uint8_t PIN_ADC_RPM   = 1U;   // ADC1_CH0
constexpr uint8_t PIN_ADC_TEMP  = 2U;   // ADC1_CH1

constexpr uint8_t PIN_BTN_FAULT = 15U;  // Active-LOW with internal pull-up

constexpr uint8_t PIN_SPI_CS    = 10U;
constexpr uint8_t PIN_SPI_MOSI  = 11U;
constexpr uint8_t PIN_SPI_SCLK  = 12U;
constexpr uint8_t PIN_SPI_MISO  = 13U;
constexpr uint8_t PIN_SPI_DRDY  = 14U;

#endif  // BOARD_PINS_H
