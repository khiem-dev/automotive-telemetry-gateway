#ifndef HAL_SPI_SLAVE_H
#define HAL_SPI_SLAVE_H

#include <stdbool.h>
#include <stdint.h>

#include "protocol.h"

// Initializes SPI2 (FSPI) in Slave Mode 0 with DMA and configures the DRDY handshake pin.
bool hal_spi_slave_init(uint8_t sclk_pin, uint8_t miso_pin, uint8_t mosi_pin,
                        uint8_t cs_pin, uint8_t drdy_pin);

// Loads a 32-byte TX frame into DMA memory, pulls DRDY HIGH once hardware is armed,
// blocks until the SPI Master clocks all 32 bytes, then pulls DRDY LOW.
// If rx_out is non-null, copies the 32 bytes received on MOSI (commands from ESP2).
bool hal_spi_slave_exchange(const auto_frame_t *tx_frame, auto_frame_t *rx_out);

#endif  // HAL_SPI_SLAVE_H
