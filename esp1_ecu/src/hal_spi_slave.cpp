#include "hal_spi_slave.h"

#include <Arduino.h>
#include <driver/gpio.h>
#include <driver/spi_slave.h>
#include <esp_heap_caps.h>
#include <string.h>

static constexpr spi_host_device_t ECU_SPI_HOST        = SPI2_HOST;
static constexpr uint8_t           ECU_SPI_MODE        = 0U;  // CPOL=0, CPHA=0 (matches ESP2 SPI_MODE0)
static constexpr int               ECU_SPI_QUEUE_SIZE  = 2;
static constexpr size_t            BITS_PER_BYTE_LOCAL  = 8U;

static gpio_num_t g_drdy_pin = GPIO_NUM_NC;
static uint8_t   *g_tx_dma   = nullptr;
static uint8_t   *g_rx_dma   = nullptr;
static bool       g_inited   = false;

// Called in ISR context right after the SPI Slave DMA buffer is loaded and armed in hardware.
// Pulling DRDY HIGH here guarantees ESP2 never clocks before ESP1's DMA buffer is ready.
static void IRAM_ATTR on_spi_post_setup(spi_slave_transaction_t *trans) {
    (void)trans;
    gpio_set_level(g_drdy_pin, 1);
}

// Called in ISR context right after the Master finishes clocking the 32-byte transaction.
static void IRAM_ATTR on_spi_post_trans(spi_slave_transaction_t *trans) {
    (void)trans;
    gpio_set_level(g_drdy_pin, 0);
}

bool hal_spi_slave_init(uint8_t sclk_pin, uint8_t miso_pin, uint8_t mosi_pin,
                        uint8_t cs_pin, uint8_t drdy_pin) {
    if (g_inited) {
        return true;
    }

    g_drdy_pin = static_cast<gpio_num_t>(drdy_pin);

    // Configure DRDY handshake pin as push-pull output, default LOW.
    gpio_config_t io_conf = {};
    io_conf.intr_type     = GPIO_INTR_DISABLE;
    io_conf.mode          = GPIO_MODE_OUTPUT;
    io_conf.pin_bit_mask  = (1ULL << g_drdy_pin);
    io_conf.pull_down_en  = GPIO_PULLDOWN_DISABLE;
    io_conf.pull_up_en    = GPIO_PULLUP_DISABLE;
    if (gpio_config(&io_conf) != ESP_OK) {
        return false;
    }
    gpio_set_level(g_drdy_pin, 0);

    // Allocate 4-byte-aligned DMA-capable buffers (required by ESP32-S3 SPI DMA).
    g_tx_dma = static_cast<uint8_t *>(heap_caps_malloc(FRAME_SIZE, MALLOC_CAP_DMA));
    g_rx_dma = static_cast<uint8_t *>(heap_caps_malloc(FRAME_SIZE, MALLOC_CAP_DMA));
    if (g_tx_dma == nullptr || g_rx_dma == nullptr) {
        return false;
    }
    memset(g_tx_dma, 0, FRAME_SIZE);
    memset(g_rx_dma, 0, FRAME_SIZE);

    spi_bus_config_t buscfg = {};
    buscfg.mosi_io_num      = static_cast<int>(mosi_pin);
    buscfg.miso_io_num      = static_cast<int>(miso_pin);
    buscfg.sclk_io_num      = static_cast<int>(sclk_pin);
    buscfg.quadwp_io_num    = -1;
    buscfg.quadhd_io_num    = -1;
    buscfg.max_transfer_sz  = static_cast<int>(FRAME_SIZE);

    spi_slave_interface_config_t slvcfg = {};
    slvcfg.mode          = ECU_SPI_MODE;
    slvcfg.spics_io_num  = static_cast<int>(cs_pin);
    slvcfg.queue_size    = ECU_SPI_QUEUE_SIZE;
    slvcfg.flags         = 0;
    slvcfg.post_setup_cb = on_spi_post_setup;
    slvcfg.post_trans_cb = on_spi_post_trans;

    // Enable internal pull-ups on SPI lines so floating pins do not trigger false clocks.
    gpio_set_pull_mode(static_cast<gpio_num_t>(mosi_pin), GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(static_cast<gpio_num_t>(sclk_pin), GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(static_cast<gpio_num_t>(cs_pin), GPIO_PULLUP_ONLY);

    esp_err_t err = spi_slave_initialize(ECU_SPI_HOST, &buscfg, &slvcfg, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) {
        return false;
    }

    g_inited = true;
    return true;
}

bool hal_spi_slave_exchange(const auto_frame_t *tx_frame, auto_frame_t *rx_out) {
    if (!g_inited || tx_frame == nullptr) {
        return false;
    }

    memcpy(g_tx_dma, tx_frame, FRAME_SIZE);
    memset(g_rx_dma, 0, FRAME_SIZE);

    spi_slave_transaction_t trans = {};
    trans.length    = FRAME_SIZE * BITS_PER_BYTE_LOCAL;
    trans.tx_buffer = g_tx_dma;
    trans.rx_buffer = g_rx_dma;

    esp_err_t err = spi_slave_transmit(ECU_SPI_HOST, &trans, portMAX_DELAY);
    if (err != ESP_OK) {
        return false;
    }

    if (rx_out != nullptr) {
        memcpy(rx_out, g_rx_dma, FRAME_SIZE);
    }
    return true;
}
