#ifndef AUTOMOTIVE_PROTOCOL_H
#define AUTOMOTIVE_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>         // fixed-width integer types exact bit sizes (uint8,16,32_t = 1, 2, 4)

#ifdef __cplusplus
extern "C" {
#endif

// ==================== FRAME CONSTANTS ====================
// define works like Fine & Replace before compliation: wherever the code says FRAME_SIZE, the compiler automatically swaps in 32U
// Distinct framing bytes make it easy to resynchronize on a noisy UART stream.
// The trailing U (unsigned) forces the compiler to treat the value as non-negative, preventing overflow bugs
#define FRAME_SOF               0xAAU      // Start of Frame
#define FRAME_EOF               0x55U      // End of Frame 

// 32 bytes is a multiple of 4, which is required by ESP32-S3 SPI DMA alignment.
#define FRAME_SIZE              32U       
#define FRAME_RESERVED_LEN      8U
// CRC covers bytes 0..28 (everything before the 2-byte crc16 and 1-byte eof).
#define FRAME_CRC_PAYLOAD_LEN   29U

// ==================== CRC-16/CCITT-FALSE =================
// Standard parameters chosen so C firmware and Python host match online calculators
// (test vector: ASCII "123456789" -> 0x29B1).
#define CRC16_CCITT_INIT        0xFFFFU
#define CRC16_CCITT_POLY        0x1021U
#define CRC16_MSB_MASK          0x8000U
#define BITS_PER_BYTE           8U

// ==================== MESSAGE TYPES ======================
typedef enum {
    MSG_TELEMETRY    = 0x01,  // ESP1 -> ESP2 -> PC: Periodic sensor telemetry
    MSG_DTC_EVENT    = 0x02,  // ESP2 -> PC: Diagnostic Trouble Code state change
    MSG_CMD_CLEAR    = 0x10,  // PC -> ESP2 -> ESP1: Clear all active/stored DTCs
    MSG_CMD_SETRATE  = 0x11,  // PC -> ESP2 -> ESP1: Change sampling rate (10/20/50 Hz)
    MSG_CMD_INJECT   = 0x12   // PC -> ESP2 -> ESP1: Software fault injection
} msg_type_t;

// ==================== DTC BITMASK ========================
// Bitmask lets multiple simultaneous faults fit into a single 16-bit field.
#define DTC_BIT_P0118           (1U << 0)  // Coolant Over-Temp (> 105.0 C for >= 2s)
#define DTC_BIT_P0219           (1U << 1)  // Engine Overspeed  (> 6500 RPM for >= 2s)
#define DTC_BIT_C0035           (1U << 2)  // Harsh Shock       (|Accel| > 2.5g)
#define DTC_BIT_U0100           (1U << 3)  // Lost Comm w/ ECU  (SPI timeout > 1000 ms)

// ==================== SAMPLE RATES & FAULT INJECTION =====
#define SAMPLE_RATE_10HZ        10U
#define SAMPLE_RATE_20HZ        20U
#define SAMPLE_RATE_50HZ        50U

// Sub-command codes carried in reserved[0] for MSG_CMD_INJECT (param in reserved[1])
#define FAULT_INJECT_NONE       0x00U
#define FAULT_INJECT_CRC_FLIP   0x01U      // Flip 1 bit of CRC on next N frames (TC-01)
#define FAULT_INJECT_OVER_TEMP  0x02U      // Inject 125.0 C for N seconds (TC-02)
#define FAULT_INJECT_SHOCK      0x03U      // Inject 3000 mg accel on next N frames (C0035)

// ==================== BINARY FRAME (32 BYTES) ============
// Packed attribute disables compiler padding so wire layout matches Python struct '<BBHIHhhhhHB8sHB'.
// Both ESP32-S3 (Xtensa) and PC (x86_64/ARM64) are Little-Endian, so no byte-swapping is needed.
typedef struct __attribute__((packed)) {
    uint8_t  sof;                           // Byte 0:      Start of Frame (0xAA)
    uint8_t  msg_type;                      // Byte 1:      msg_type_t
    uint16_t seq_num;                       // Byte 2..3:   Rolling packet counter (detects drops)
    uint32_t timestamp_ms;                  // Byte 4..7:   ECU uptime in milliseconds
    uint16_t rpm;                           // Byte 8..9:   Engine speed (0..8000 RPM)
    int16_t  coolant_c_x10;                 // Byte 10..11: Coolant temp * 10 (avoids float over wire)
    int16_t  accel_x_mg;                    // Byte 12..13: X-axis acceleration in milli-g
    int16_t  accel_y_mg;                    // Byte 14..15: Y-axis acceleration in milli-g
    int16_t  accel_z_mg;                    // Byte 16..17: Z-axis acceleration in milli-g
    uint16_t dtc_bitmask;                   // Byte 18..19: Active DTC bitmask
    uint8_t  sample_rate;                   // Byte 20:     Current sample rate (10, 20, or 50 Hz)
    uint8_t  reserved[FRAME_RESERVED_LEN];  // Byte 21..28: Reserved for future fields (must be 0x00)
    uint16_t crc16;                         // Byte 29..30: CRC-16/CCITT-FALSE over bytes 0..28
    uint8_t  eof;                           // Byte 31:     End of Frame (0x55)
} auto_frame_t;

// Catch accidental layout changes at compile time rather than failing silently over SPI/UART.
#ifdef __cplusplus
static_assert(sizeof(auto_frame_t) == FRAME_SIZE, "auto_frame_t must be exactly 32 bytes!");
#else
_Static_assert(sizeof(auto_frame_t) == FRAME_SIZE, "auto_frame_t must be exactly 32 bytes!");
#endif

// ==================== PROTOCOL HELPERS ===================
// Bitwise CRC-16/CCITT-FALSE keeps RAM/Flash footprint minimal; 29 bytes takes < 5 us on ESP32-S3.
static inline uint16_t calc_crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = CRC16_CCITT_INIT;
    for (size_t i = 0; i < len; i++) {
        crc ^= ((uint16_t)data[i] << BITS_PER_BYTE);
        for (uint8_t bit = 0; bit < BITS_PER_BYTE; bit++) {
            if ((crc & CRC16_MSB_MASK) != 0U) {
                crc = (uint16_t)((crc << 1) ^ CRC16_CCITT_POLY);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

// Seals a populated frame with framing delimiters and CRC so App code never hardcodes byte offsets.
static inline void auto_frame_finalize(auto_frame_t *frame) {
    frame->sof = FRAME_SOF;
    frame->eof = FRAME_EOF;
    frame->crc16 = calc_crc16_ccitt((const uint8_t *)frame, FRAME_CRC_PAYLOAD_LEN);
}

// Verifies framing delimiters and CRC before trusting any payload field.
static inline bool auto_frame_validate(const auto_frame_t *frame) {
    if (frame->sof != FRAME_SOF || frame->eof != FRAME_EOF) {
        return false;
    }
    uint16_t expected_crc = calc_crc16_ccitt((const uint8_t *)frame, FRAME_CRC_PAYLOAD_LEN);
    return (frame->crc16 == expected_crc);
}

#ifdef __cplusplus
}
#endif

#endif  // AUTOMOTIVE_PROTOCOL_H
