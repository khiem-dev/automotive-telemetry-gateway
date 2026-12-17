#ifndef DTC_ENGINE_H
#define DTC_ENGINE_H

#include <stdbool.h>
#include <stdint.h>

#include "protocol.h"

// Thresholds and debounce timers per specification (F05, TC-02, TC-03)
static constexpr int16_t  DTC_P0118_TEMP_X10_THRESHOLD = 1050;     // > 105.0 C trigger
static constexpr int16_t  DTC_P0118_TEMP_X10_CLEAR     = 1000;     // < 100.0 C auto-clear live MIL
static constexpr uint16_t DTC_P0219_RPM_THRESHOLD      = 6500U;    // > 6500 RPM trigger
static constexpr uint16_t DTC_P0219_RPM_CLEAR          = 6200U;    // < 6200 RPM auto-clear live MIL
static constexpr int32_t  DTC_C0035_ACCEL_MG_THRESHOLD = 2500;     // |a| > 2.5g (2500 mg)
static constexpr uint32_t DTC_C0035_LIVE_HOLD_MS       = 3000U;    // Hold shock MIL LED for 3.0 s
static constexpr uint32_t DTC_DEBOUNCE_MS              = 2000U;    // 2.0 s continuous fault

// Resets all debounce timers and active DTC flags.
void dtc_engine_init(void);

// Evaluates an incoming telemetry frame at timestamp now_ms.
// Updates latched DTC bitmask (P0118, P0219, C0035), writes the combined bitmask
// into frame->dtc_bitmask, and returns true if any new DTC became active.
bool dtc_engine_evaluate(auto_frame_t *frame, uint32_t now_ms);

// Latches U0100 (Lost Communication with ECU) when SPI DRDY times out (> 1000 ms).
// Returns true if U0100 newly transitioned from inactive to active.
bool dtc_engine_set_comm_timeout(void);

// Clears all latched DTCs and resets debounce timers (used by T3.2 Clear DTC command).
void dtc_engine_clear_all(void);

// Returns the stored/latched DTC bitmask (persisted in NVS until Clear All DTC).
uint16_t dtc_engine_get_bitmask(void);

// Returns the live (currently occurring) fault bitmask used to drive the physical MIL LED.
uint16_t dtc_engine_get_live_bitmask(void);

#endif  // DTC_ENGINE_H
