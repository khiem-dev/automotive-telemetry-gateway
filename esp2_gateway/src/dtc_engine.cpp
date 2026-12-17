#include "dtc_engine.h"

#include <Arduino.h>
#include <Preferences.h>

static constexpr int64_t DTC_C0035_SQ_THRESHOLD =
    static_cast<int64_t>(DTC_C0035_ACCEL_MG_THRESHOLD) *
    static_cast<int64_t>(DTC_C0035_ACCEL_MG_THRESHOLD);

static constexpr char NVS_NAMESPACE[] = "dtc_store";
static constexpr char NVS_KEY_MASK[]  = "mask";

typedef struct {
    bool     pending;
    uint32_t start_ms;
} dtc_debounce_t;

static Preferences       g_prefs;
static bool              g_nvs_ready         = false;
static SemaphoreHandle_t g_dtc_mutex         = nullptr;
static uint16_t          g_active_mask       = 0U;  // Stored/Latched DTC bitmask (persisted in NVS)
static uint16_t          g_live_mask         = 0U;  // Currently occurring faults (drives physical MIL LED)
static uint32_t          g_c0035_hold_until  = 0U;
static dtc_debounce_t    g_p0118_timer       = {};
static dtc_debounce_t    g_p0219_timer       = {};

static void persist_mask_if_changed(uint16_t prev_mask) {
    if (g_nvs_ready && g_active_mask != prev_mask) {
        g_prefs.putUShort(NVS_KEY_MASK, g_active_mask);
    }
}

static bool update_debounced_dtc(dtc_debounce_t *timer, bool condition_now,
                                 uint32_t now_ms, uint16_t dtc_bit) {
    if (!condition_now) {
        timer->pending = false;
        return false;
    }

    if ((g_live_mask & dtc_bit) != 0U) {
        return false;  // Already live-active
    }

    if (!timer->pending) {
        timer->pending  = true;
        timer->start_ms = now_ms;
        return false;
    }

    if ((now_ms - timer->start_ms) >= DTC_DEBOUNCE_MS) {
        g_live_mask |= dtc_bit;
        bool newly_latched = ((g_active_mask & dtc_bit) == 0U);
        g_active_mask |= dtc_bit;
        timer->pending = false;
        return newly_latched;
    }

    return false;
}

void dtc_engine_init(void) {
    if (g_dtc_mutex == nullptr) {
        g_dtc_mutex = xSemaphoreCreateMutex();
    }
    g_live_mask        = 0U;
    g_c0035_hold_until = 0U;
    g_p0118_timer      = {};
    g_p0219_timer      = {};

    // Restore persisted DTC bitmask from Flash NVS across power cycles (T3.3 / F10)
    g_nvs_ready = g_prefs.begin(NVS_NAMESPACE, false);
    if (g_nvs_ready) {
        g_active_mask = g_prefs.getUShort(NVS_KEY_MASK, 0U);
    } else {
        g_active_mask = 0U;
    }
}

bool dtc_engine_evaluate(auto_frame_t *frame, uint32_t now_ms) {
    if (frame == nullptr) {
        return false;
    }

    if (g_dtc_mutex != nullptr) {
        xSemaphoreTake(g_dtc_mutex, portMAX_DELAY);
    }

    const uint16_t prev_mask = g_active_mask;
    bool newly_triggered = false;

    // Valid SPI telemetry arrived -> ECU communication is healthy again (auto-clear live U0100)
    g_live_mask &= ~DTC_BIT_U0100;

    // 1. P0118: Coolant Over-Temp (> 105.0 C sustained >= 2.0 s; auto-clears live MIL < 100.0 C)
    bool over_temp = (frame->coolant_c_x10 > DTC_P0118_TEMP_X10_THRESHOLD);
    if (update_debounced_dtc(&g_p0118_timer, over_temp, now_ms, DTC_BIT_P0118)) {
        newly_triggered = true;
    }
    if (frame->coolant_c_x10 < DTC_P0118_TEMP_X10_CLEAR) {
        g_live_mask &= ~DTC_BIT_P0118;
    }

    // 2. P0219: Engine Overspeed (> 6500 RPM sustained >= 2.0 s; auto-clears live MIL < 6200 RPM)
    bool over_rpm = (frame->rpm > DTC_P0219_RPM_THRESHOLD);
    if (update_debounced_dtc(&g_p0219_timer, over_rpm, now_ms, DTC_BIT_P0219)) {
        newly_triggered = true;
    }
    if (frame->rpm < DTC_P0219_RPM_CLEAR) {
        g_live_mask &= ~DTC_BIT_P0219;
    }

    // 3. C0035: Harsh Shock (|Accel| > 2.5g = 2500 mg, triggers immediately; holds live MIL 3.0 s)
    int64_t ax = static_cast<int64_t>(frame->accel_x_mg);
    int64_t ay = static_cast<int64_t>(frame->accel_y_mg);
    int64_t az = static_cast<int64_t>(frame->accel_z_mg);
    int64_t mag_sq = (ax * ax) + (ay * ay) + (az * az);
    if (mag_sq > DTC_C0035_SQ_THRESHOLD) {
        g_live_mask |= DTC_BIT_C0035;
        g_c0035_hold_until = now_ms + DTC_C0035_LIVE_HOLD_MS;
        if ((g_active_mask & DTC_BIT_C0035) == 0U) {
            g_active_mask |= DTC_BIT_C0035;
            newly_triggered = true;
        }
    } else if ((g_live_mask & DTC_BIT_C0035) != 0U &&
               static_cast<int32_t>(now_ms - g_c0035_hold_until) >= 0) {
        g_live_mask &= ~DTC_BIT_C0035;
    }

    // Merge any ECU-reported flags with Gateway-detected latched DTCs
    g_active_mask |= frame->dtc_bitmask;
    frame->dtc_bitmask = g_active_mask;

    persist_mask_if_changed(prev_mask);

    if (g_dtc_mutex != nullptr) {
        xSemaphoreGive(g_dtc_mutex);
    }

    return newly_triggered;
}

bool dtc_engine_set_comm_timeout(void) {
    if (g_dtc_mutex != nullptr) {
        xSemaphoreTake(g_dtc_mutex, portMAX_DELAY);
    }

    const uint16_t prev_mask = g_active_mask;
    g_live_mask |= DTC_BIT_U0100;
    bool newly_set = false;
    if ((g_active_mask & DTC_BIT_U0100) == 0U) {
        g_active_mask |= DTC_BIT_U0100;
        newly_set = true;
    }
    persist_mask_if_changed(prev_mask);

    if (g_dtc_mutex != nullptr) {
        xSemaphoreGive(g_dtc_mutex);
    }
    return newly_set;
}

void dtc_engine_clear_all(void) {
    if (g_dtc_mutex != nullptr) {
        xSemaphoreTake(g_dtc_mutex, portMAX_DELAY);
    }

    const uint16_t prev_mask = g_active_mask;
    g_active_mask      = 0U;
    g_live_mask        = 0U;
    g_c0035_hold_until = 0U;
    g_p0118_timer      = {};
    g_p0219_timer      = {};
    persist_mask_if_changed(prev_mask);

    if (g_dtc_mutex != nullptr) {
        xSemaphoreGive(g_dtc_mutex);
    }
}

uint16_t dtc_engine_get_bitmask(void) {
    if (g_dtc_mutex != nullptr) {
        xSemaphoreTake(g_dtc_mutex, portMAX_DELAY);
    }
    const uint16_t mask = g_active_mask;
    if (g_dtc_mutex != nullptr) {
        xSemaphoreGive(g_dtc_mutex);
    }
    return mask;
}

uint16_t dtc_engine_get_live_bitmask(void) {
    if (g_dtc_mutex != nullptr) {
        xSemaphoreTake(g_dtc_mutex, portMAX_DELAY);
    }
    const uint16_t mask = g_live_mask;
    if (g_dtc_mutex != nullptr) {
        xSemaphoreGive(g_dtc_mutex);
    }
    return mask;
}
