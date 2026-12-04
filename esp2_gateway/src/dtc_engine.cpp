#include "dtc_engine.h"

static constexpr int64_t DTC_C0035_SQ_THRESHOLD =
    static_cast<int64_t>(DTC_C0035_ACCEL_MG_THRESHOLD) *
    static_cast<int64_t>(DTC_C0035_ACCEL_MG_THRESHOLD);

typedef struct {
    bool     pending;
    uint32_t start_ms;
} dtc_debounce_t;

static uint16_t       g_active_mask   = 0U;
static dtc_debounce_t g_p0118_timer   = {};
static dtc_debounce_t g_p0219_timer   = {};

static bool update_debounced_dtc(dtc_debounce_t *timer, bool condition_now,
                                 uint32_t now_ms, uint16_t dtc_bit) {
    if (!condition_now) {
        timer->pending = false;
        return false;
    }

    if ((g_active_mask & dtc_bit) != 0U) {
        return false;  // Already latched
    }

    if (!timer->pending) {
        timer->pending  = true;
        timer->start_ms = now_ms;
        return false;
    }

    if ((now_ms - timer->start_ms) >= DTC_DEBOUNCE_MS) {
        g_active_mask |= dtc_bit;
        timer->pending = false;
        return true;
    }

    return false;
}

void dtc_engine_init(void) {
    g_active_mask = 0U;
    g_p0118_timer = {};
    g_p0219_timer = {};
}

bool dtc_engine_evaluate(auto_frame_t *frame, uint32_t now_ms) {
    if (frame == nullptr) {
        return false;
    }

    bool newly_triggered = false;

    // 1. P0118: Coolant Over-Temp (> 105.0 C sustained >= 2.0 s)
    bool over_temp = (frame->coolant_c_x10 > DTC_P0118_TEMP_X10_THRESHOLD);
    if (update_debounced_dtc(&g_p0118_timer, over_temp, now_ms, DTC_BIT_P0118)) {
        newly_triggered = true;
    }

    // 2. P0219: Engine Overspeed (> 6500 RPM sustained >= 2.0 s)
    bool over_rpm = (frame->rpm > DTC_P0219_RPM_THRESHOLD);
    if (update_debounced_dtc(&g_p0219_timer, over_rpm, now_ms, DTC_BIT_P0219)) {
        newly_triggered = true;
    }

    // 3. C0035: Harsh Shock (|Accel| > 2.5g = 2500 mg, triggers immediately)
    int64_t ax = static_cast<int64_t>(frame->accel_x_mg);
    int64_t ay = static_cast<int64_t>(frame->accel_y_mg);
    int64_t az = static_cast<int64_t>(frame->accel_z_mg);
    int64_t mag_sq = (ax * ax) + (ay * ay) + (az * az);
    if (mag_sq > DTC_C0035_SQ_THRESHOLD) {
        if ((g_active_mask & DTC_BIT_C0035) == 0U) {
            g_active_mask |= DTC_BIT_C0035;
            newly_triggered = true;
        }
    }

    // Merge any ECU-reported flags with Gateway-detected latched DTCs
    g_active_mask |= frame->dtc_bitmask;
    frame->dtc_bitmask = g_active_mask;

    return newly_triggered;
}

bool dtc_engine_set_comm_timeout(void) {
    if ((g_active_mask & DTC_BIT_U0100) == 0U) {
        g_active_mask |= DTC_BIT_U0100;
        return true;
    }
    return false;
}

void dtc_engine_clear_all(void) {
    g_active_mask = 0U;
    g_p0118_timer = {};
    g_p0219_timer = {};
}

uint16_t dtc_engine_get_bitmask(void) {
    return g_active_mask;
}
