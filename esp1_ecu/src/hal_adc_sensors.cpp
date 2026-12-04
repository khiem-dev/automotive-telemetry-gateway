#include "hal_adc_sensors.h"

#include <Arduino.h>

// 12-bit ADC range on ESP32-S3 (0 .. 4095)
static constexpr uint8_t  ADC_RESOLUTION_BITS = 12U;
static constexpr uint32_t ADC_MAX_RAW         = 4095U;

// Engineering ranges per specification (F01)
static constexpr uint32_t RPM_MIN             = 0U;
static constexpr uint32_t RPM_MAX             = 8000U;
static constexpr int32_t  COOLANT_MIN_C_X10   = 400;   // 40.0 C
static constexpr int32_t  COOLANT_MAX_C_X10   = 1300;  // 130.0 C

// 8-sample moving average smooths potentiometer wiper jitter without adding noticeable lag at 50 Hz (160 ms window).
static constexpr uint8_t  FILTER_WINDOW_SIZE  = 8U;

typedef struct {
    uint16_t samples[FILTER_WINDOW_SIZE];
    uint32_t sum;
    uint8_t  index;
    uint8_t  count;
} moving_avg_u16_t;

static uint8_t          g_rpm_pin     = 0U;
static uint8_t          g_temp_pin    = 0U;
static moving_avg_u16_t g_rpm_filter  = {};
static moving_avg_u16_t g_temp_filter = {};

static uint16_t moving_avg_push(moving_avg_u16_t *f, uint16_t new_sample) {
    if (f->count < FILTER_WINDOW_SIZE) {
        f->samples[f->index] = new_sample;
        f->sum += new_sample;
        f->count++;
    } else {
        f->sum -= f->samples[f->index];
        f->samples[f->index] = new_sample;
        f->sum += new_sample;
    }
    f->index = static_cast<uint8_t>((f->index + 1U) % FILTER_WINDOW_SIZE);
    return static_cast<uint16_t>(f->sum / f->count);
}

static uint16_t map_raw_to_rpm(uint16_t raw) {
    if (raw > ADC_MAX_RAW) {
        raw = static_cast<uint16_t>(ADC_MAX_RAW);
    }
    return static_cast<uint16_t>(RPM_MIN + ((static_cast<uint32_t>(raw) * (RPM_MAX - RPM_MIN)) / ADC_MAX_RAW));
}

static int16_t map_raw_to_coolant_x10(uint16_t raw) {
    if (raw > ADC_MAX_RAW) {
        raw = static_cast<uint16_t>(ADC_MAX_RAW);
    }
    int32_t span = COOLANT_MAX_C_X10 - COOLANT_MIN_C_X10;
    return static_cast<int16_t>(COOLANT_MIN_C_X10 + ((static_cast<int32_t>(raw) * span) / static_cast<int32_t>(ADC_MAX_RAW)));
}

void hal_adc_sensors_init(uint8_t rpm_pin, uint8_t temp_pin) {
    g_rpm_pin  = rpm_pin;
    g_temp_pin = temp_pin;
    g_rpm_filter  = {};
    g_temp_filter = {};

    analogReadResolution(ADC_RESOLUTION_BITS);
    // ADC_11db sets full-scale attenuation (~0..3.1V/3.3V) for 3.3V-powered potentiometers.
    analogSetPinAttenuation(g_rpm_pin, ADC_11db);
    analogSetPinAttenuation(g_temp_pin, ADC_11db);

    pinMode(g_rpm_pin, INPUT);
    pinMode(g_temp_pin, INPUT);
}

void hal_adc_sensors_read(adc_sensors_data_t *out) {
    if (out == nullptr) {
        return;
    }

    uint16_t raw_rpm_now  = static_cast<uint16_t>(analogRead(g_rpm_pin));
    uint16_t raw_temp_now = static_cast<uint16_t>(analogRead(g_temp_pin));

    uint16_t filtered_rpm  = moving_avg_push(&g_rpm_filter, raw_rpm_now);
    uint16_t filtered_temp = moving_avg_push(&g_temp_filter, raw_temp_now);

    out->raw_rpm       = filtered_rpm;
    out->raw_temp      = filtered_temp;
    out->rpm           = map_raw_to_rpm(filtered_rpm);
    out->coolant_c_x10 = map_raw_to_coolant_x10(filtered_temp);
}
