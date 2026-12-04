#include "hal_led_mil.h"

#include <Arduino.h>

static uint8_t g_led_pin = 0U;
static bool    g_led_on  = false;

void hal_led_mil_init(uint8_t pin) {
    g_led_pin = pin;
    g_led_on  = false;
    pinMode(g_led_pin, OUTPUT);
    digitalWrite(g_led_pin, LOW);
}

void hal_led_mil_set(bool on) {
    g_led_on = on;
    digitalWrite(g_led_pin, on ? HIGH : LOW);
}

bool hal_led_mil_get(void) {
    return g_led_on;
}

void hal_led_mil_toggle(void) {
    hal_led_mil_set(!g_led_on);
}

void hal_led_mil_blink_test(uint8_t pulses, uint32_t half_period_ms) {
    for (uint8_t i = 0U; i < pulses; i++) {
        hal_led_mil_set(true);
        delay(half_period_ms);
        hal_led_mil_set(false);
        delay(half_period_ms);
    }
}
