#include "hal_button.h"

#include <Arduino.h>

// 30 ms debounce suppresses mechanical contact bounce on tactile switches (B3F-4055).
static constexpr uint32_t BUTTON_DEBOUNCE_MS = 30U;

static uint8_t  g_btn_pin          = 0U;
static bool     g_last_raw_pressed = false;
static bool     g_stable_pressed   = false;
static uint32_t g_last_change_ms   = 0U;

void hal_button_init(uint8_t pin) {
    g_btn_pin          = pin;
    g_last_raw_pressed = false;
    g_stable_pressed   = false;
    g_last_change_ms   = 0U;

    pinMode(g_btn_pin, INPUT_PULLUP);
}

bool hal_button_update(uint32_t now_ms) {
    // Active-LOW: pin reads LOW when button connects GPIO to GND.
    bool raw_pressed = (digitalRead(g_btn_pin) == LOW);

    if (raw_pressed != g_last_raw_pressed) {
        g_last_raw_pressed = raw_pressed;
        g_last_change_ms   = now_ms;
    }

    if ((now_ms - g_last_change_ms) >= BUTTON_DEBOUNCE_MS) {
        if (raw_pressed != g_stable_pressed) {
            g_stable_pressed = raw_pressed;
            if (g_stable_pressed) {
                return true;  // Rising edge of "pressed" event
            }
        }
    }

    return false;
}

bool hal_button_is_pressed(void) {
    return g_stable_pressed;
}
