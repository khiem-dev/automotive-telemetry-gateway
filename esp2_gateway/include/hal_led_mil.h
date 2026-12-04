#ifndef HAL_LED_MIL_H
#define HAL_LED_MIL_H

#include <stdbool.h>
#include <stdint.h>

// Initializes the Malfunction Indicator Lamp (MIL) GPIO as output, default OFF.
void hal_led_mil_init(uint8_t pin);

// Turns the MIL LED on (true) or off (false).
void hal_led_mil_set(bool on);

// Returns the current logical state of the MIL LED.
bool hal_led_mil_get(void);

// Toggles the current MIL LED state.
void hal_led_mil_toggle(void);

// Blinks the MIL LED a given number of times (power-on lamp check, as in real vehicles).
void hal_led_mil_blink_test(uint8_t pulses, uint32_t half_period_ms);

#endif  // HAL_LED_MIL_H
