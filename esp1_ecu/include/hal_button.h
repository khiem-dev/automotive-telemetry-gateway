#ifndef HAL_BUTTON_H
#define HAL_BUTTON_H

#include <stdbool.h>
#include <stdint.h>

// Initializes an active-LOW push button with internal pull-up resistor.
void hal_button_init(uint8_t pin);

// Updates the software debounce filter; call periodically (e.g. 50 Hz in SensorTask).
// Returns true once on each confirmed press edge (HIGH -> LOW).
bool hal_button_update(uint32_t now_ms);

// Returns the current debounced pressed state (true while held down).
bool hal_button_is_pressed(void);

#endif  // HAL_BUTTON_H
