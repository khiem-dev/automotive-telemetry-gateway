#ifndef HAL_ADC_SENSORS_H
#define HAL_ADC_SENSORS_H

#include <stdint.h>

// Scaled analog telemetry readings matching auto_frame_t fields.
typedef struct {
    uint16_t rpm;            // Engine speed: 0 .. 8000 RPM
    int16_t  coolant_c_x10;  // Coolant temperature * 10: 400 .. 1300 (40.0 .. 130.0 C)
    uint16_t raw_rpm;        // Filtered 12-bit ADC raw count (0 .. 4095)
    uint16_t raw_temp;       // Filtered 12-bit ADC raw count (0 .. 4095)
} adc_sensors_data_t;

// Configures ADC1 resolution (12-bit) and 11 dB attenuation (0..3.3V range) on the two pot pins.
void hal_adc_sensors_init(uint8_t rpm_pin, uint8_t temp_pin);

// Samples both potentiometers, updates moving-average filters, and outputs scaled engineering units.
void hal_adc_sensors_read(adc_sensors_data_t *out);

#endif  // HAL_ADC_SENSORS_H
