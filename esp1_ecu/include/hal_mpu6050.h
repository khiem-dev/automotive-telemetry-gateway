#ifndef HAL_MPU6050_H
#define HAL_MPU6050_H

#include <stdbool.h>
#include <stdint.h>

// Acceleration sample scaled to milli-g (1000 mg = 1g ~= 9.81 m/s^2) to match auto_frame_t.
typedef struct {
    int16_t x_mg;
    int16_t y_mg;
    int16_t z_mg;
} mpu6050_accel_mg_t;

// Initializes I2C at 400 kHz and wakes MPU6050 from power-on sleep mode.
bool hal_mpu6050_init(uint8_t sda_pin, uint8_t scl_pin);

// Reads the WHO_AM_I register (typically 0x68 on genuine MPU6050) for connection diagnostics.
bool hal_mpu6050_read_who_am_i(uint8_t *out_id);

// Reads 3-axis acceleration in milli-g; returns false on I2C NACK or bus timeout.
bool hal_mpu6050_read_accel_mg(mpu6050_accel_mg_t *out);

#endif  // HAL_MPU6050_H
