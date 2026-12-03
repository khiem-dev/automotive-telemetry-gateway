#include "hal_mpu6050.h"

#include <Wire.h>

// MPU6050 I2C address when AD0 pin is tied to GND (default on GY-521 modules).
static constexpr uint8_t  MPU6050_I2C_ADDR         = 0x68U;
static constexpr uint32_t MPU6050_I2C_FREQ_HZ      = 400000U;  // I2C Fast Mode
static constexpr uint16_t MPU6050_I2C_TIMEOUT_MS   = 20U;      // Prevent hang on loose breadboard wires

// Register map (MPU-6000/MPU-6050 Register Map Rev 4.2)
static constexpr uint8_t  MPU6050_REG_ACCEL_XOUT_H = 0x3BU;    // 6 consecutive bytes: XH, XL, YH, YL, ZH, ZL
static constexpr uint8_t  MPU6050_REG_PWR_MGMT_1   = 0x6BU;
static constexpr uint8_t  MPU6050_REG_WHO_AM_I     = 0x75U;
static constexpr uint8_t  MPU6050_WAKE_CMD         = 0x00U;    // Clear SLEEP bit (bit 6) to start sampling

static constexpr uint8_t  MPU6050_ACCEL_BYTE_COUNT = 6U;
static constexpr uint8_t  MPU6050_WHOAMI_BYTE_CNT  = 1U;
static constexpr uint8_t  BITS_PER_BYTE            = 8U;

// After reset, accelerometer range defaults to +/-2g (16384 LSB/g).
static constexpr int32_t  MPU6050_LSB_PER_G_2G     = 16384L;
static constexpr int32_t  MILLI_G_PER_G            = 1000L;

static int16_t combine_big_endian_i16(uint8_t high_byte, uint8_t low_byte) {
    // MPU6050 outputs 16-bit sensor values in Big-Endian (MSB first).
    return static_cast<int16_t>((static_cast<uint16_t>(high_byte) << BITS_PER_BYTE) | low_byte);
}

static int16_t raw_accel_to_mg(int16_t raw_value) {
    // Promote to int32_t before multiplying by 1000 so values > 32 do not overflow int16_t.
    return static_cast<int16_t>((static_cast<int32_t>(raw_value) * MILLI_G_PER_G) / MPU6050_LSB_PER_G_2G);
}

bool hal_mpu6050_init(uint8_t sda_pin, uint8_t scl_pin) {
    Wire.begin(sda_pin, scl_pin, MPU6050_I2C_FREQ_HZ);
    Wire.setTimeOut(MPU6050_I2C_TIMEOUT_MS);

    // MPU6050 powers up in SLEEP mode to save energy; clear SLEEP bit before reading sensors.
    Wire.beginTransmission(MPU6050_I2C_ADDR);
    Wire.write(MPU6050_REG_PWR_MGMT_1);
    Wire.write(MPU6050_WAKE_CMD);
    return (Wire.endTransmission() == 0);
}

bool hal_mpu6050_read_who_am_i(uint8_t *out_id) {
    if (out_id == nullptr) {
        return false;
    }

    Wire.beginTransmission(MPU6050_I2C_ADDR);
    Wire.write(MPU6050_REG_WHO_AM_I);
    // Repeated START (sendStop = false) keeps ownership of the bus between write and read.
    if (Wire.endTransmission(false) != 0) {
        return false;
    }
    if (Wire.requestFrom(MPU6050_I2C_ADDR, MPU6050_WHOAMI_BYTE_CNT) != MPU6050_WHOAMI_BYTE_CNT) {
        return false;
    }

    *out_id = static_cast<uint8_t>(Wire.read());
    return true;
}

bool hal_mpu6050_read_accel_mg(mpu6050_accel_mg_t *out) {
    if (out == nullptr) {
        return false;
    }

    // Burst-read all 6 accel bytes in one transaction so X/Y/Z come from the same sampling instant.
    Wire.beginTransmission(MPU6050_I2C_ADDR);
    Wire.write(MPU6050_REG_ACCEL_XOUT_H);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }
    if (Wire.requestFrom(MPU6050_I2C_ADDR, MPU6050_ACCEL_BYTE_COUNT) != MPU6050_ACCEL_BYTE_COUNT) {
        return false;
    }

    uint8_t raw_bytes[MPU6050_ACCEL_BYTE_COUNT];
    for (uint8_t i = 0; i < MPU6050_ACCEL_BYTE_COUNT; i++) {
        raw_bytes[i] = static_cast<uint8_t>(Wire.read());
    }

    int16_t raw_x = combine_big_endian_i16(raw_bytes[0], raw_bytes[1]);
    int16_t raw_y = combine_big_endian_i16(raw_bytes[2], raw_bytes[3]);
    int16_t raw_z = combine_big_endian_i16(raw_bytes[4], raw_bytes[5]);

    out->x_mg = raw_accel_to_mg(raw_x);
    out->y_mg = raw_accel_to_mg(raw_y);
    out->z_mg = raw_accel_to_mg(raw_z);
    return true;
}
