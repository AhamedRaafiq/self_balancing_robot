#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float accel_g[3];   // Accel [ax, ay, az] in Gs (1G = 9.80665 m/s^2)
    float gyro_dps[3];  // Calibrated Gyro [gx, gy, gz] in degrees per second
    float temp_c;       // Die Temperature in degrees Celsius
} mpu6500_data_t;

/**
 * @brief Initialize I2C driver on GPIO 8/9 and configure MPU-6500 registers
 */
esp_err_t mpu6500_init(void);

/**
 * @brief Stationary 3.0-second calibration (1500 samples at 2 ms = 3000 ms)
 * Calibrates Gyro bias (gx, gy, gz) and calculates resting Accelerometer Pitch Trim
 *
 * @param out_pitch_trim_rad Output pointer to receive measured resting pitch angle (radians)
 */
esp_err_t mpu6500_calibrate_3s(float *out_pitch_trim_rad);

/**
 * @brief Fast single-burst reading of all 14 IMU sensor registers
 */
esp_err_t mpu6500_read_data(mpu6500_data_t *data);

#ifdef __cplusplus
}
#endif
