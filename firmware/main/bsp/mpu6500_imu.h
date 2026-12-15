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
 * @brief Stationary gyro calibration: average N samples to zero out bias
 */
esp_err_t mpu6500_calibrate_gyro(int samples);

/**
 * @brief Fast single-burst reading of all 14 IMU sensor registers
 */
esp_err_t mpu6500_read_data(mpu6500_data_t *data);

#ifdef __cplusplus
}
#endif
