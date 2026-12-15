#ifndef MPU6500_IMU_H
#define MPU6500_IMU_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Raw integer 16-bit IMU readings
typedef struct {
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t temp;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
} imu_raw_data_t;

// Scaled engineering units (accel in g, gyro in deg/s and rad/s)
typedef struct {
    float accel_x_g;    // Acceleration along X (g)
    float accel_y_g;    // Acceleration along Y (g)
    float accel_z_g;    // Acceleration along Z (g)
    float gyro_x_dps;   // Angular velocity around X (deg/s)
    float gyro_y_dps;   // Angular velocity around Y (deg/s)
    float gyro_z_dps;   // Angular velocity around Z (deg/s)
    float gyro_x_rads;  // Angular velocity around X (rad/s)
    float gyro_y_rads;  // Angular velocity around Y (rad/s)
    float gyro_z_rads;  // Angular velocity around Z (rad/s)
    float temp_c;       // Die temperature (deg C)
} imu_scaled_data_t;

// Gyroscope stationary zero-rate bias offsets
typedef struct {
    float bias_gx;      // Gyro X bias (deg/s)
    float bias_gy;      // Gyro Y bias (deg/s)
    float bias_gz;      // Gyro Z bias (deg/s)
    bool is_calibrated; // True if calibration succeeded
} imu_calibration_t;

/**
 * @brief Initialize I2C master bus (GPIO 8 SDA, GPIO 9 SCL, 400 kHz) and configure MPU-6500.
 *
 * Validates WHO_AM_I, sets clock to gyro PLL, configures +/-4g accel, +/-1000 dps gyro,
 * and 42 Hz DLPF.
 *
 * @return ESP_OK on success, error code on failure.
 */
esp_err_t bsp_imu_init(void);

/**
 * @brief Perform fast 14-byte burst read of raw 16-bit registers over I2C.
 *
 * @param[out] raw Pointer to raw IMU data structure.
 * @return ESP_OK on success, error code on failure.
 */
esp_err_t bsp_imu_read_raw(imu_raw_data_t *raw);

/**
 * @brief Read and convert raw readings to calibrated engineering units (g, deg/s, rad/s).
 *
 * Subtracts measured gyroscope zero-rate biases.
 *
 * @param[out] scaled Pointer to scaled IMU data structure.
 * @return ESP_OK on success, error code on failure.
 */
esp_err_t bsp_imu_read_scaled(imu_scaled_data_t *scaled);

/**
 * @brief Perform stationary gyroscope calibration by averaging N samples.
 *
 * Robot must remain motionless on a flat surface while this runs.
 *
 * @param num_samples Number of samples to average (e.g. 500 samples ~ 1 second).
 * @return ESP_OK on success, error code on failure.
 */
esp_err_t bsp_imu_calibrate_gyro(uint16_t num_samples);

/**
 * @brief Get the current gyroscope calibration offsets.
 *
 * @return Const pointer to imu_calibration_t structure.
 */
const imu_calibration_t *bsp_imu_get_calibration(void);

#ifdef __cplusplus
}
#endif

#endif // MPU6500_IMU_H
