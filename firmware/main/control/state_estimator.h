#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "../bsp/mpu6500_imu.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Robot full dynamic state vector
 */
typedef struct {
    // Primary LQR state vector x = [x, v, theta, theta_dot]^T
    float x;              // Position along ground plane (meters)
    float v;              // Linear velocity (m/s) [dx/dt]
    float theta;          // Pitch angle from vertical (radians)
    float theta_dot;      // Pitch angular velocity (radians/second)

    // Engineering units for telemetry & monitoring
    float pitch_deg;      // Pitch angle in degrees
    float theta_dot_deg;  // Pitch angular velocity in deg/s
    int32_t left_ticks;   // Accumulated left encoder ticks
    int32_t right_ticks;  // Accumulated right encoder ticks
    float dt;             // Measured loop cycle time (seconds)
} robot_state_t;

/**
 * @brief Estimator configuration parameters
 */
typedef struct {
    float wheel_radius_m;        // Wheel radius (m) (e.g. 0.0335)
    float encoder_ticks_per_rev; // Total quadrature counts per wheel revolution
    float comp_filter_gamma;     // Complementary filter weight (0.990 - 0.999)
    float vel_filter_alpha;      // Velocity EMA filter coefficient (0.05 - 0.30)
    float pitch_trim_rad;        // Mechanical pitch offset / balance trim (rad)
    float gyro_pitch_sign;       // Sign alignment for pitch gyro (+1.0 or -1.0)
} estimator_config_t;

/**
 * @brief Initialize the state estimator with given configuration
 */
void state_estimator_init(const estimator_config_t *cfg);

/**
 * @brief Update the state estimation with new IMU and encoder data (call at 500 Hz)
 *
 * @param imu Pointer to calibrated MPU-6500 data
 * @param enc_left Accumulated left encoder ticks
 * @param enc_right Accumulated right encoder ticks
 * @param dt Actual cycle delta time in seconds
 * @param state Output robot state struct
 */
void state_estimator_update(const mpu6500_data_t *imu,
                            int32_t enc_left,
                            int32_t enc_right,
                            float dt,
                            robot_state_t *state);

/**
 * @brief Reset linear position and odometry accumulators to zero
 */
void state_estimator_reset_odometry(void);

/**
 * @brief Update balance pitch trim offset dynamically
 */
void state_estimator_set_pitch_trim(float trim_rad);

#ifdef __cplusplus
}
#endif
