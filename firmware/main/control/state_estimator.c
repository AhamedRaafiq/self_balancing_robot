#include "state_estimator.h"
#include <math.h>
#include <string.h>
#include "esp_log.h"

#define DEG_TO_RAD (0.017453292519943295f)
#define RAD_TO_DEG (57.29577951308232f)

static estimator_config_t s_cfg;
static float s_pitch_rad = 0.0f;
static float s_prev_pos_m = 0.0f;
static float s_filtered_vel_mps = 0.0f;
static bool s_initialized = false;

void state_estimator_init(const estimator_config_t *cfg)
{
    if (cfg != NULL) {
        s_cfg = *cfg;
    } else {
        // Safe default parameters
        s_cfg.wheel_radius_m = 0.0335f;
        s_cfg.encoder_ticks_per_rev = 1320.0f;
        s_cfg.comp_filter_gamma = 0.995f;
        s_cfg.vel_filter_alpha = 0.1586f; // ~15 Hz cutoff at 500 Hz
        s_cfg.pitch_trim_rad = 0.0f;
        s_cfg.gyro_pitch_sign = 1.0f;
    }

    s_pitch_rad = 0.0f;
    s_prev_pos_m = 0.0f;
    s_filtered_vel_mps = 0.0f;
    s_initialized = false;
}

void state_estimator_reset_odometry(void)
{
    s_prev_pos_m = 0.0f;
    s_filtered_vel_mps = 0.0f;
    s_initialized = false;
}

void state_estimator_set_pitch_trim(float trim_rad)
{
    s_cfg.pitch_trim_rad = trim_rad;
}

void state_estimator_update(const mpu6500_data_t *imu,
                            int32_t enc_left,
                            int32_t enc_right,
                            float dt,
                            robot_state_t *state)
{
    if (imu == NULL || state == NULL || dt <= 0.0f) {
        return;
    }

    // 1. Calculate accelerometer pitch angle (radians)
    // Robot tilted forward -> ax positive -> pitch angle positive
    float ax = imu->accel_g[0];
    float ay = imu->accel_g[1];
    float az = imu->accel_g[2];
    float acc_pitch = atan2f(ax, sqrtf(ay * ay + az * az)) - s_cfg.pitch_trim_rad;

    // 2. Gyroscope pitch rate (rad/s)
    // Gyro Y measures rotation about the pitch axis
    float gyro_pitch_rate = (imu->gyro_dps[1] * s_cfg.gyro_pitch_sign) * DEG_TO_RAD;

    // 3. Odometry position x (meters)
    float meters_per_tick = (2.0f * (float)M_PI * s_cfg.wheel_radius_m) / s_cfg.encoder_ticks_per_rev;
    float avg_ticks = (float)(enc_left + enc_right) * 0.5f;
    float current_pos_m = avg_ticks * meters_per_tick;

    // First cycle initialization: seed filter cleanly
    if (!s_initialized) {
        s_pitch_rad = acc_pitch;
        s_prev_pos_m = current_pos_m;
        s_filtered_vel_mps = 0.0f;
        s_initialized = true;
    } else {
        // Complementary Filter:
        // theta_k = gamma * (theta_{k-1} + gyro_rate * dt) + (1 - gamma) * acc_pitch
        s_pitch_rad = s_cfg.comp_filter_gamma * (s_pitch_rad + gyro_pitch_rate * dt)
                    + (1.0f - s_cfg.comp_filter_gamma) * acc_pitch;

        // Linear velocity dx/dt with Exponential Moving Average (EMA) filter
        float raw_vel_mps = (current_pos_m - s_prev_pos_m) / dt;
        s_prev_pos_m = current_pos_m;
        s_filtered_vel_mps = s_cfg.vel_filter_alpha * raw_vel_mps
                           + (1.0f - s_cfg.vel_filter_alpha) * s_filtered_vel_mps;
    }

    // 4. Populate output state struct
    state->x = current_pos_m;
    state->v = s_filtered_vel_mps;
    state->theta = s_pitch_rad;
    state->theta_dot = gyro_pitch_rate;
    state->pitch_deg = s_pitch_rad * RAD_TO_DEG;
    state->theta_dot_deg = gyro_pitch_rate * RAD_TO_DEG;
    state->left_ticks = enc_left;
    state->right_ticks = enc_right;
    state->dt = dt;
}
