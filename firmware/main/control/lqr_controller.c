#include "lqr_controller.h"
#include <math.h>
#include "esp_log.h"

static const char *TAG = "LQR_CTRL";

// Scaled from proven commit 8fc3ae9 for 900g payload (Power Bank mounted)
static lqr_config_t s_cfg = {
    .k_x             = 0.0f,      // Decoupled: pitch balance priority
    .k_v             = -1.350f,   // Velocity damping (N.m/(m/s))
    .k_theta         = -2.550f,   // Pitch stiffness (7.06 %/deg)
    .k_theta_dot     = -0.320f,   // Pitch rate damping (0.886 %/(deg/s))
    .torque_to_duty  = 158.65f,   // Torque to % PWM conversion
    .deadband_duty   = 2.5f,      // Overcome static gearbox friction
    .slew_rate_limit = 2.0f,      // Max % change per 2 ms cycle
    .max_duty        = 50.0f,     // Max duty saturation clamp
    .max_tilt_rad    = 0.3840f,   // 22.0 degrees shutoff
    .arm_tilt_rad    = 0.0698f    // 4.0 degrees arming window
};

static float s_prev_duty = 0.0f;

void lqr_controller_init(void)
{
    s_prev_duty = 0.0f;
    ESP_LOGI(TAG, "LQR Controller Initialized (Kx=%.3f, Kv=%.3f, Kth=%.3f, Kthdot=%.3f)",
             (double)s_cfg.k_x, (double)s_cfg.k_v, (double)s_cfg.k_theta, (double)s_cfg.k_theta_dot);
}

void lqr_controller_reset(void)
{
    s_prev_duty = 0.0f;
}

float lqr_controller_compute(const robot_state_t *state, float target_v, float dt, bool *is_active)
{
    if (!state || !is_active) {
        return 0.0f;
    }

    // 1. Safety shutdown if tilt exceeds limit (+/- 22 degrees)
    if (fabsf(state->theta) > s_cfg.max_tilt_rad) {
        *is_active = false;
        s_prev_duty = 0.0f;
        return 0.0f;
    }

    // 2. Arm controller when brought close to vertical
    if (!(*is_active)) {
        if (fabsf(state->theta) < s_cfg.arm_tilt_rad) {
            *is_active = true;
            s_prev_duty = 0.0f;
            ESP_LOGI(TAG, "Controller ARMED! Pitch = %.2f deg", (double)(state->theta * 57.29578f));
        } else {
            return 0.0f;
        }
    }

    // 3. State errors
    float err_v         = state->v - target_v;
    float err_theta     = state->theta;
    float err_theta_dot = state->theta_dot;

    // 4. LQR state feedback: u = -(Kv*err_v + Kth*err_th + Kthdot*err_thdot)
    float torque_demand = -(s_cfg.k_v * err_v +
                            s_cfg.k_theta * err_theta +
                            s_cfg.k_theta_dot * err_theta_dot);

    float raw_duty = torque_demand * s_cfg.torque_to_duty;

    // 5. Continuous deadband compensation
    if (fabsf(raw_duty) > 0.2f) {
        raw_duty += (raw_duty > 0.0f) ? s_cfg.deadband_duty : -s_cfg.deadband_duty;
    }

    // 6. Slew rate limiter to suppress motor chattering
    float delta = raw_duty - s_prev_duty;
    if (delta > s_cfg.slew_rate_limit) {
        raw_duty = s_prev_duty + s_cfg.slew_rate_limit;
    } else if (delta < -s_cfg.slew_rate_limit) {
        raw_duty = s_prev_duty - s_cfg.slew_rate_limit;
    }

    // 7. Duty clamp
    if (raw_duty > s_cfg.max_duty)  raw_duty = s_cfg.max_duty;
    if (raw_duty < -s_cfg.max_duty) raw_duty = -s_cfg.max_duty;

    s_prev_duty = raw_duty;
    return raw_duty;
}
