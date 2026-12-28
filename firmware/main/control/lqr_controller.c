#include "lqr_controller.h"
#include <math.h>
#include "esp_log.h"

static const char *TAG = "LQR_CTRL";

// Softened Tuned Gains with position decoupled (Kx = 0.0) for stable push recovery
static lqr_config_t s_cfg = {
    .k_x = 0.0f,              // Decoupled: robot stays upright without fighting absolute position
    .k_v = -1.258f,           // Velocity damping: brings linear speed smoothly to zero
    .k_theta = -2.150f,       // Pitch angle stiffness
    .k_theta_dot = -0.280f,   // Pitch rate damping
    .max_duty = 55.0f,        // Maximum safe motor PWM duty cycle (%)
    .max_tilt_rad = 0.4363f,  // 25.0 degrees cutoff
    .arm_tilt_rad = 0.0698f   // 4.0 degrees arming window
};

static const float K_TORQUE_TO_DUTY = 158.65f;

void lqr_controller_init(void)
{
    ESP_LOGI(TAG, "LQR Controller Initialized (Decoupled Position Kx=%.3f)", (double)s_cfg.k_x);
    ESP_LOGI(TAG, "Gains: Kv=%.3f, Kth=%.3f, Kthdot=%.3f | Max PWM=%.0f%%",
             (double)s_cfg.k_v, (double)s_cfg.k_theta, (double)s_cfg.k_theta_dot, (double)s_cfg.max_duty);
}

float lqr_controller_compute(const robot_state_t *state, float target_x, float target_v, bool *is_active)
{
    if (!state || !is_active) {
        return 0.0f;
    }

    // Safety shutdown if tilt exceeds limit (+/- 25 degrees)
    if (fabsf(state->theta) > s_cfg.max_tilt_rad) {
        *is_active = false;
        return 0.0f;
    }

    // Arm controller when brought close to vertical
    if (!(*is_active)) {
        if (fabsf(state->theta) < s_cfg.arm_tilt_rad) {
            *is_active = true;
            ESP_LOGI(TAG, "Controller ARMED! Pitch = %.2f deg", (double)(state->theta * 57.29578f));
        } else {
            return 0.0f;
        }
    }

    // State errors
    float err_x = state->x - target_x;
    float err_v = state->v - target_v;
    float err_theta = state->theta;
    float err_theta_dot = state->theta_dot;

    // LQR control law: u = -(Kx*err_x + Kv*err_v + Kth*err_th + Kthdot*err_thdot)
    float torque_demand = -(s_cfg.k_x * err_x +
                            s_cfg.k_v * err_v +
                            s_cfg.k_theta * err_theta +
                            s_cfg.k_theta_dot * err_theta_dot);

    float duty = torque_demand * K_TORQUE_TO_DUTY;

    // Saturate duty cycle
    if (duty > s_cfg.max_duty) duty = s_cfg.max_duty;
    if (duty < -s_cfg.max_duty) duty = -s_cfg.max_duty;

    return duty;
}
