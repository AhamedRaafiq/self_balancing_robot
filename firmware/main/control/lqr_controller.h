#ifndef LQR_CONTROLLER_H
#define LQR_CONTROLLER_H

#include <stdbool.h>
#include "state_estimator.h"

typedef struct {
    float k_x;              // Position gain (N.m / m) - set to 0.0 for pitch-balance priority
    float k_v;              // Velocity damping (N.m / (m/s))
    float k_theta;          // Pitch angle stiffness (N.m / rad)
    float k_theta_dot;      // Pitch rate damping (N.m / (rad/s))
    float torque_to_duty;   // % duty per N.m torque demand
    float deadband_duty;    // Minimum duty to overcome gearbox friction (%)
    float slew_rate_limit;  // Max duty change per 2 ms cycle (%)
    float max_duty;         // Duty saturation clamp (%)
    float max_tilt_rad;     // Emergency shutoff angle (rad)
    float arm_tilt_rad;     // Upright arming window (rad)
} lqr_config_t;

void lqr_controller_init(void);
void lqr_controller_reset(void);
float lqr_controller_compute(const robot_state_t *state, float target_v, float dt, bool *is_active);

#endif // LQR_CONTROLLER_H
