#ifndef LQR_CONTROLLER_H
#define LQR_CONTROLLER_H

#include <stdbool.h>
#include "state_estimator.h"

typedef struct {
    float k_x;
    float k_v;
    float k_theta;
    float k_theta_dot;
    float max_duty;
    float max_tilt_rad;
    float arm_tilt_rad;
} lqr_config_t;

void lqr_controller_init(void);
float lqr_controller_compute(const robot_state_t *state, float target_x, float target_v, bool *is_active);

#endif // LQR_CONTROLLER_H
