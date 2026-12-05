/**
 * @file lqr_gains.h
 * @brief Auto-generated LQR control gains and hardware constants.
 * @source Ubuntu Python-Control LQR Solver
 * @specs Body=0.600kg, Wheels=0.100kg, Rw=0.0335m, CoG_lever=0.0565m, Track=0.1450m
 * DO NOT EDIT MANUALLY — Edit top of sim/generate_embedded_c.py and re-run.
 */

#ifndef LQR_GAINS_H_
#define LQR_GAINS_H_

#ifdef __cplusplus
extern "C" {
#endif

// Physical Dimensions (As-Built Hardware)
#define ROBOT_WHEEL_RADIUS_M        0.033500f
#define ROBOT_WHEEL_SEPARATION_M    0.145000f
#define ROBOT_BODY_MASS_KG          0.6000f
#define ROBOT_TOTAL_MASS_KG         0.7000f
#define ROBOT_AXLE_TO_COG_M         0.056500f

// Optimal LQR State Feedback Gains
// Control Law: u = - (K_pos*x + K_vel*v + K_theta*theta + K_thetadot*theta_dot)
#define LQR_K_POS                   (-4.472136f)
#define LQR_K_VEL                   (-6.797352f)
#define LQR_K_THETA                 (-44.366485f)
#define LQR_K_THETADOT              (-7.949245f)

// Motor Driver & Safety Constraints
#define MOTOR_MAX_DUTY_CYCLE        1000.0f
#define MOTOR_DEADBAND_DUTY         120.0f
#define MAX_TILT_SAFETY_RAD         0.523599f

#ifdef __cplusplus
}
#endif

#endif // LQR_GAINS_H_
