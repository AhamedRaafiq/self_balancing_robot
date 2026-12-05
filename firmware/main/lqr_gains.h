/**
 * ============================================================================
 * @file    lqr_gains.h
 * @brief   AUTO-GENERATED PHASE 1 OPTIMAL LQR GAINS & PHYSICAL CONSTANTS
 * @author  Ahamed Raafiq (Self-Balancing Robot Controller)
 * ============================================================================
 */

#ifndef LQR_GAINS_H_
#define LQR_GAINS_H_

// --- Real Hardware Physical Constants ---
#define ROBOT_TOTAL_MASS_KG         0.7000f
#define ROBOT_BODY_MASS_KG          0.6000f
#define ROBOT_WHEEL_RADIUS_M        0.0335f
#define ROBOT_AXLE_TO_COG_L_M       0.0565f
#define ROBOT_TRACK_WIDTH_M         0.1450f

// --- Actuator & PWM Register Scaling ---
#define MOTOR_NOMINAL_VOLTAGE       12.0f
#define MOTOR_STALL_TORQUE_TOTAL_NM 0.6303f
#define MOTOR_TORQUE_TO_VOLT_KV     0.052521f
#define MOTOR_PWM_DEADZONE_10BIT    85
#define ROBOT_SAFETY_TILT_LIMIT_DEG 35.0f

// --- Optimal LQR Feedback Gains: u = -(K_x*x + K_v*v + K_th*th + K_w*w) ---
#define LQR_GAIN_POS_X              (-4.472136f)
#define LQR_GAIN_VEL_X              (-9.772448f)
#define LQR_GAIN_PITCH_THETA        (-27.650588f)
#define LQR_GAIN_PITCH_RATE_DOT     (-7.354966f)

// --- Closed-Loop Eigenvalue Poles ---
// Pole 1: -3090.3130 + 0.0000j
// Pole 2: -2.6253 + 0.0000j
// Pole 3: -0.6512 + 0.5458j
// Pole 4: -0.6512 + -0.5458j

#endif /* LQR_GAINS_H_ */
