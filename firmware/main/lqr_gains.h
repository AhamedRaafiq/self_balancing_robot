#ifndef LQR_GAINS_H_
#define LQR_GAINS_H_

#define ROBOT_TOTAL_MASS_KG         0.7000f
#define ROBOT_BODY_MASS_KG          0.6000f
#define ROBOT_WHEELS_MASS_KG        0.1000f
#define ROBOT_WHEEL_RADIUS_M        0.0335f
#define ROBOT_AXLE_TO_COG_L_M       0.065917f
#define ROBOT_TRACK_WIDTH_M         0.1450f

#define MOTOR_NOMINAL_VOLTAGE       12.0f
#define MOTOR_ARMATURE_RESISTANCE   10.0f
#define MOTOR_STALL_CURRENT_A       1.20f
#define MOTOR_GEAR_RATIO            21.3f
#define MOTOR_GEARBOX_EFFICIENCY    0.70f
#define MOTOR_KT_NM_PER_A           0.017613f
#define MOTOR_KE_VS_PER_RAD         0.017613f
#define MOTOR_STALL_TORQUE_TOTAL_NM 0.6303f

#define ROBOT_SAFETY_TILT_LIMIT_DEG 35.0f
#define IMU_GYRO_DLPF_CONFIG_92HZ   0x02
#define MOTOR_DEADZONE_PWM_10BIT    85

#define LQR_GAIN_POS_X              (-2.499878f)
#define LQR_GAIN_VEL_X              (-2.288220f)
#define LQR_GAIN_PITCH_THETA        (-3.565860f)
#define LQR_GAIN_PITCH_RATE_DOT     (-0.457813f)

#endif
