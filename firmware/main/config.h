#ifndef SBR_CONFIG_H
#define SBR_CONFIG_H
#include <stdint.h>
#include "lqr_gains.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PIN_VBAT_SENSE          1
#define PIN_MOTOR_R_PWM         4
#define PIN_MOTOR_R_IN1         5
#define PIN_MOTOR_R_IN2         6
#define PIN_MOTOR_STBY          7
#define PIN_I2C_SDA             8
#define PIN_I2C_SCL             9
#define PIN_MOTOR_L_IN1         15
#define PIN_MOTOR_L_IN2         16
#define PIN_MOTOR_L_PWM         17
#define PIN_ENC_R_A             18
#define PIN_ENC_R_B             19
#define PIN_ENC_L_A             20
#define PIN_ENC_L_B             21

#define CONTROL_LOOP_HZ         500u
#define CONTROL_PERIOD_US       2000u
#define CONTROL_PERIOD_S        0.002f
#define PWM_FREQ_HZ             20000u
#define TELEM_RATE_HZ           50u
#define ADC_SAMPLE_HZ           10u

#define CORE_ID_CONTROL         0
#define CORE_ID_COMMS           1
#define PRIO_CONTROL            24
#define PRIO_TELEMETRY          5
#define PRIO_HOUSEKEEPING       2
#define STACK_CONTROL           4096
#define STACK_TELEMETRY         6144
#define STACK_HOUSEKEEPING      3072

#define SAFETY_TILT_LIMIT_RAD   (ROBOT_SAFETY_TILT_LIMIT_DEG * 0.017453292519943295f)
#define TRACTION_LIMIT_NM       0.36f
#define TRACTION_LIMIT_PER_WHEEL_NM (TRACTION_LIMIT_NM * 0.5f)
#define MOTOR_V_DEADBAND        1.0f
#define VBAT_DIVIDER_K          5.215686f
#define VBAT_LOW_WARN           9.9f
#define VBAT_CRITICAL           9.0f

#define WIFI_AP_SSID            "SBR_AP"
#define WIFI_AP_PASS            "balance_robot"
#define UDP_TELEM_PORT          9000
#define UDP_CMD_PORT            8888

#define RT_PROBE_PERIOD_MS      10
#define RT_PROBE_REPORT_N       500

#ifdef __cplusplus
}
#endif
#endif
