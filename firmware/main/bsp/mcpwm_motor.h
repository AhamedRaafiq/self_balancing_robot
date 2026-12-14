#ifndef MCPWM_MOTOR_H
#define MCPWM_MOTOR_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize the TB6612FNG motor driver using ESP32-S3 MCPWM peripheral.
 *
 * Configures:
 *  - 20 kHz center-aligned PWM on PWMA (GPIO 4) and PWMB (GPIO 17)
 *  - Direction GPIOs (AIN1: 5, AIN2: 6, BIN1: 15, BIN2: 16)
 *  - Standby GPIO (STBY: 7) initialized LOW (motors disabled)
 *
 * @return ESP_OK on success, error code on failure.
 */
esp_err_t bsp_motor_init(void);

/**
 * @brief Enable or disable the TB6612FNG motor driver bridge via STBY pin.
 *
 * @param enable true to enable bridge (STBY HIGH), false to brake/coast (STBY LOW).
 */
void bsp_motor_set_enable(bool enable);

/**
 * @brief Set normalized duty cycle / command for Left and Right motors.
 *
 * @param left_duty Normalized effort in range [-1.0f, +1.0f].
 *                  Positive = Forward rotation, Negative = Reverse rotation.
 * @param right_duty Normalized effort in range [-1.0f, +1.0f].
 *                   Positive = Forward rotation, Negative = Reverse rotation.
 */
void bsp_motor_set_duty(float left_duty, float right_duty);

/**
 * @brief Immediately stop both motors and set STBY LOW.
 */
void bsp_motor_stop(void);

#ifdef __cplusplus
}
#endif

#endif // MCPWM_MOTOR_H
