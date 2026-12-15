#pragma once

#include "esp_err.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize MCPWM timers, operators, comparators, generators, and GPIOs
 */
esp_err_t mcpwm_motor_init(void);

/**
 * @brief Enable or disable TB6612FNG standby pin (GPIO 7)
 * 
 * @param active true = Motors Active (STBY HIGH), false = Motors Disabled (STBY LOW)
 */
esp_err_t mcpwm_motor_set_standby(bool active);

/**
 * @brief Set dual motor duty cycles with 10-bit resolution and hardware direction logic
 * 
 * @param left_pct Power percentage (-100.0f to +100.0f)
 * @param right_pct Power percentage (-100.0f to +100.0f)
 */
esp_err_t mcpwm_motor_set_speeds(float left_pct, float right_pct);

/**
 * @brief Active electric dynamic brake
 */
esp_err_t mcpwm_motor_brake(void);

#ifdef __cplusplus
}
#endif
