#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize the ADC1 Channel 0 (GPIO 1) for battery voltage sensing
 */
esp_err_t battery_adc_init(void);

/**
 * @brief Read calibrated battery pack voltage in Volts
 * 
 * @return float Battery voltage in Volts (e.g., 11.1V - 12.6V)
 */
float battery_adc_read_voltage(void);

#ifdef __cplusplus
}
#endif
