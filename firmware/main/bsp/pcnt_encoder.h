#pragma once

#include "esp_err.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize Hardware PCNT Units for Left (GPIO 20/21) & Right (GPIO 18/19) Encoders
 */
esp_err_t pcnt_encoder_init(void);

/**
 * @brief Get accumulated ticks with 180-deg mirrored sign correction applied
 */
esp_err_t pcnt_encoder_get_counts(int32_t *left_ticks, int32_t *right_ticks);

/**
 * @brief Reset accumulated tick counters to zero
 */
void pcnt_encoder_reset(void);

#ifdef __cplusplus
}
#endif
