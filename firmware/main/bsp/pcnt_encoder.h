#ifndef PCNT_ENCODER_H
#define PCNT_ENCODER_H

#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize Left and Right optical/magnetic quadrature encoders via PCNT peripheral.
 *
 * Configures 4x quadrature decoding with a 1000 ns hardware glitch filter.
 *  - Right Encoder: Phase A on GPIO 18, Phase B on GPIO 19 (PCNT Unit 0)
 *  - Left Encoder:  Phase A on GPIO 20, Phase B on GPIO 21 (PCNT Unit 1)
 *
 * @return ESP_OK on success, error code on failure.
 */
esp_err_t bsp_encoder_init(void);

/**
 * @brief Read cumulative 4x quadrature ticks for Left and Right encoders.
 *
 * Forward rotation produces positive tick increments.
 *
 * @param[out] left_ticks  Pointer to store cumulative left encoder ticks.
 * @param[out] right_ticks Pointer to store cumulative right encoder ticks.
 */
void bsp_encoder_read(int32_t *left_ticks, int32_t *right_ticks);

/**
 * @brief Reset both cumulative encoder tick counters to zero.
 */
void bsp_encoder_reset(void);

#ifdef __cplusplus
}
#endif

#endif // PCNT_ENCODER_H
