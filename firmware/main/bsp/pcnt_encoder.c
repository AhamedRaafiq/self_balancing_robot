#include "pcnt_encoder.h"
#include "config.h"
#include "driver/pulse_cnt.h"
#include "esp_log.h"

static const char *TAG = "BSP_ENCODER";

static pcnt_unit_handle_t s_pcnt_unit_left = NULL;
static pcnt_unit_handle_t s_pcnt_unit_right = NULL;
static pcnt_channel_handle_t s_pcnt_chan_left_a = NULL;
static pcnt_channel_handle_t s_pcnt_chan_left_b = NULL;
static pcnt_channel_handle_t s_pcnt_chan_right_a = NULL;
static pcnt_channel_handle_t s_pcnt_chan_right_b = NULL;

static int32_t s_accum_left_ticks = 0;
static int32_t s_accum_right_ticks = 0;
static int s_prev_hw_left = 0;
static int s_prev_hw_right = 0;

static esp_err_t init_single_pcnt_unit(int pin_a, int pin_b,
                                       pcnt_unit_handle_t *out_unit,
                                       pcnt_channel_handle_t *out_chan_a,
                                       pcnt_channel_handle_t *out_chan_b) {
    pcnt_unit_config_t unit_config = {
        .low_limit = -30000,
        .high_limit = 30000,
    };
    esp_err_t err = pcnt_new_unit(&unit_config, out_unit);
    if (err != ESP_OK) return err;

    pcnt_glitch_filter_config_t filter_config = {
        .max_glitch_ns = 1000,
    };
    err = pcnt_unit_set_glitch_filter(*out_unit, &filter_config);
    if (err != ESP_OK) return err;

    pcnt_chan_config_t chan_a_config = {
        .edge_gpio_num = pin_a,
        .level_gpio_num = pin_b,
    };
    err = pcnt_new_channel(*out_unit, &chan_a_config, out_chan_a);
    if (err != ESP_OK) return err;

    pcnt_chan_config_t chan_b_config = {
        .edge_gpio_num = pin_b,
        .level_gpio_num = pin_a,
    };
    err = pcnt_new_channel(*out_unit, &chan_b_config, out_chan_b);
    if (err != ESP_OK) return err;

    err = pcnt_channel_set_edge_action(*out_chan_a,
                                       PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                       PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    if (err != ESP_OK) return err;
    err = pcnt_channel_set_level_action(*out_chan_a,
                                        PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                        PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    if (err != ESP_OK) return err;

    err = pcnt_channel_set_edge_action(*out_chan_b,
                                       PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                       PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    if (err != ESP_OK) return err;
    err = pcnt_channel_set_level_action(*out_chan_b,
                                        PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                        PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    if (err != ESP_OK) return err;

    err = pcnt_unit_enable(*out_unit);
    if (err != ESP_OK) return err;
    err = pcnt_unit_clear_count(*out_unit);
    if (err != ESP_OK) return err;
    err = pcnt_unit_start(*out_unit);
    if (err != ESP_OK) return err;

    return ESP_OK;
}

esp_err_t bsp_encoder_init(void) {
    ESP_LOGI(TAG, "Initializing PCNT encoders...");

    // Left Encoder: GPIO 20 (A), GPIO 21 (B)
    esp_err_t err = init_single_pcnt_unit(PIN_ENC_L_A, PIN_ENC_L_B,
                                          &s_pcnt_unit_left,
                                          &s_pcnt_chan_left_a,
                                          &s_pcnt_chan_left_b);
    if (err != ESP_OK) return err;

    // Right Encoder: GPIO 18 (A), GPIO 19 (B)
    err = init_single_pcnt_unit(PIN_ENC_R_A, PIN_ENC_R_B,
                                &s_pcnt_unit_right,
                                &s_pcnt_chan_right_a,
                                &s_pcnt_chan_right_b);
    if (err != ESP_OK) return err;

    bsp_encoder_reset();
    ESP_LOGI(TAG, "PCNT encoders initialized successfully.");
    return ESP_OK;
}

void bsp_encoder_read(int32_t *left_ticks, int32_t *right_ticks) {
    if (!s_pcnt_unit_left || !s_pcnt_unit_right) {
        if (left_ticks) *left_ticks = 0;
        if (right_ticks) *right_ticks = 0;
        return;
    }

    int hw_left = 0;
    int hw_right = 0;
    pcnt_unit_get_count(s_pcnt_unit_left, &hw_left);
    pcnt_unit_get_count(s_pcnt_unit_right, &hw_right);

    int delta_left = hw_left - s_prev_hw_left;
    int delta_right = hw_right - s_prev_hw_right;

    s_prev_hw_left = hw_left;
    s_prev_hw_right = hw_right;

    s_accum_left_ticks += delta_left;
    s_accum_right_ticks += delta_right;

    // Software polarity normalization: Forward rotation = Positive (+) counts
    if (left_ticks)  *left_ticks = s_accum_left_ticks;
    if (right_ticks) *right_ticks = -s_accum_right_ticks; // Negated in software to match Left
}

void bsp_encoder_reset(void) {
    s_accum_left_ticks = 0;
    s_accum_right_ticks = 0;
    s_prev_hw_left = 0;
    s_prev_hw_right = 0;

    if (s_pcnt_unit_left) pcnt_unit_clear_count(s_pcnt_unit_left);
    if (s_pcnt_unit_right) pcnt_unit_clear_count(s_pcnt_unit_right);
}
