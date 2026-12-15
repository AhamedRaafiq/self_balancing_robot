#include "pcnt_encoder.h"
#include "driver/pulse_cnt.h"
#include "esp_log.h"

static const char *TAG = "PCNT_ENCODER";

#define PIN_ENC_R_A 18
#define PIN_ENC_R_B 19
#define PIN_ENC_L_A 20
#define PIN_ENC_L_B 21

#define PCNT_HIGH_LIMIT 20000
#define PCNT_LOW_LIMIT -20000

static pcnt_unit_handle_t s_pcnt_right = NULL;
static pcnt_unit_handle_t s_pcnt_left = NULL;
static int32_t s_accum_right_ticks = 0;
static int32_t s_accum_left_ticks = 0;

static bool IRAM_ATTR right_reach_event(pcnt_unit_handle_t unit, const pcnt_watch_event_data_t *edata, void *user_ctx)
{
    if (edata->watch_point_value == PCNT_HIGH_LIMIT) {
        s_accum_right_ticks += PCNT_HIGH_LIMIT;
    } else if (edata->watch_point_value == PCNT_LOW_LIMIT) {
        s_accum_right_ticks += PCNT_LOW_LIMIT;
    }
    return false;
}

static bool IRAM_ATTR left_reach_event(pcnt_unit_handle_t unit, const pcnt_watch_event_data_t *edata, void *user_ctx)
{
    if (edata->watch_point_value == PCNT_HIGH_LIMIT) {
        s_accum_left_ticks += PCNT_HIGH_LIMIT;
    } else if (edata->watch_point_value == PCNT_LOW_LIMIT) {
        s_accum_left_ticks += PCNT_LOW_LIMIT;
    }
    return false;
}

static esp_err_t setup_unit(int pin_a, int pin_b, pcnt_unit_handle_t *unit_out, pcnt_watch_cb_t cb)
{
    pcnt_unit_config_t unit_config = {
        .high_limit = PCNT_HIGH_LIMIT,
        .low_limit = PCNT_LOW_LIMIT,
        .flags.accum_count = true,
    };
    esp_err_t ret = pcnt_new_unit(&unit_config, unit_out);
    if (ret != ESP_OK) return ret;

    pcnt_glitch_filter_config_t filter_config = {
        .max_glitch_ns = 1000,
    };
    pcnt_unit_set_glitch_filter(*unit_out, &filter_config);

    pcnt_chan_config_t chan_a_cfg = {.edge_gpio_num = pin_a, .level_gpio_num = pin_b};
    pcnt_channel_handle_t chan_a = NULL;
    ret = pcnt_new_channel(*unit_out, &chan_a_cfg, &chan_a);
    if (ret != ESP_OK) return ret;

    pcnt_chan_config_t chan_b_cfg = {.edge_gpio_num = pin_b, .level_gpio_num = pin_a};
    pcnt_channel_handle_t chan_b = NULL;
    ret = pcnt_new_channel(*unit_out, &chan_b_cfg, &chan_b);
    if (ret != ESP_OK) return ret;

    pcnt_channel_set_edge_action(chan_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    pcnt_channel_set_level_action(chan_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

    pcnt_channel_set_edge_action(chan_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    pcnt_channel_set_level_action(chan_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

    int watch_points[] = {PCNT_LOW_LIMIT, PCNT_HIGH_LIMIT};
    for (int i = 0; i < 2; i++) {
        pcnt_unit_add_watch_point(*unit_out, watch_points[i]);
    }

    pcnt_event_callbacks_t cbs = {.on_reach = cb};
    pcnt_unit_register_event_callbacks(*unit_out, &cbs, NULL);
    pcnt_unit_enable(*unit_out);
    pcnt_unit_clear_count(*unit_out);
    pcnt_unit_start(*unit_out);

    return ESP_OK;
}

esp_err_t pcnt_encoder_init(void)
{
    s_accum_right_ticks = 0;
    s_accum_left_ticks = 0;

    esp_err_t ret = setup_unit(PIN_ENC_R_A, PIN_ENC_R_B, &s_pcnt_right, right_reach_event);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Right PCNT init failed");
        return ret;
    }

    ret = setup_unit(PIN_ENC_L_A, PIN_ENC_L_B, &s_pcnt_left, left_reach_event);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Left PCNT init failed");
        return ret;
    }

    ESP_LOGI(TAG, "PCNT 4x Quadrature Encoders initialized on GPIO 18/19 and 20/21");
    return ESP_OK;
}

esp_err_t pcnt_encoder_get_counts(int32_t *left_ticks, int32_t *right_ticks)
{
    if (s_pcnt_left == NULL || s_pcnt_right == NULL) return ESP_ERR_INVALID_STATE;

    int right_val = 0;
    int left_val = 0;
    pcnt_unit_get_count(s_pcnt_right, &right_val);
    pcnt_unit_get_count(s_pcnt_left, &left_val);

    if (left_ticks) {
        *left_ticks = s_accum_left_ticks + left_val;
    }
    if (right_ticks) {
        // Mirrored mounting: invert right encoder sign in software
        *right_ticks = -(s_accum_right_ticks + right_val);
    }
    return ESP_OK;
}

void pcnt_encoder_reset(void)
{
    if (s_pcnt_left) pcnt_unit_clear_count(s_pcnt_left);
    if (s_pcnt_right) pcnt_unit_clear_count(s_pcnt_right);
    s_accum_left_ticks = 0;
    s_accum_right_ticks = 0;
}
