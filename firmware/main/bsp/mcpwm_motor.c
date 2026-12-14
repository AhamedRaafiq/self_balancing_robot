#include "mcpwm_motor.h"
#include "config.h"
#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"
#include "esp_log.h"
#include <math.h>

static const char *TAG = "BSP_MOTOR";

static mcpwm_timer_handle_t timer = NULL;
static mcpwm_oper_handle_t oper_left = NULL;
static mcpwm_oper_handle_t oper_right = NULL;
static mcpwm_cmpr_handle_t cmpr_left = NULL;
static mcpwm_cmpr_handle_t cmpr_right = NULL;
static mcpwm_gen_handle_t gen_left = NULL;
static mcpwm_gen_handle_t gen_right = NULL;

static bool s_is_enabled = false;

esp_err_t bsp_motor_init(void) {
    ESP_LOGI(TAG, "Initializing MCPWM motor driver (20 kHz PWM)...");

    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << PIN_MOTOR_STBY) |
                        (1ULL << PIN_MOTOR_R_IN1) |
                        (1ULL << PIN_MOTOR_R_IN2) |
                        (1ULL << PIN_MOTOR_L_IN1) |
                        (1ULL << PIN_MOTOR_L_IN2),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&io_conf);
    if (err != ESP_OK) return err;

    gpio_set_level(PIN_MOTOR_STBY, 0);
    gpio_set_level(PIN_MOTOR_R_IN1, 0);
    gpio_set_level(PIN_MOTOR_R_IN2, 0);
    gpio_set_level(PIN_MOTOR_L_IN1, 0);
    gpio_set_level(PIN_MOTOR_L_IN2, 0);

    mcpwm_timer_config_t timer_conf = {
        .group_id = 0,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = 1000000, // 1 MHz resolution
        .period_ticks = 50,       // 20 kHz PWM frequency
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
    };
    err = mcpwm_new_timer(&timer_conf, &timer);
    if (err != ESP_OK) return err;

    mcpwm_operator_config_t oper_conf = {.group_id = 0};
    err = mcpwm_new_operator(&oper_conf, &oper_left);
    if (err != ESP_OK) return err;
    err = mcpwm_new_operator(&oper_conf, &oper_right);
    if (err != ESP_OK) return err;

    err = mcpwm_operator_connect_timer(oper_left, timer);
    if (err != ESP_OK) return err;
    err = mcpwm_operator_connect_timer(oper_right, timer);
    if (err != ESP_OK) return err;

    mcpwm_comparator_config_t cmpr_conf = {
        .flags.update_cmp_on_tez = true,
    };
    err = mcpwm_new_comparator(oper_left, &cmpr_conf, &cmpr_left);
    if (err != ESP_OK) return err;
    err = mcpwm_new_comparator(oper_right, &cmpr_conf, &cmpr_right);
    if (err != ESP_OK) return err;

    mcpwm_comparator_set_compare_value(cmpr_left, 0);
    mcpwm_comparator_set_compare_value(cmpr_right, 0);

    mcpwm_generator_config_t gen_conf_right = {.gen_gpio_num = PIN_MOTOR_R_PWM};
    err = mcpwm_new_generator(oper_right, &gen_conf_right, &gen_right);
    if (err != ESP_OK) return err;

    mcpwm_generator_config_t gen_conf_left = {.gen_gpio_num = PIN_MOTOR_L_PWM};
    err = mcpwm_new_generator(oper_left, &gen_conf_left, &gen_left);
    if (err != ESP_OK) return err;

    err = mcpwm_generator_set_action_on_timer_event(
        gen_left,
        MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH));
    if (err != ESP_OK) return err;

    err = mcpwm_generator_set_action_on_compare_event(
        gen_left,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, cmpr_left, MCPWM_GEN_ACTION_LOW));
    if (err != ESP_OK) return err;

    err = mcpwm_generator_set_action_on_timer_event(
        gen_right,
        MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH));
    if (err != ESP_OK) return err;

    err = mcpwm_generator_set_action_on_compare_event(
        gen_right,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, cmpr_right, MCPWM_GEN_ACTION_LOW));
    if (err != ESP_OK) return err;

    err = mcpwm_timer_enable(timer);
    if (err != ESP_OK) return err;
    err = mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP);
    if (err != ESP_OK) return err;

    s_is_enabled = false;
    ESP_LOGI(TAG, "MCPWM motor driver initialized successfully (STBY=LOW).");
    return ESP_OK;
}

void bsp_motor_set_enable(bool enable) {
    s_is_enabled = enable;
    gpio_set_level(PIN_MOTOR_STBY, enable ? 1 : 0);
    if (!enable) {
        mcpwm_comparator_set_compare_value(cmpr_left, 0);
        mcpwm_comparator_set_compare_value(cmpr_right, 0);
        gpio_set_level(PIN_MOTOR_R_IN1, 0);
        gpio_set_level(PIN_MOTOR_R_IN2, 0);
        gpio_set_level(PIN_MOTOR_L_IN1, 0);
        gpio_set_level(PIN_MOTOR_L_IN2, 0);
    }
}

void bsp_motor_set_duty(float left_duty, float right_duty) {
    if (!s_is_enabled) {
        return;
    }

    // Clamp duty to [-1.0f, +1.0f]
    if (left_duty > 1.0f) left_duty = 1.0f;
    if (left_duty < -1.0f) left_duty = -1.0f;
    if (right_duty > 1.0f) right_duty = 1.0f;
    if (right_duty < -1.0f) right_duty = -1.0f;

    // LEFT MOTOR: Mirrored polarity for chassis forward
    // Positive duty = Forward (L_IN1=0, L_IN2=1)
    // Negative duty = Reverse (L_IN1=1, L_IN2=0)
    if (left_duty > 0.001f) {
        gpio_set_level(PIN_MOTOR_L_IN1, 0);
        gpio_set_level(PIN_MOTOR_L_IN2, 1);
    } else if (left_duty < -0.001f) {
        gpio_set_level(PIN_MOTOR_L_IN1, 1);
        gpio_set_level(PIN_MOTOR_L_IN2, 0);
    } else {
        gpio_set_level(PIN_MOTOR_L_IN1, 0);
        gpio_set_level(PIN_MOTOR_L_IN2, 0);
    }

    // RIGHT MOTOR: Standard polarity for chassis forward
    // Positive duty = Forward (R_IN1=1, R_IN2=0)
    // Negative duty = Reverse (R_IN1=0, R_IN2=1)
    if (right_duty > 0.001f) {
        gpio_set_level(PIN_MOTOR_R_IN1, 1);
        gpio_set_level(PIN_MOTOR_R_IN2, 0);
    } else if (right_duty < -0.001f) {
        gpio_set_level(PIN_MOTOR_R_IN1, 0);
        gpio_set_level(PIN_MOTOR_R_IN2, 1);
    } else {
        gpio_set_level(PIN_MOTOR_R_IN1, 0);
        gpio_set_level(PIN_MOTOR_R_IN2, 0);
    }

    uint32_t left_ticks = (uint32_t)(fabsf(left_duty) * 50.0f);
    uint32_t right_ticks = (uint32_t)(fabsf(right_duty) * 50.0f);

    if (left_ticks > 50) left_ticks = 50;
    if (right_ticks > 50) right_ticks = 50;

    mcpwm_comparator_set_compare_value(cmpr_left, left_ticks);
    mcpwm_comparator_set_compare_value(cmpr_right, right_ticks);
}

void bsp_motor_stop(void) {
    bsp_motor_set_enable(false);
}
