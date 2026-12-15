#include "mcpwm_motor.h"
#include <math.h>
#include "driver/mcpwm_prelude.h"
#include "driver/gpio.h"
#include "esp_log.h"

static const char *TAG = "MCPWM_MOTOR";

#define PIN_MOTOR_PWMA  4   // Right Motor PWM
#define PIN_MOTOR_AIN1  5   // Right Motor DIR1
#define PIN_MOTOR_AIN2  6   // Right Motor DIR2
#define PIN_MOTOR_STBY  7   // TB6612FNG Standby
#define PIN_MOTOR_BIN1  15  // Left Motor DIR1
#define PIN_MOTOR_BIN2  16  // Left Motor DIR2
#define PIN_MOTOR_PWMB  17  // Left Motor PWM

#define PWM_TIMER_RESOLUTION_HZ 20000000 // 20 MHz
#define PWM_FREQ_HZ             20000    // 20 kHz
#define PWM_PERIOD_TICKS        (PWM_TIMER_RESOLUTION_HZ / PWM_FREQ_HZ) // 1000 ticks

static mcpwm_timer_handle_t s_timer = NULL;
static mcpwm_oper_handle_t s_oper = NULL;
static mcpwm_cmpr_handle_t s_cmpr_right = NULL;
static mcpwm_cmpr_handle_t s_cmpr_left = NULL;
static mcpwm_gen_handle_t s_gen_right = NULL;
static mcpwm_gen_handle_t s_gen_left = NULL;

esp_err_t mcpwm_motor_init(void)
{
    // 1. Configure Direction and Standby GPIOs
    gpio_config_t dir_gpio_cfg = {
        .pin_bit_mask = (1ULL << PIN_MOTOR_AIN1) | (1ULL << PIN_MOTOR_AIN2) |
                        (1ULL << PIN_MOTOR_BIN1) | (1ULL << PIN_MOTOR_BIN2) |
                        (1ULL << PIN_MOTOR_STBY),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t ret = gpio_config(&dir_gpio_cfg);
    if (ret != ESP_OK) return ret;

    // Default: Standby Disabled (LOW)
    gpio_set_level(PIN_MOTOR_STBY, 0);
    gpio_set_level(PIN_MOTOR_AIN1, 0);
    gpio_set_level(PIN_MOTOR_AIN2, 0);
    gpio_set_level(PIN_MOTOR_BIN1, 0);
    gpio_set_level(PIN_MOTOR_BIN2, 0);

    // 2. Configure MCPWM Timer
    mcpwm_timer_config_t timer_config = {
        .group_id = 0,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = PWM_TIMER_RESOLUTION_HZ,
        .period_ticks = PWM_PERIOD_TICKS,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
    };
    ret = mcpwm_new_timer(&timer_config, &s_timer);
    if (ret != ESP_OK) return ret;

    // 3. Configure Operator
    mcpwm_operator_config_t oper_config = {.group_id = 0};
    ret = mcpwm_new_operator(&oper_config, &s_oper);
    if (ret != ESP_OK) return ret;
    ret = mcpwm_operator_connect_timer(s_oper, s_timer);
    if (ret != ESP_OK) return ret;

    // 4. Configure Comparators
    mcpwm_comparator_config_t cmpr_config = {.flags.update_cmp_on_tez = true};
    ret = mcpwm_new_comparator(s_oper, &cmpr_config, &s_cmpr_right);
    if (ret != ESP_OK) return ret;
    ret = mcpwm_new_comparator(s_oper, &cmpr_config, &s_cmpr_left);
    if (ret != ESP_OK) return ret;

    // 5. Configure Generators
    mcpwm_generator_config_t gen_r_cfg = {.gen_gpio_num = PIN_MOTOR_PWMA};
    ret = mcpwm_new_generator(s_oper, &gen_r_cfg, &s_gen_right);
    if (ret != ESP_OK) return ret;

    mcpwm_generator_config_t gen_l_cfg = {.gen_gpio_num = PIN_MOTOR_PWMB};
    ret = mcpwm_new_generator(s_oper, &gen_l_cfg, &s_gen_left);
    if (ret != ESP_OK) return ret;

    // Generator Actions
    mcpwm_generator_set_action_on_timer_event(s_gen_right,
        MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH));
    mcpwm_generator_set_action_on_compare_event(s_gen_right,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, s_cmpr_right, MCPWM_GEN_ACTION_LOW));

    mcpwm_generator_set_action_on_timer_event(s_gen_left,
        MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH));
    mcpwm_generator_set_action_on_compare_event(s_gen_left,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, s_cmpr_left, MCPWM_GEN_ACTION_LOW));

    // Zero initial PWM
    mcpwm_comparator_set_compare_value(s_cmpr_right, 0);
    mcpwm_comparator_set_compare_value(s_cmpr_left, 0);

    // Enable and start timer
    mcpwm_timer_enable(s_timer);
    mcpwm_timer_start_stop(s_timer, MCPWM_TIMER_START_NO_STOP);

    ESP_LOGI(TAG, "TB6612FNG MCPWM 20 kHz Driver initialized");
    return ESP_OK;
}

esp_err_t mcpwm_motor_set_standby(bool active)
{
    return gpio_set_level(PIN_MOTOR_STBY, active ? 1 : 0);
}

esp_err_t mcpwm_motor_set_speeds(float left_pct, float right_pct)
{
    // Clamp to -100.0% .. +100.0%
    if (left_pct > 100.0f) left_pct = 100.0f;
    if (left_pct < -100.0f) left_pct = -100.0f;
    if (right_pct > 100.0f) right_pct = 100.0f;
    if (right_pct < -100.0f) right_pct = -100.0f;

    // Left Motor Direction: BIN1=0, BIN2=1 for Forward
    if (left_pct > 0.1f) {
        gpio_set_level(PIN_MOTOR_BIN1, 0);
        gpio_set_level(PIN_MOTOR_BIN2, 1);
    } else if (left_pct < -0.1f) {
        gpio_set_level(PIN_MOTOR_BIN1, 1);
        gpio_set_level(PIN_MOTOR_BIN2, 0);
    } else {
        gpio_set_level(PIN_MOTOR_BIN1, 0);
        gpio_set_level(PIN_MOTOR_BIN2, 0);
    }

    // Right Motor Direction (Mirrored): AIN1=1, AIN2=0 for Forward
    if (right_pct > 0.1f) {
        gpio_set_level(PIN_MOTOR_AIN1, 1);
        gpio_set_level(PIN_MOTOR_AIN2, 0);
    } else if (right_pct < -0.1f) {
        gpio_set_level(PIN_MOTOR_AIN1, 0);
        gpio_set_level(PIN_MOTOR_AIN2, 1);
    } else {
        gpio_set_level(PIN_MOTOR_AIN1, 0);
        gpio_set_level(PIN_MOTOR_AIN2, 0);
    }

    uint32_t left_compare = (uint32_t)((fabsf(left_pct) / 100.0f) * (float)PWM_PERIOD_TICKS);
    uint32_t right_compare = (uint32_t)((fabsf(right_pct) / 100.0f) * (float)PWM_PERIOD_TICKS);

    mcpwm_comparator_set_compare_value(s_cmpr_left, left_compare);
    mcpwm_comparator_set_compare_value(s_cmpr_right, right_compare);

    return ESP_OK;
}

esp_err_t mcpwm_motor_brake(void)
{
    gpio_set_level(PIN_MOTOR_AIN1, 1);
    gpio_set_level(PIN_MOTOR_AIN2, 1);
    gpio_set_level(PIN_MOTOR_BIN1, 1);
    gpio_set_level(PIN_MOTOR_BIN2, 1);
    mcpwm_comparator_set_compare_value(s_cmpr_left, 0);
    mcpwm_comparator_set_compare_value(s_cmpr_right, 0);
    return ESP_OK;
}
