#include <stdio.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"
#include "config.h"
#include "mcpwm_motor.h"
#include "pcnt_encoder.h"

static const char *TAG = "POWER_DIAG";

static adc_oneshot_unit_handle_t s_adc_handle = NULL;

static void init_battery_adc(void) {
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT_1,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &s_adc_handle));

    adc_oneshot_chan_cfg_t chan_config = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = ADC_ATTEN_DB_12, // Measure up to ~3.1V on GPIO 1
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc_handle, ADC_CHANNEL_0, &chan_config));
}

static float read_battery_voltage(void) {
    int raw = 0;
    adc_oneshot_read(s_adc_handle, ADC_CHANNEL_0, &raw);
    // Pin voltage = (raw / 4095) * 3.1V. Battery voltage = pin voltage * divider ratio (5.215686)
    float pin_volts = ((float)raw / 4095.0f) * 3.1f;
    return pin_volts * 5.215686f;
}

void app_main(void) {
    ESP_LOGI(TAG, "==================================================");
    ESP_LOGI(TAG, " SBR Step 3.2: Battery & Motor Power Diagnostics");
    ESP_LOGI(TAG, "==================================================");

    init_battery_adc();
    ESP_ERROR_CHECK(bsp_motor_init());
    ESP_ERROR_CHECK(bsp_encoder_init());

    // 1. Log resting battery voltage
    float vbat_rest = read_battery_voltage();
    ESP_LOGI(TAG, ">>> RESTING BATTERY VOLTAGE: %.2f V <<<", (double)vbat_rest);

    ESP_LOGW(TAG, "Starting motor tests in 3 seconds (keep suspended)...");
    vTaskDelay(pdMS_TO_TICKS(3000));
    bsp_motor_set_enable(true);

    // ----------------------------------------------------
    // TEST 1: RIGHT MOTOR ONLY @ 60%
    // ----------------------------------------------------
    ESP_LOGI(TAG, "");
    ESP_LOGI(TAG, "--- [TEST 1] RIGHT MOTOR ONLY @ 60%% ---");
    bsp_encoder_reset();
    bsp_motor_set_duty(0.0f, 0.60f);

    for (int i = 0; i < 5; i++) {
        vTaskDelay(pdMS_TO_TICKS(200));
        int32_t left_ticks = 0, right_ticks = 0;
        bsp_encoder_read(&left_ticks, &right_ticks);
        float vbat = read_battery_voltage();
        ESP_LOGI(TAG, "  Right ON | Vbat: %.2f V | Left: %" PRId32 " | Right: %" PRId32,
                 (double)vbat, left_ticks, right_ticks);
    }
    bsp_motor_set_duty(0.0f, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(1500));

    // ----------------------------------------------------
    // TEST 2: LEFT MOTOR BREAK-IN (Ramping 60% to 80%)
    // ----------------------------------------------------
    ESP_LOGI(TAG, "");
    ESP_LOGI(TAG, "--- [TEST 2] LEFT MOTOR BREAK-IN (60%% -> 80%%) ---");
    float test_duties[] = {0.60f, 0.70f, 0.80f};

    for (int step = 0; step < 3; step++) {
        float duty = test_duties[step];
        ESP_LOGI(TAG, ">> Testing LEFT at %.0f%% Duty <<", duty * 100.0f);
        bsp_encoder_reset();
        bsp_motor_set_duty(duty, 0.0f);

        for (int i = 0; i < 5; i++) {
            vTaskDelay(pdMS_TO_TICKS(200));
            int32_t left_ticks = 0, right_ticks = 0;
            bsp_encoder_read(&left_ticks, &right_ticks);
            float vbat = read_battery_voltage();
            ESP_LOGI(TAG, "  Left ON  | Vbat: %.2f V | Left: %" PRId32 " | Right: %" PRId32,
                     (double)vbat, left_ticks, right_ticks);
        }
    }
    bsp_motor_set_duty(0.0f, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(1500));

    // ----------------------------------------------------
    // TEST 3: DUAL MOTORS @ 70%
    // ----------------------------------------------------
    ESP_LOGI(TAG, "");
    ESP_LOGI(TAG, "--- [TEST 3] DUAL MOTORS @ 70%% ---");
    bsp_encoder_reset();
    bsp_motor_set_duty(0.70f, 0.70f);

    for (int i = 0; i < 8; i++) {
        vTaskDelay(pdMS_TO_TICKS(200));
        int32_t left_ticks = 0, right_ticks = 0;
        bsp_encoder_read(&left_ticks, &right_ticks);
        float vbat = read_battery_voltage();
        ESP_LOGI(TAG, "  Dual ON  | Vbat: %.2f V | Left: %" PRId32 " | Right: %" PRId32,
                 (double)vbat, left_ticks, right_ticks);
    }

    bsp_motor_stop();
    ESP_LOGI(TAG, "");
    ESP_LOGI(TAG, "==================================================");
    ESP_LOGI(TAG, "Diagnostics finished. MOTORS DISABLED (STBY=LOW).");
    ESP_LOGI(TAG, "==================================================");

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
