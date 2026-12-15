#include <stdio.h>
#include <inttypes.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"
#include "config.h"
#include "mcpwm_motor.h"
#include "pcnt_encoder.h"
#include "mpu6500_imu.h"

static const char *TAG = "STEP_3_3_IMU";

static adc_oneshot_unit_handle_t s_adc_handle = NULL;

static void init_battery_adc(void) {
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT_1,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &s_adc_handle));

    adc_oneshot_chan_cfg_t chan_config = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = ADC_ATTEN_DB_12,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc_handle, ADC_CHANNEL_0, &chan_config));
}

static float read_battery_voltage(void) {
    int raw = 0;
    adc_oneshot_read(s_adc_handle, ADC_CHANNEL_0, &raw);
    float pin_volts = ((float)raw / 4095.0f) * 3.1f;
    return pin_volts * 5.215686f;
}

void app_main(void) {
    ESP_LOGI(TAG, "==================================================");
    ESP_LOGI(TAG, "  SBR Step 3.3: MPU-6500 I2C IMU Bring-Up & Test");
    ESP_LOGI(TAG, "==================================================");

    init_battery_adc();
    ESP_ERROR_CHECK(bsp_motor_init());   // STBY held safely LOW
    ESP_ERROR_CHECK(bsp_encoder_init());
    ESP_ERROR_CHECK(bsp_imu_init());     // 400 kHz I2C initialization

    float vbat = read_battery_voltage();
    ESP_LOGI(TAG, "Battery Voltage: %.2f V", (double)vbat);

    ESP_LOGW(TAG, "--------------------------------------------------");
    ESP_LOGW(TAG, "KEEP THE ROBOT COMPLETELY STILL ON YOUR DESK!");
    ESP_LOGW(TAG, "Gyroscope bias calibration starts in 2 seconds...");
    ESP_LOGW(TAG, "--------------------------------------------------");
    vTaskDelay(pdMS_TO_TICKS(2000));

    // Perform 500-sample stationary calibration
    ESP_ERROR_CHECK(bsp_imu_calibrate_gyro(500));

    ESP_LOGI(TAG, "");
    ESP_LOGI(TAG, "==================================================");
    ESP_LOGI(TAG, "LIVE IMU TELEMETRY (10 Hz for 20 seconds)");
    ESP_LOGI(TAG, "Try gently tilting the robot forward/backward!");
    ESP_LOGI(TAG, "==================================================");

    for (int i = 0; i < 200; i++) {
        imu_scaled_data_t imu;
        esp_err_t err = bsp_imu_read_scaled(&imu);
        if (err == ESP_OK) {
            // Compute pitch angle from accelerometer vector (in degrees)
            // Pitch angle = atan2(accel_x, sqrt(accel_y^2 + accel_z^2)) * (180 / PI)
            float pitch_accel_deg = atan2f(imu.accel_x_g,
                                           sqrtf(imu.accel_y_g * imu.accel_y_g + imu.accel_z_g * imu.accel_z_g)) * (180.0f / M_PI);

            ESP_LOGI(TAG, "[#%3d] Acc[g]: (%+5.2f, %+5.2f, %+5.2f) | Gyr[dps]: (%+6.1f, %+6.1f, %+6.1f) | Pitch: %+5.1f deg | Temp: %.1f C",
                     i + 1,
                     (double)imu.accel_x_g, (double)imu.accel_y_g, (double)imu.accel_z_g,
                     (double)imu.gyro_x_dps, (double)imu.gyro_y_dps, (double)imu.gyro_z_dps,
                     (double)pitch_accel_deg,
                     (double)imu.temp_c);
        } else {
            ESP_LOGE(TAG, "Failed to read IMU sample: %s", esp_err_to_name(err));
        }

        vTaskDelay(pdMS_TO_TICKS(100)); // 100 ms = 10 Hz
    }

    ESP_LOGI(TAG, "==================================================");
    ESP_LOGI(TAG, "Step 3.3 IMU verification test complete.");
    ESP_LOGI(TAG, "==================================================");

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
