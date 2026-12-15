#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "bsp/mcpwm_motor.h"
#include "bsp/pcnt_encoder.h"
#include "bsp/battery_adc.h"
#include "bsp/mpu6500_imu.h"
#include "control/state_estimator.h"

static const char *TAG = "MAIN_APP";

// Shared state between Core 0 (500 Hz fast loop) and Telemetry
static volatile robot_state_t g_robot_state;
static volatile float g_battery_volts = 0.0f;

/**
 * @brief Core 0: 500 Hz Hard Real-Time State Estimation Loop
 */
static void control_loop_task(void *pvParameters)
{
    ESP_LOGI(TAG, "Starting 500 Hz State Estimation Loop on Core %d", xPortGetCoreID());

    // Initialize state estimator configuration
    estimator_config_t est_cfg = {
        .wheel_radius_m = 0.0335f,
        .encoder_ticks_per_rev = 1320.0f,
        .comp_filter_gamma = 0.996f,
        .vel_filter_alpha = 0.1586f,
        .pitch_trim_rad = 0.0f,
        .gyro_pitch_sign = 1.0f
    };
    state_estimator_init(&est_cfg);

    int64_t last_time_us = esp_timer_get_time();
    const int64_t target_period_us = 2000; // 500 Hz = 2000 us

    mpu6500_data_t imu_raw;
    int32_t left_ticks = 0;
    int32_t right_ticks = 0;
    robot_state_t local_state;

    while (1) {
        int64_t now_us = esp_timer_get_time();
        int64_t dt_us = now_us - last_time_us;

        if (dt_us >= target_period_us) {
            float dt_s = (float)dt_us * 1e-6f;
            last_time_us = now_us;

            // 1. Read hardware sensors
            mpu6500_read_data(&imu_raw);
            pcnt_encoder_get_counts(&left_ticks, &right_ticks);

            // 2. Run state estimator (IMU complementary filter + EMA velocity filter)
            state_estimator_update(&imu_raw, left_ticks, right_ticks, dt_s, &local_state);

            // 3. Atomically publish state to shared telemetry
            g_robot_state = local_state;
        }

        // Yield CPU briefly to prevent watchdog trip while maintaining sub-millisecond precision
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

/**
 * @brief Core 1: Telemetry and Diagnostics Task (20 Hz)
 */
static void telemetry_task(void *pvParameters)
{
    ESP_LOGI(TAG, "Starting Telemetry Task on Core %d", xPortGetCoreID());

    int count = 0;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(50)); // 20 Hz output

        // Update battery reading once every 10 cycles (2 Hz)
        if (count++ % 10 == 0) {
            g_battery_volts = battery_adc_read_voltage();
        }

        robot_state_t st = g_robot_state;

        printf("STATE: x=%+6.3fm v=%+6.3fm/s | Pitch=%+6.2f deg (Rate=%+6.1f dps) | Enc=[L:%+5ld R:%+5ld] | Vbat=%.2fV dt=%.3fms\n",
               (double)st.x,
               (double)st.v,
               (double)st.pitch_deg,
               (double)st.theta_dot_deg,
               (long)st.left_ticks,
               (long)st.right_ticks,
               (double)g_battery_volts,
               (double)(st.dt * 1000.0f));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== Self-Balancing Robot: Step 3.4 State Estimation Bring-Up ===");

    // 1. Initialize Battery ADC
    ESP_ERROR_CHECK(battery_adc_init());

    // 2. Initialize MCPWM & Standby (STBY held LOW for safety)
    ESP_ERROR_CHECK(mcpwm_motor_init());
    ESP_ERROR_CHECK(mcpwm_motor_set_standby(false)); // Disabled for sensor fusion bench test

    // 3. Initialize Quadrature Encoders
    ESP_ERROR_CHECK(pcnt_encoder_init());
    pcnt_encoder_reset();

    // 4. Initialize MPU-6500 IMU over 400 kHz I2C
    ESP_ERROR_CHECK(mpu6500_init());

    // 5. Calibrate Gyroscope (robot must remain still on bench)
    ESP_LOGW(TAG, "Calibrating Gyroscope... Robot must be STILL on bench!");
    vTaskDelay(pdMS_TO_TICKS(1000));
    ESP_ERROR_CHECK(mpu6500_calibrate_gyro(500));
    ESP_LOGI(TAG, "Gyro calibration complete!");

    // 6. Launch 500 Hz Real-Time Control Task pinned to Core 0
    xTaskCreatePinnedToCore(
        control_loop_task,
        "control_500hz",
        4096,
        NULL,
        configMAX_PRIORITIES - 1, // Highest priority real-time task
        NULL,
        0 // Core 0
    );

    // 7. Launch Telemetry Task pinned to Core 1
    xTaskCreatePinnedToCore(
        telemetry_task,
        "telemetry_20hz",
        4096,
        NULL,
        5, // Low priority housekeeping
        NULL,
        1 // Core 1
    );
}
