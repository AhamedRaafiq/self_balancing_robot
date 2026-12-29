#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "bsp/mcpwm_motor.h"
#include "bsp/pcnt_encoder.h"
#include "bsp/mpu6500_imu.h"
#include "control/state_estimator.h"
#include "control/lqr_controller.h"
#include "comms/wifi_manager.h"
#include "comms/udp_telemetry.h"

static const char *TAG = "SBR_MAIN";

// Global trim calculated at boot
static float g_boot_pitch_trim_rad = 0.0f;

// Shared state between Core 0 (500 Hz control) and Core 1 (50 Hz telemetry)
static volatile robot_state_t g_state;
static volatile float g_duty_l = 0.0f;
static volatile float g_duty_r = 0.0f;
static volatile uint16_t g_actual_loop_hz = 500;
static volatile bool g_armed = false;
static volatile float g_target_vel = 0.0f;
static volatile float g_target_yaw = 0.0f;
static volatile bool g_user_motor_enable = true;

/**
 * @brief Core 0: 500 Hz Hard Real-Time Balance Control Loop
 */
static void control_task(void *pvParameters)
{
    ESP_LOGI(TAG, "Starting 500 Hz High-Precision Control Task on Core %d", xPortGetCoreID());

    estimator_config_t est_cfg = {
        .wheel_radius_m = 0.0335f,
        .encoder_ticks_per_rev = 1320.0f,
        .comp_filter_gamma = 0.995f,
        .vel_filter_alpha = 0.1586f,
        .pitch_trim_rad = g_boot_pitch_trim_rad, // Applied from 3s boot calibration
        .gyro_pitch_sign = 1.0f
    };
    state_estimator_init(&est_cfg);
    lqr_controller_init();

    const int64_t period_us = 2000; // Exact 500 Hz (2000 us)
    int64_t next_wake_us = esp_timer_get_time() + period_us;
    int64_t hz_timer_us = esp_timer_get_time();
    uint32_t loop_count = 0;

    mpu6500_data_t imu_raw;
    int32_t enc_l = 0;
    int32_t enc_r = 0;
    robot_state_t local_state;
    bool is_active = false;

    while (1) {
        // High-precision microsecond busy-wait / yield synchronization
        int64_t now_us = esp_timer_get_time();
        if (now_us < next_wake_us) {
            int64_t sleep_us = next_wake_us - now_us;
            if (sleep_us > 1200) {
                vTaskDelay(1); // Yield 1 tick if time permits
            }
            while (esp_timer_get_time() < next_wake_us) {
                // Microsecond precision spin-lock
            }
        }
        next_wake_us += period_us;
        loop_count++;

        // Measure actual loop frequency every 1 second
        now_us = esp_timer_get_time();
        if (now_us - hz_timer_us >= 1000000) {
            g_actual_loop_hz = (uint16_t)loop_count;
            loop_count = 0;
            hz_timer_us = now_us;
        }

        const float dt_s = 0.002f; // Guaranteed 2.0 ms

        // 1. Read hardware sensors
        mpu6500_read_data(&imu_raw);
        pcnt_encoder_get_counts(&enc_l, &enc_r);

        // 2. Sensor Fusion & State Estimation
        state_estimator_update(&imu_raw, enc_l, enc_r, dt_s, &local_state);

        // 3. Balance Controller with Continuous Deadband
        float base_duty = lqr_controller_compute(&local_state, g_target_vel, dt_s, &is_active);

        // 4. Differential steering (yaw control)
        float yaw_diff = g_target_yaw * 0.15f;
        float duty_l = base_duty - yaw_diff;
        float duty_r = base_duty + yaw_diff;

        // 5. Motor actuation & safety clamp
        if (is_active && g_user_motor_enable) {
            mcpwm_motor_set_standby(true);
            mcpwm_motor_set_speeds(duty_l, duty_r);
        } else {
            mcpwm_motor_brake();
            mcpwm_motor_set_standby(false);
            duty_l = 0.0f;
            duty_r = 0.0f;
            is_active = false;
        }

        // 6. Update shared telemetry state
        g_state = local_state;
        g_duty_l = duty_l;
        g_duty_r = duty_r;
        g_armed = is_active;
    }
}

/**
 * @brief Core 1: 50 Hz UDP Telemetry and Command Task
 */
static void comms_task(void *pvParameters)
{
    ESP_LOGI(TAG, "Starting 50 Hz Comms Task on Core %d", xPortGetCoreID());

    robot_telemetry_pkt_t telem_pkt;
    robot_command_pkt_t cmd_pkt;
    uint32_t print_divider = 0;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(20)); // 50 Hz (20 ms)

        // Snapshot state
        robot_state_t st = g_state;
        bool armed = g_armed;
        float dl = g_duty_l;
        float dr = g_duty_r;

        // Build telemetry packet
        telem_pkt.timestamp_ms = (uint32_t)(esp_timer_get_time() / 1000);
        telem_pkt.pitch_deg = st.pitch_deg;
        telem_pkt.gyro_dps = st.theta_dot_deg;
        telem_pkt.pos_m = st.x;
        telem_pkt.vel_mps = st.v;
        telem_pkt.duty_left = dl;
        telem_pkt.duty_right = dr;
        telem_pkt.loop_hz = g_actual_loop_hz;
        telem_pkt.armed = armed ? 1 : 0;
        telem_pkt.reserved = 0;

        // Broadcast to UDP port 9000
        udp_telemetry_send_packet(&telem_pkt);

        // Receive any incoming command
        if (udp_telemetry_receive_cmd(&cmd_pkt) == ESP_OK) {
            g_target_vel = cmd_pkt.target_vel_mps;
            g_target_yaw = cmd_pkt.target_yaw_dps;
            g_user_motor_enable = (cmd_pkt.enable_motors != 0);
        }

        // 2 Hz UART Console Diagnostic
        if (++print_divider >= 25) {
            print_divider = 0;
            printf("[%s] Pitch=%+5.1f° (Rate=%+5.1f°/s) | Vel=%+5.2fm/s | Duty=[%+4.0f%%, %+4.0f%%] | Loop=%dHz\n",
                   armed ? "ARMED" : "SAFE ",
                   (double)st.pitch_deg,
                   (double)st.theta_dot_deg,
                   (double)st.v,
                   (double)dl,
                   (double)dr,
                   (int)g_actual_loop_hz);
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "==================================================");
    ESP_LOGI(TAG, "  SBR Step 3.5: LQR Balance & Wi-Fi UDP Telemetry ");
    ESP_LOGI(TAG, "==================================================");

    // 1. Initialize Motors (STBY held LOW for safety)
    ESP_ERROR_CHECK(mcpwm_motor_init());
    ESP_ERROR_CHECK(mcpwm_motor_set_standby(false));

    // 2. Initialize Quadrature Encoders
    ESP_ERROR_CHECK(pcnt_encoder_init());
    pcnt_encoder_reset();

    // 3. Initialize MPU-6500 IMU over 400 kHz I2C
    ESP_ERROR_CHECK(mpu6500_init());

    // 4. Comprehensive 3.0s Boot Calibration (Robot in target upright zero position)
    ESP_LOGW(TAG, "Hold robot steady in target upright balance position for 3.0s calibration...");
    vTaskDelay(pdMS_TO_TICKS(500));
    ESP_ERROR_CHECK(mpu6500_calibrate_3s(&g_boot_pitch_trim_rad));

    // 5. Initialize Wi-Fi SoftAP ("ESP_WiFi_RFQ") and UDP Telemetry
    ESP_ERROR_CHECK(wifi_manager_init_softap());
    ESP_ERROR_CHECK(udp_telemetry_init());

    // 6. Launch 500 Hz Real-Time Control Task on Core 0
    xTaskCreatePinnedToCore(
        control_task,
        "ctrl_500hz",
        8192,
        NULL,
        configMAX_PRIORITIES - 1,
        NULL,
        0
    );

    // 7. Launch 50 Hz UDP Comms Task on Core 1
    xTaskCreatePinnedToCore(
        comms_task,
        "comms_50hz",
        8192,
        NULL,
        5,
        NULL,
        1
    );

    ESP_LOGI(TAG, "System initialization complete. Awaiting upright arming...");
}
