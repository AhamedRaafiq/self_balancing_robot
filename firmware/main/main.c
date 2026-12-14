/*
 * SBR Firmware - Phase 3 Step 3.1 (Scaffolding Bring-Up)
 * MOTORS ARE DISABLED in this step.
 */
#include <stdio.h>
#include <stdint.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_idf_version.h"
#include "esp_heap_caps.h"

#include "sdkconfig.h"
#include "config.h"
#include "lqr_gains.h"

static const char *TAG = "sbr";

/* Core 0 probe: future home of the 500 Hz control loop */
static void rt_timing_probe_task(void *arg)
{
    (void)arg;
    const TickType_t period = pdMS_TO_TICKS(RT_PROBE_PERIOD_MS);
    TickType_t last_wake    = xTaskGetTickCount();

    float    fpu_sink  = 0.0f;
    int64_t  t_last    = esp_timer_get_time();
    uint32_t n         = 0;
    int32_t  dt_min_us = INT32_MAX;
    int32_t  dt_max_us = INT32_MIN;
    int64_t  dt_sum_us = 0;

    ESP_LOGI(TAG, "V3/V7 | Core %d | rt_timing_probe started (%d ms period)",
             xPortGetCoreID(), RT_PROBE_PERIOD_MS);

    for (;;) {
        vTaskDelayUntil(&last_wake, period);

        /* Test single-precision FPU hardware math */
        fpu_sink += sinf((float)n * 0.001f) * 0.5f + cosf((float)n * 0.0007f) * 0.25f;

        /* Measure execution timing statistics */
        int64_t t_now = esp_timer_get_time();
        int32_t dt    = (int32_t)(t_now - t_last);
        t_last = t_now;

        if (dt < dt_min_us) dt_min_us = dt;
        if (dt > dt_max_us) dt_max_us = dt;
        dt_sum_us += dt;
        ++n;

        if (n >= RT_PROBE_REPORT_N) {
            ESP_LOGI(TAG, "V7 | Core %d | probe: mean/min/max period = %ld / %ld / %ld us (fpu=%f)",
                     xPortGetCoreID(),
                     (long)(dt_sum_us / (int64_t)n),
                     (long)dt_min_us, (long)dt_max_us,
                     (double)fpu_sink);
            n = 0; dt_min_us = INT32_MAX; dt_max_us = INT32_MIN; dt_sum_us = 0;
        }
    }
}

/* Core 1 heartbeat: future home of the Wi-Fi telemetry task */
static void comms_heartbeat_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "V3 | Core %d | comms_heartbeat started (1000 ms period)", xPortGetCoreID());

    for (uint32_t i = 0; ; ++i) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        ESP_LOGI(TAG, "V6 | Core %d | hb=%lu  heap_internal=%u  heap_psram=%u",
                 xPortGetCoreID(), (unsigned long)i,
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "==========================================================");
    ESP_LOGI(TAG, "  SBR FIRMWARE - Phase 3 Step 3.1 (Scaffolding Bring-Up)");
    ESP_LOGI(TAG, "  MOTORS: disabled (STBY external pull-down, Hi-Z coast)");
    ESP_LOGI(TAG, "==========================================================");

    ESP_LOGI(TAG, "V1 | IDF %d.%d.%d | target=%s | cores=%d | cpu=%d MHz",
             ESP_IDF_VERSION_MAJOR, ESP_IDF_VERSION_MINOR, ESP_IDF_VERSION_PATCH,
             CONFIG_IDF_TARGET, configNUM_CORES, CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ);
    ESP_LOGI(TAG, "V2 | FreeRTOS tick=%d Hz | optimization=-O2 (PERF)",
             CONFIG_FREERTOS_HZ);

    ESP_LOGI(TAG, "V6 | PSRAM free     : %u bytes",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    ESP_LOGI(TAG, "   | Internal free  : %u bytes",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));

    ESP_LOGI(TAG, "V5 | LQR K = [%.6f, %.6f, %.6f, %.6f]",
             (double)LQR_GAIN_POS_X, (double)LQR_GAIN_VEL_X,
             (double)LQR_GAIN_PITCH_THETA, (double)LQR_GAIN_PITCH_RATE_DOT);
    ESP_LOGI(TAG, "   | Rw=%.4f m  l=%.6f m  m=%.3f kg  G=%.1f  Ra=%.1f ohm",
             (double)ROBOT_WHEEL_RADIUS_M, (double)ROBOT_AXLE_TO_COG_L_M,
             (double)ROBOT_TOTAL_MASS_KG, (double)MOTOR_GEAR_RATIO,
             (double)MOTOR_ARMATURE_RESISTANCE);
    ESP_LOGI(TAG, "   | Safety: cutoff=%.1f deg, traction clamp=+-%.2f N*m",
             (double)ROBOT_SAFETY_TILT_LIMIT_DEG, (double)TRACTION_LIMIT_NM);

    /* Launch Core 0 task (control domain) */
    xTaskCreatePinnedToCore(rt_timing_probe_task, "rt_probe",
                            STACK_CONTROL, NULL, PRIO_CONTROL,
                            NULL, CORE_ID_CONTROL);

    /* Launch Core 1 task (comms & housekeeping domain) */
    xTaskCreatePinnedToCore(comms_heartbeat_task, "comms_hb",
                            STACK_HOUSEKEEPING, NULL, PRIO_HOUSEKEEPING,
                            NULL, CORE_ID_COMMS);

    ESP_LOGI(TAG, "Task spawn complete. Core 0 = control domain, Core 1 = comms domain.");
}
