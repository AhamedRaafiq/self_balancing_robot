#include "battery_adc.h"
#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

static const char *TAG = "BATTERY_ADC";

// Voltage divider: R1 = 21.5 kOhm, R2 = 5.1 kOhm -> K = (21.5 + 5.1) / 5.1 = 5.215686
#define BATTERY_DIVIDER_RATIO 5.215686f
#define BATTERY_ADC_CHANNEL   ADC_CHANNEL_0 // GPIO 1 on ESP32-S3

static adc_oneshot_unit_handle_t s_adc_handle = NULL;
static adc_cali_handle_t s_cali_handle = NULL;
static bool s_cali_enabled = false;

esp_err_t battery_adc_init(void)
{
    // 1. Initialize ADC Unit 1
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    esp_err_t ret = adc_oneshot_new_unit(&init_config, &s_adc_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize ADC unit: %s", esp_err_to_name(ret));
        return ret;
    }

    // 2. Configure ADC Channel 0 (GPIO 1) with 12-bit resolution and 12 dB attenuation
    adc_oneshot_chan_cfg_t chan_config = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ret = adc_oneshot_config_channel(s_adc_handle, BATTERY_ADC_CHANNEL, &chan_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure ADC channel: %s", esp_err_to_name(ret));
        return ret;
    }

    // 3. Linearity Calibration using Curve Fitting or Line Fitting
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cali_config = {
        .unit_id = ADC_UNIT_1,
        .chan = BATTERY_ADC_CHANNEL,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&cali_config, &s_cali_handle) == ESP_OK) {
        s_cali_enabled = true;
    }
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    adc_cali_line_fitting_config_t cali_config = {
        .unit_id = ADC_UNIT_1,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_line_fitting(&cali_config, &s_cali_handle) == ESP_OK) {
        s_cali_enabled = true;
    }
#endif

    ESP_LOGI(TAG, "Battery ADC initialized on GPIO 1 (calibrated=%s)", s_cali_enabled ? "YES" : "NO");
    return ESP_OK;
}

float battery_adc_read_voltage(void)
{
    if (s_adc_handle == NULL) {
        return 0.0f;
    }

    int raw = 0;
    esp_err_t ret = adc_oneshot_read(s_adc_handle, BATTERY_ADC_CHANNEL, &raw);
    if (ret != ESP_OK) {
        return 0.0f;
    }

    float pin_voltage_mv = 0.0f;
    if (s_cali_enabled) {
        int voltage_mv = 0;
        adc_cali_raw_to_voltage(s_cali_handle, raw, &voltage_mv);
        pin_voltage_mv = (float)voltage_mv;
    } else {
        // Fallback: 12-bit ADC with 12 dB atten ~ 3100 mV max range
        pin_voltage_mv = ((float)raw / 4095.0f) * 3100.0f;
    }

    float vbat = (pin_voltage_mv * 1e-3f) * BATTERY_DIVIDER_RATIO;
    return vbat;
}
