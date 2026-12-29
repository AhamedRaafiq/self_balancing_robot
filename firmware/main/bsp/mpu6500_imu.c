#include "mpu6500_imu.h"
#include <string.h>
#include <math.h>
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "MPU6500_IMU";

#define IMU_I2C_ADDR       0x68
#define I2C_FREQ_HZ        400000
#define PIN_I2C_SDA        8
#define PIN_I2C_SCL        9

#define REG_SMPLRT_DIV     0x19
#define REG_CONFIG         0x1A
#define REG_GYRO_CONFIG    0x1B
#define REG_ACCEL_CONFIG   0x1C
#define REG_ACCEL_CONFIG2  0x1D
#define REG_INT_PIN_CFG    0x37
#define REG_ACCEL_XOUT_H   0x3B
#define REG_PWR_MGMT_1     0x6B
#define REG_WHO_AM_I       0x75

// Sensitivity scale factors for +-4G and +-500 dps
#define ACCEL_SCALE_4G     8192.0f
#define GYRO_SCALE_500DPS  65.5f

static i2c_master_bus_handle_t s_bus_handle = NULL;
static i2c_master_dev_handle_t s_dev_handle = NULL;
static float s_gyro_bias_dps[3] = {0.0f, 0.0f, 0.0f};

static esp_err_t i2c_write_reg(uint8_t reg_addr, uint8_t data)
{
    uint8_t buf[2] = {reg_addr, data};
    return i2c_master_transmit(s_dev_handle, buf, sizeof(buf), 100);
}

static esp_err_t i2c_read_bytes(uint8_t reg_addr, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(s_dev_handle, &reg_addr, 1, data, len, 100);
}

esp_err_t mpu6500_init(void)
{
    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    esp_err_t ret = i2c_new_master_bus(&bus_config, &s_bus_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create I2C bus: %s", esp_err_to_name(ret));
        return ret;
    }

    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = IMU_I2C_ADDR,
        .scl_speed_hz = I2C_FREQ_HZ,
    };

    ret = i2c_master_bus_add_device(s_bus_handle, &dev_config, &s_dev_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add I2C device: %s", esp_err_to_name(ret));
        return ret;
    }

    uint8_t whoami = 0;
    ret = i2c_read_bytes(REG_WHO_AM_I, &whoami, 1);
    if (ret != ESP_OK || (whoami != 0x70 && whoami != 0x68 && whoami != 0x71)) {
        ESP_LOGE(TAG, "MPU WHO_AM_I failed: 0x%02X (err: %s)", whoami, esp_err_to_name(ret));
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "MPU-6500 identified successfully! (WHO_AM_I = 0x%02X)", whoami);

    // Reset and wake up device
    i2c_write_reg(REG_PWR_MGMT_1, 0x80);
    vTaskDelay(pdMS_TO_TICKS(50));
    i2c_write_reg(REG_PWR_MGMT_1, 0x01); // Clock source = Auto select best available
    vTaskDelay(pdMS_TO_TICKS(10));

    // Sample rate = 1 kHz / (1 + 0) = 1 kHz (DLPF enabled)
    i2c_write_reg(REG_SMPLRT_DIV, 0x00);

    // DLPF Gyro: 41 Hz bandwidth, 5.9 ms delay
    i2c_write_reg(REG_CONFIG, 0x03);

    // Gyro Full Scale: +-500 dps
    i2c_write_reg(REG_GYRO_CONFIG, 0x08);

    // Accel Full Scale: +-4G
    i2c_write_reg(REG_ACCEL_CONFIG, 0x08);

    // Accel DLPF: 44.8 Hz bandwidth
    i2c_write_reg(REG_ACCEL_CONFIG2, 0x03);

    // Bypass multiplexer mode
    i2c_write_reg(REG_INT_PIN_CFG, 0x02);

    return ESP_OK;
}

esp_err_t mpu6500_calibrate_3s(float *out_pitch_trim_rad)
{
    const int samples = 1500; // 1500 samples * 2 ms = 3000 ms (3.0 seconds)
    float sum_gx = 0.0f, sum_gy = 0.0f, sum_gz = 0.0f;
    float sum_ax = 0.0f, sum_ay = 0.0f, sum_az = 0.0f;
    uint8_t raw[14];

    ESP_LOGI(TAG, "Starting 3.0s IMU Calibration (1500 samples)... KEEP ROBOT IN TARGET ZERO-BALANCE POSITION!");

    for (int i = 0; i < samples; i++) {
        esp_err_t ret = i2c_read_bytes(REG_ACCEL_XOUT_H, raw, 14);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "I2C error during calibration sample %d", i);
            return ret;
        }

        int16_t ax = (int16_t)((raw[0] << 8) | raw[1]);
        int16_t ay = (int16_t)((raw[2] << 8) | raw[3]);
        int16_t az = (int16_t)((raw[4] << 8) | raw[5]);
        int16_t gx = (int16_t)((raw[8] << 8) | raw[9]);
        int16_t gy = (int16_t)((raw[10] << 8) | raw[11]);
        int16_t gz = (int16_t)((raw[12] << 8) | raw[13]);

        sum_ax += (float)ax / ACCEL_SCALE_4G;
        sum_ay += (float)ay / ACCEL_SCALE_4G;
        sum_az += (float)az / ACCEL_SCALE_4G;

        sum_gx += (float)gx / GYRO_SCALE_500DPS;
        sum_gy += (float)gy / GYRO_SCALE_500DPS;
        sum_gz += (float)gz / GYRO_SCALE_500DPS;

        vTaskDelay(pdMS_TO_TICKS(2));
    }

    s_gyro_bias_dps[0] = sum_gx / (float)samples;
    s_gyro_bias_dps[1] = sum_gy / (float)samples;
    s_gyro_bias_dps[2] = sum_gz / (float)samples;

    float mean_ax = sum_ax / (float)samples;
    float mean_ay = sum_ay / (float)samples;
    float mean_az = sum_az / (float)samples;

    // Measured resting pitch angle relative to gravity
    float resting_pitch_rad = atan2f(mean_ax, sqrtf(mean_ay * mean_ay + mean_az * mean_az));

    if (out_pitch_trim_rad != NULL) {
        *out_pitch_trim_rad = resting_pitch_rad;
    }

    ESP_LOGI(TAG, "Calibration Complete (3.0s):");
    ESP_LOGI(TAG, "  -> Gyro Bias : X=%+6.3f dps, Y=%+6.3f dps, Z=%+6.3f dps",
             (double)s_gyro_bias_dps[0], (double)s_gyro_bias_dps[1], (double)s_gyro_bias_dps[2]);
    ESP_LOGI(TAG, "  -> Pitch Trim: %+6.3f deg (%+7.4f rad) [Zeroed Out]",
             (double)(resting_pitch_rad * 57.29578f), (double)resting_pitch_rad);

    return ESP_OK;
}

esp_err_t mpu6500_read_data(mpu6500_data_t *data)
{
    if (data == NULL) return ESP_ERR_INVALID_ARG;

    uint8_t raw[14];
    esp_err_t ret = i2c_read_bytes(REG_ACCEL_XOUT_H, raw, 14);
    if (ret != ESP_OK) return ret;

    int16_t ax = (int16_t)((raw[0] << 8) | raw[1]);
    int16_t ay = (int16_t)((raw[2] << 8) | raw[3]);
    int16_t az = (int16_t)((raw[4] << 8) | raw[5]);
    int16_t t  = (int16_t)((raw[6] << 8) | raw[7]);
    int16_t gx = (int16_t)((raw[8] << 8) | raw[9]);
    int16_t gy = (int16_t)((raw[10] << 8) | raw[11]);
    int16_t gz = (int16_t)((raw[12] << 8) | raw[13]);

    data->accel_g[0] = (float)ax / ACCEL_SCALE_4G;
    data->accel_g[1] = (float)ay / ACCEL_SCALE_4G;
    data->accel_g[2] = (float)az / ACCEL_SCALE_4G;

    data->gyro_dps[0] = ((float)gx / GYRO_SCALE_500DPS) - s_gyro_bias_dps[0];
    data->gyro_dps[1] = ((float)gy / GYRO_SCALE_500DPS) - s_gyro_bias_dps[1];
    data->gyro_dps[2] = ((float)gz / GYRO_SCALE_500DPS) - s_gyro_bias_dps[2];

    data->temp_c = ((float)t / 333.87f) + 21.0f;

    return ESP_OK;
}
