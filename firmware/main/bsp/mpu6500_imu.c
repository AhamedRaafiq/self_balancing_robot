#include "mpu6500_imu.h"
#include "config.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>

static const char *TAG = "BSP_IMU";

// Fallback pin definitions if not in config.h
#ifndef PIN_I2C_SDA
#define PIN_I2C_SDA          8
#endif

#ifndef PIN_I2C_SCL
#define PIN_I2C_SCL          9
#endif

// I2C Address and Clock Frequency
#define IMU_I2C_ADDR         0x68
#define I2C_FREQ_HZ          400000   // 400 kHz Fast-Mode

// MPU-6500 Register Map
#define REG_SMPLRT_DIV       0x19
#define REG_CONFIG           0x1A
#define REG_GYRO_CONFIG      0x1B
#define REG_ACCEL_CONFIG     0x1C
#define REG_ACCEL_XOUT_H     0x3B
#define REG_PWR_MGMT_1       0x6B
#define REG_WHO_AM_I         0x75

// Scaling constants
// Accel +/-4g: Sensitivity = 8192 LSB/g -> Scale = 1.0f / 8192.0f
#define ACCEL_SCALE_4G       0.0001220703125f

// Gyro +/-1000 dps: Sensitivity = 32.8 LSB/(deg/s) -> Scale = 1.0f / 32.8f
#define GYRO_SCALE_1000DPS   0.030487804878f

// Degrees to Radians conversion factor: pi / 180.0f
#define DEG_TO_RAD           0.017453292519943295f

static i2c_master_bus_handle_t s_i2c_bus = NULL;
static i2c_master_dev_handle_t s_imu_dev = NULL;
static imu_calibration_t s_calib = {0};

static esp_err_t write_reg(uint8_t reg, uint8_t data) {
    uint8_t buf[2] = {reg, data};
    return i2c_master_transmit(s_imu_dev, buf, sizeof(buf), pdMS_TO_TICKS(50));
}

static esp_err_t read_bytes(uint8_t reg, uint8_t *data, size_t len) {
    return i2c_master_transmit_receive(s_imu_dev, &reg, 1, data, len, pdMS_TO_TICKS(50));
}

esp_err_t bsp_imu_init(void) {
    ESP_LOGI(TAG, "Initializing I2C Master bus (SDA: GPIO %d, SCL: GPIO %d @ %d kHz)...",
             PIN_I2C_SDA, PIN_I2C_SCL, I2C_FREQ_HZ / 1000);

    // 1. Initialize I2C Master Bus
    i2c_master_bus_config_t bus_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_NUM_0,
        .scl_io_num = PIN_I2C_SCL,
        .sda_io_num = PIN_I2C_SDA,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&bus_config, &s_i2c_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create I2C master bus: %s", esp_err_to_name(err));
        return err;
    }

    // 2. Add MPU-6500 device at address 0x68
    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = IMU_I2C_ADDR,
        .scl_speed_hz = I2C_FREQ_HZ,
    };
    err = i2c_master_bus_add_device(s_i2c_bus, &dev_config, &s_imu_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to attach IMU device to I2C bus: %s", esp_err_to_name(err));
        return err;
    }

    // Short delay for sensor power-on reset
    vTaskDelay(pdMS_TO_TICKS(50));

    // 3. Verify WHO_AM_I register
    uint8_t who_am_i = 0;
    err = read_bytes(REG_WHO_AM_I, &who_am_i, 1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to communicate with MPU-6500 (NACK on address 0x%02X). Check wiring!", IMU_I2C_ADDR);
        return err;
    }

    ESP_LOGI(TAG, "MPU-6500 WHO_AM_I responded: 0x%02X", who_am_i);
    if (who_am_i != 0x70 && who_am_i != 0x68 && who_am_i != 0x71) {
        ESP_LOGW(TAG, "Unrecognized WHO_AM_I value (0x%02X). Continuing initialization...", who_am_i);
    }

    // 4. Reset & Wake sensor, Clock source = Auto-select best PLL
    err = write_reg(REG_PWR_MGMT_1, 0x01);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(10));

    // 5. Sample Rate Divider: SMPLRT_DIV = 0 (1 kHz internal sample rate)
    err = write_reg(REG_SMPLRT_DIV, 0x00);
    if (err != ESP_OK) return err;

    // 6. DLPF Config: Set DLPF_CFG = 3 (Bandwidth: Accel 44 Hz, Gyro 42 Hz, Delay < 4.8 ms)
    err = write_reg(REG_CONFIG, 0x03);
    if (err != ESP_OK) return err;

    // 7. Gyroscope Config: FS_SEL = 2 (+/-1000 deg/s)
    err = write_reg(REG_GYRO_CONFIG, 0x10);
    if (err != ESP_OK) return err;

    // 8. Accelerometer Config: AFS_SEL = 1 (+/-4g)
    err = write_reg(REG_ACCEL_CONFIG, 0x08);
    if (err != ESP_OK) return err;

    s_calib.is_calibrated = false;
    s_calib.bias_gx = 0.0f;
    s_calib.bias_gy = 0.0f;
    s_calib.bias_gz = 0.0f;

    ESP_LOGI(TAG, "MPU-6500 IMU successfully configured (+/-4g, +/-1000 dps, 42 Hz DLPF).");
    return ESP_OK;
}

esp_err_t bsp_imu_read_raw(imu_raw_data_t *raw) {
    if (!raw || !s_imu_dev) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t buf[14];
    esp_err_t err = read_bytes(REG_ACCEL_XOUT_H, buf, sizeof(buf));
    if (err != ESP_OK) {
        return err;
    }

    raw->accel_x = (int16_t)((buf[0] << 8)  | buf[1]);
    raw->accel_y = (int16_t)((buf[2] << 8)  | buf[3]);
    raw->accel_z = (int16_t)((buf[4] << 8)  | buf[5]);
    raw->temp    = (int16_t)((buf[6] << 8)  | buf[7]);
    raw->gyro_x  = (int16_t)((buf[8] << 8)  | buf[9]);
    raw->gyro_y  = (int16_t)((buf[10] << 8) | buf[11]);
    raw->gyro_z  = (int16_t)((buf[12] << 8) | buf[13]);

    return ESP_OK;
}

esp_err_t bsp_imu_read_scaled(imu_scaled_data_t *scaled) {
    if (!scaled) {
        return ESP_ERR_INVALID_ARG;
    }

    imu_raw_data_t raw;
    esp_err_t err = bsp_imu_read_raw(&raw);
    if (err != ESP_OK) {
        return err;
    }

    scaled->accel_x_g = (float)raw.accel_x * ACCEL_SCALE_4G;
    scaled->accel_y_g = (float)raw.accel_y * ACCEL_SCALE_4G;
    scaled->accel_z_g = (float)raw.accel_z * ACCEL_SCALE_4G;

    scaled->gyro_x_dps = ((float)raw.gyro_x * GYRO_SCALE_1000DPS) - s_calib.bias_gx;
    scaled->gyro_y_dps = ((float)raw.gyro_y * GYRO_SCALE_1000DPS) - s_calib.bias_gy;
    scaled->gyro_z_dps = ((float)raw.gyro_z * GYRO_SCALE_1000DPS) - s_calib.bias_gz;

    scaled->gyro_x_rads = scaled->gyro_x_dps * DEG_TO_RAD;
    scaled->gyro_y_rads = scaled->gyro_y_dps * DEG_TO_RAD;
    scaled->gyro_z_rads = scaled->gyro_z_dps * DEG_TO_RAD;

    scaled->temp_c = ((float)raw.temp / 333.87f) + 21.0f;

    return ESP_OK;
}

esp_err_t bsp_imu_calibrate_gyro(uint16_t num_samples) {
    if (num_samples == 0) {
        num_samples = 500;
    }

    ESP_LOGI(TAG, "Starting stationary Gyroscope calibration (%u samples)...", num_samples);
    ESP_LOGI(TAG, ">> KEEP ROBOT COMPLETELY STILL ON FLAT SURFACE <<");

    float sum_gx = 0.0f;
    float sum_gy = 0.0f;
    float sum_gz = 0.0f;

    s_calib.bias_gx = 0.0f;
    s_calib.bias_gy = 0.0f;
    s_calib.bias_gz = 0.0f;

    for (uint16_t i = 0; i < num_samples; i++) {
        imu_raw_data_t raw;
        esp_err_t err = bsp_imu_read_raw(&raw);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "I2C read failed during calibration at sample %u: %s", i, esp_err_to_name(err));
            return err;
        }

        sum_gx += (float)raw.gyro_x * GYRO_SCALE_1000DPS;
        sum_gy += (float)raw.gyro_y * GYRO_SCALE_1000DPS;
        sum_gz += (float)raw.gyro_z * GYRO_SCALE_1000DPS;

        vTaskDelay(pdMS_TO_TICKS(2));
    }

    s_calib.bias_gx = sum_gx / (float)num_samples;
    s_calib.bias_gy = sum_gy / (float)num_samples;
    s_calib.bias_gz = sum_gz / (float)num_samples;
    s_calib.is_calibrated = true;

    ESP_LOGI(TAG, "Gyroscope calibration complete!");
    ESP_LOGI(TAG, "  Offsets: Gx = %+.3f dps | Gy = %+.3f dps | Gz = %+.3f dps",
             (double)s_calib.bias_gx, (double)s_calib.bias_gy, (double)s_calib.bias_gz);

    return ESP_OK;
}

const imu_calibration_t *bsp_imu_get_calibration(void) {
    return &s_calib;
}
