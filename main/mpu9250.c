#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "mpu9250.h"

#define MPU_REG_WHO_AM_I 0x75
#define MPU_REG_PWR_MGMT_1 0x6B
#define MPU_REG_CONFIG 0x1A
#define MPU_REG_SMPLRT_DIV 0x19
#define MPU_REG_GYRO_CONFIG 0x1B
#define MPU_REG_ACCEL_CONFIG 0x1C
#define MPU_REG_INT_PIN_CFG 0x37
#define MPU_REG_ACCEL_XOUT_H 0x3B
#define MPU_REG_USER_CTRL 0x6A

#define AK8963_I2C_ADDR 0x0C
#define AK8963_REG_WHO_AM_I 0x00
#define AK8963_REG_ST1 0x02
#define AK8963_REG_HXL 0x03
#define AK8963_REG_CNTL1 0x0A
#define AK8963_REG_ST2 0x09

#define I2C_TIMEOUT_MS 50
#define ACCEL_SCALE_LSB_PER_G 16384.0f
#define GYRO_SCALE_LSB_PER_DPS 131.0f
#define MAG_SCALE_UT_PER_LSB 0.15f

static const char *TAG = "mpu9250";

static esp_err_t i2c_write_byte(i2c_port_t port, uint8_t addr, uint8_t reg, uint8_t value)
{
    uint8_t buf[2] = {reg, value};
    return i2c_master_write_to_device(port, addr, buf, sizeof(buf),
                                      pdMS_TO_TICKS(I2C_TIMEOUT_MS));
}

static esp_err_t i2c_read_bytes(i2c_port_t port, uint8_t addr, uint8_t reg, uint8_t *data,
                                size_t len)
{
    return i2c_master_write_read_device(port, addr, &reg, 1, data, len,
                                        pdMS_TO_TICKS(I2C_TIMEOUT_MS));
}

static esp_err_t ak8963_write(i2c_port_t port, uint8_t reg, uint8_t value)
{
    return i2c_write_byte(port, AK8963_I2C_ADDR, reg, value);
}

static esp_err_t ak8963_read(i2c_port_t port, uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_read_bytes(port, AK8963_I2C_ADDR, reg, data, len);
}

esp_err_t mpu9250_init(mpu9250_t *dev, i2c_port_t port, uint8_t addr)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    dev->port = port;
    dev->addr = addr;

    ESP_ERROR_CHECK(i2c_write_byte(port, addr, MPU_REG_PWR_MGMT_1, 0x80));
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_ERROR_CHECK(i2c_write_byte(port, addr, MPU_REG_PWR_MGMT_1, 0x01));

    ESP_ERROR_CHECK(i2c_write_byte(port, addr, MPU_REG_CONFIG, 0x03));
    ESP_ERROR_CHECK(i2c_write_byte(port, addr, MPU_REG_SMPLRT_DIV, 0x04));
    ESP_ERROR_CHECK(i2c_write_byte(port, addr, MPU_REG_GYRO_CONFIG, 0x00));
    ESP_ERROR_CHECK(i2c_write_byte(port, addr, MPU_REG_ACCEL_CONFIG, 0x00));

    ESP_ERROR_CHECK(i2c_write_byte(port, addr, MPU_REG_USER_CTRL, 0x00));
    ESP_ERROR_CHECK(i2c_write_byte(port, addr, MPU_REG_INT_PIN_CFG, 0x02));

    uint8_t who_am_i = 0;
    esp_err_t err = i2c_read_bytes(port, addr, MPU_REG_WHO_AM_I, &who_am_i, 1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "MPU WHO_AM_I read failed");
        return err;
    }
    ESP_LOGI(TAG, "MPU WHO_AM_I=0x%02X", who_am_i);

    uint8_t mag_who = 0;
    err = ak8963_read(port, AK8963_REG_WHO_AM_I, &mag_who, 1);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "AK8963 WHO_AM_I=0x%02X", mag_who);
    } else {
        ESP_LOGW(TAG, "AK8963 not detected");
    }

    ak8963_write(port, AK8963_REG_CNTL1, 0x00);
    vTaskDelay(pdMS_TO_TICKS(10));
    ak8963_write(port, AK8963_REG_CNTL1, 0x16);
    vTaskDelay(pdMS_TO_TICKS(10));

    return ESP_OK;
}

esp_err_t mpu9250_read(mpu9250_t *dev, imu_data_t *out)
{
    if (dev == NULL || out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t raw[14] = {0};
    esp_err_t err = i2c_read_bytes(dev->port, dev->addr, MPU_REG_ACCEL_XOUT_H, raw,
                                   sizeof(raw));
    if (err != ESP_OK) {
        return err;
    }

    int16_t ax = (int16_t)((raw[0] << 8) | raw[1]);
    int16_t ay = (int16_t)((raw[2] << 8) | raw[3]);
    int16_t az = (int16_t)((raw[4] << 8) | raw[5]);
    out->temp_raw = (int16_t)((raw[6] << 8) | raw[7]);
    int16_t gx = (int16_t)((raw[8] << 8) | raw[9]);
    int16_t gy = (int16_t)((raw[10] << 8) | raw[11]);
    int16_t gz = (int16_t)((raw[12] << 8) | raw[13]);

    out->accel_g[0] = ax / ACCEL_SCALE_LSB_PER_G;
    out->accel_g[1] = ay / ACCEL_SCALE_LSB_PER_G;
    out->accel_g[2] = az / ACCEL_SCALE_LSB_PER_G;

    out->gyro_dps[0] = gx / GYRO_SCALE_LSB_PER_DPS;
    out->gyro_dps[1] = gy / GYRO_SCALE_LSB_PER_DPS;
    out->gyro_dps[2] = gz / GYRO_SCALE_LSB_PER_DPS;

    out->mag_valid = false;
    memset(out->mag_uT, 0, sizeof(out->mag_uT));

    uint8_t st1 = 0;
    err = ak8963_read(dev->port, AK8963_REG_ST1, &st1, 1);
    if (err == ESP_OK && (st1 & 0x01)) {
        uint8_t mag_raw[7] = {0};
        err = ak8963_read(dev->port, AK8963_REG_HXL, mag_raw, sizeof(mag_raw));
        if (err == ESP_OK && !(mag_raw[6] & 0x08)) {
            int16_t mx = (int16_t)((mag_raw[1] << 8) | mag_raw[0]);
            int16_t my = (int16_t)((mag_raw[3] << 8) | mag_raw[2]);
            int16_t mz = (int16_t)((mag_raw[5] << 8) | mag_raw[4]);

            out->mag_uT[0] = mx * MAG_SCALE_UT_PER_LSB;
            out->mag_uT[1] = my * MAG_SCALE_UT_PER_LSB;
            out->mag_uT[2] = mz * MAG_SCALE_UT_PER_LSB;
            out->mag_valid = true;
        }
    }

    return ESP_OK;
}
