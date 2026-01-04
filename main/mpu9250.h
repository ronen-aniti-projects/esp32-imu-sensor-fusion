#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "driver/i2c.h"
#include "esp_err.h"

typedef struct {
    float accel_g[3];
    float gyro_dps[3];
    float mag_uT[3];
    bool mag_valid;
    int16_t temp_raw;
} imu_data_t;

typedef struct {
    i2c_port_t port;
    uint8_t addr;
} mpu9250_t;

esp_err_t mpu9250_init(mpu9250_t *dev, i2c_port_t port, uint8_t addr);
esp_err_t mpu9250_read(mpu9250_t *dev, imu_data_t *out);
