#include <math.h>
#include <stdio.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "driver/i2c.h"

#include "fusion.h"
#include "mpu9250.h"

#define I2C_PORT I2C_NUM_0
#define I2C_SDA_GPIO 21
#define I2C_SCL_GPIO 22
#define I2C_FREQ_HZ 400000
#define MPU_I2C_ADDR 0x68

#define SAMPLE_PERIOD_MS 10
#define LOG_EVERY_N_SAMPLES 10
#define IMU_QUEUE_DEPTH 16
#define ORIENT_QUEUE_DEPTH 8

static const char *TAG = "fusion_demo";

typedef struct {
    imu_data_t sample;
    int64_t timestamp_us;
} imu_queue_item_t;

typedef struct {
    float roll;
    float pitch;
    float yaw;
    int64_t timestamp_us;
} orient_queue_item_t;

static QueueHandle_t imu_queue;
static QueueHandle_t orient_queue;

static void i2c_master_init(void)
{
    i2c_config_t config = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_SDA_GPIO,
        .scl_io_num = I2C_SCL_GPIO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_FREQ_HZ,
    };

    ESP_ERROR_CHECK(i2c_param_config(I2C_PORT, &config));
    ESP_ERROR_CHECK(i2c_driver_install(I2C_PORT, config.mode, 0, 0, 0));
}

static float rad_to_deg(float radians)
{
    return radians * (180.0f / (float)M_PI);
}

static void imu_task(void *arg)
{
    mpu9250_t imu = {0};
    ESP_ERROR_CHECK(mpu9250_init(&imu, I2C_PORT, MPU_I2C_ADDR));

    while (true) {
        imu_queue_item_t item = {0};
        item.timestamp_us = esp_timer_get_time();
        esp_err_t err = mpu9250_read(&imu, &item.sample);
        if (err == ESP_OK) {
            xQueueSend(imu_queue, &item, 0);
        } else {
            ESP_LOGW(TAG, "IMU read failed: %s", esp_err_to_name(err));
        }

        vTaskDelay(pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
    }
}

static void fusion_task(void *arg)
{
    fusion_state_t fusion = {0};
    fusion_init(&fusion);

    int64_t last_us = esp_timer_get_time();

    while (true) {
        imu_queue_item_t item = {0};
        if (xQueueReceive(imu_queue, &item, portMAX_DELAY) == pdTRUE) {
            float dt = (item.timestamp_us - last_us) / 1000000.0f;
            if (dt <= 0.0f || dt > 0.1f) {
                dt = SAMPLE_PERIOD_MS / 1000.0f;
            }
            last_us = item.timestamp_us;

            fusion_update(&fusion, &item.sample, dt);

            orient_queue_item_t out = {
                .roll = fusion.roll,
                .pitch = fusion.pitch,
                .yaw = fusion.yaw,
                .timestamp_us = item.timestamp_us,
            };
            xQueueSend(orient_queue, &out, 0);
        }
    }
}

static void log_task(void *arg)
{
    int sample_count = 0;
    while (true) {
        orient_queue_item_t item = {0};
        if (xQueueReceive(orient_queue, &item, portMAX_DELAY) == pdTRUE) {
            sample_count++;
            if (sample_count >= LOG_EVERY_N_SAMPLES) {
                sample_count = 0;
                ESP_LOGI(TAG,
                         "roll=%.2f deg pitch=%.2f deg yaw=%.2f deg",
                         rad_to_deg(item.roll),
                         rad_to_deg(item.pitch),
                         rad_to_deg(item.yaw));
            }
        }
    }
}

void app_main(void)
{
    i2c_master_init();

    imu_queue = xQueueCreate(IMU_QUEUE_DEPTH, sizeof(imu_queue_item_t));
    orient_queue = xQueueCreate(ORIENT_QUEUE_DEPTH, sizeof(orient_queue_item_t));
    if (imu_queue == NULL || orient_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create queues");
        return;
    }

    xTaskCreate(imu_task, "imu_task", 4096, NULL, 5, NULL);
    xTaskCreate(fusion_task, "fusion_task", 4096, NULL, 6, NULL);
    xTaskCreate(log_task, "log_task", 3072, NULL, 4, NULL);
}
