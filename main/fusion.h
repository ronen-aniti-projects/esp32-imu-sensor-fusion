#pragma once

#include "mpu9250.h"

typedef struct {
    float roll;
    float pitch;
    float yaw;
} fusion_state_t;

void fusion_init(fusion_state_t *state);
void fusion_update(fusion_state_t *state, const imu_data_t *imu, float dt);
