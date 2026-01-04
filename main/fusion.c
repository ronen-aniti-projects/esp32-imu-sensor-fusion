#include <math.h>

#include "fusion.h"

#define COMPLEMENTARY_ALPHA 0.98f

static float deg_to_rad(float degrees)
{
    return degrees * ((float)M_PI / 180.0f);
}

void fusion_init(fusion_state_t *state)
{
    if (state == NULL) {
        return;
    }

    state->roll = 0.0f;
    state->pitch = 0.0f;
    state->yaw = 0.0f;
}

void fusion_update(fusion_state_t *state, const imu_data_t *imu, float dt)
{
    if (state == NULL || imu == NULL) {
        return;
    }

    float accel_roll = atan2f(imu->accel_g[1], imu->accel_g[2]);
    float accel_pitch = atan2f(-imu->accel_g[0],
                               sqrtf((imu->accel_g[1] * imu->accel_g[1]) +
                                     (imu->accel_g[2] * imu->accel_g[2])));

    float gyro_roll = deg_to_rad(imu->gyro_dps[0]) * dt;
    float gyro_pitch = deg_to_rad(imu->gyro_dps[1]) * dt;
    float gyro_yaw = deg_to_rad(imu->gyro_dps[2]) * dt;

    state->roll += gyro_roll;
    state->pitch += gyro_pitch;
    state->yaw += gyro_yaw;

    state->roll = (COMPLEMENTARY_ALPHA * state->roll) +
                  ((1.0f - COMPLEMENTARY_ALPHA) * accel_roll);
    state->pitch = (COMPLEMENTARY_ALPHA * state->pitch) +
                   ((1.0f - COMPLEMENTARY_ALPHA) * accel_pitch);

}
