
#pragma once

#include "esp_err.h"

typedef struct {
    float x;
    float y;
    float z;
} imu_vector3_t;

typedef struct {
    imu_vector3_t acceleration_g;
    imu_vector3_t angular_velocity_dps;
} imu_data_t;

esp_err_t imu_init(void);
esp_err_t imu_deinit(void);
esp_err_t imu_read(imu_data_t *data);
