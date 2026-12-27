#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#define TOF_SENSOR_ZONE_COUNT 64U

typedef struct {
    int16_t distance_mm[TOF_SENSOR_ZONE_COUNT];
    uint8_t target_status[TOF_SENSOR_ZONE_COUNT];
    uint32_t frame_number;
} tof_sensor_snapshot_t;

esp_err_t tof_sensor_init(void);
bool tof_sensor_is_initialized(void);
esp_err_t tof_sensor_start_ranging(void);
esp_err_t tof_sensor_stop_ranging(void);
bool tof_sensor_is_ranging(void);
esp_err_t tof_sensor_get_snapshot(tof_sensor_snapshot_t *snapshot);
