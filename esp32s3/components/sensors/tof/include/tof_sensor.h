#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#define TOF_SENSOR_ZONE_COUNT 64U
#define TOF_SENSOR_MAX_VALID_DISTANCE_MM 4000

typedef struct {
    int16_t distance_mm[TOF_SENSOR_ZONE_COUNT];
    uint8_t target_status[TOF_SENSOR_ZONE_COUNT];
    uint32_t frame_number;
} tof_sensor_snapshot_t;

/* Matches the ULD statuses and range accepted by the existing ToF pipeline. */
bool tof_sensor_measurement_is_valid(uint8_t target_status,
                                     int16_t distance_mm);

esp_err_t tof_sensor_init(void);
esp_err_t tof_sensor_deinit(void);
bool tof_sensor_is_initialized(void);
esp_err_t tof_sensor_start_ranging(void);
esp_err_t tof_sensor_stop_ranging(void);
bool tof_sensor_is_ranging(void);
esp_err_t tof_sensor_get_snapshot(tof_sensor_snapshot_t *snapshot);
