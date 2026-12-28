#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#define R2_DASHBOARD_ZONE_COUNT 64U

typedef enum {
    R2_DASHBOARD_STATUS_SLEEP,
    R2_DASHBOARD_STATUS_AWAKE,
    R2_DASHBOARD_STATUS_HAPPY,
    R2_DASHBOARD_STATUS_SAD,
    R2_DASHBOARD_STATUS_ANGRY,
    R2_DASHBOARD_STATUS_SURPRISED,
    R2_DASHBOARD_STATUS_DIZZY,
    R2_DASHBOARD_STATUS_MOTION,
} r2_dashboard_status_t;

typedef struct {
    uint8_t state;
    int16_t distance_mm;
    uint8_t target_status;
    bool valid;
} r2_dashboard_zone_t;

typedef struct {
    r2_dashboard_status_t status;
    bool motion_mode;
    bool has_sensor_data;
    bool has_tof_data;
    uint32_t tof_frame_number;
    r2_dashboard_zone_t zones[R2_DASHBOARD_ZONE_COUNT];
    uint8_t occupied_zone_count;
    uint8_t free_zone_count;
    uint8_t invalid_zone_count;
    uint8_t occupied_region_zone_count[3];
    bool has_valid_zones;
    float occupancy_percentage;
    bool has_nearest_distance;
    int16_t nearest_distance_mm;
    bool has_imu_data;
    uint32_t imu_sequence;
    uint64_t imu_timestamp_ms;
    float acceleration_g[3];
    float angular_velocity_dps[3];
    bool dizzy;
    uint64_t timestamp_ms;
} r2_dashboard_data_t;

esp_err_t r2_dashboard_start(void);
esp_err_t r2_dashboard_publish(const r2_dashboard_data_t *data);
bool r2_dashboard_is_started(void);
