#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "tof_sensor.h"

#define SPATIAL_ANALYSIS_ZONE_COUNT TOF_SENSOR_ZONE_COUNT
#define SPATIAL_ANALYSIS_DEFAULT_OCCUPANCY_THRESHOLD_MM 500U

typedef enum {
    SPATIAL_ZONE_FREE,
    SPATIAL_ZONE_OCCUPIED,
    SPATIAL_ZONE_INVALID,
} spatial_zone_state_t;

typedef enum {
    SPATIAL_REGION_LEFT,
    SPATIAL_REGION_CENTER,
    SPATIAL_REGION_RIGHT,
    SPATIAL_REGION_COUNT,
} spatial_region_t;

typedef struct {
    uint16_t occupancy_threshold_mm;
} spatial_analysis_config_t;

typedef struct {
    spatial_zone_state_t state;
    int16_t distance_mm;
    uint8_t target_status;
    bool is_valid;
} spatial_analysis_zone_t;

typedef struct {
    spatial_analysis_zone_t zones[SPATIAL_ANALYSIS_ZONE_COUNT];
    uint8_t occupied_zone_count;
    uint8_t free_zone_count;
    uint8_t invalid_zone_count;
    uint8_t occupied_region_zone_count[SPATIAL_REGION_COUNT];
    bool has_valid_zones;
    float occupancy_percentage;
    bool has_frame;
    uint32_t source_frame_number;
} spatial_analysis_result_t;

esp_err_t spatial_analysis_init(const spatial_analysis_config_t *config);
esp_err_t spatial_analysis_process(void);
esp_err_t spatial_analysis_get_result(spatial_analysis_result_t *result);
esp_err_t spatial_analysis_deinit(void);
