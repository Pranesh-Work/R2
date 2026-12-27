#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

typedef enum {
    OBSTACLE_REGION_LEFT,
    OBSTACLE_REGION_CENTER,
    OBSTACLE_REGION_RIGHT,
    OBSTACLE_REGION_COUNT,
} obstacle_region_id_t;

typedef struct {
    bool has_valid_distance;
    int16_t nearest_distance_mm;
    uint8_t obstacle_zone_count;
    bool obstacle_detected;
} obstacle_region_result_t;

typedef struct {
    bool obstacle_detected;
    bool has_valid_distance;
    int16_t nearest_distance_mm;
    bool has_obstacle_distance;
    int16_t nearest_obstacle_distance_mm;
    uint8_t valid_zone_count;
    uint8_t obstacle_zone_count;
    obstacle_region_result_t regions[OBSTACLE_REGION_COUNT];
    uint32_t source_frame_number;
} obstacle_detection_result_t;

esp_err_t obstacle_detection_init(void);
esp_err_t obstacle_detection_process(void);
esp_err_t obstacle_detection_get_result(obstacle_detection_result_t *result);
