#include "obstacle_detection.h"

#include "esp_log.h"
#include "tof_sensor.h"

#define TOF_OBSTACLE_THRESHOLD_MM 500

/*
 * The ULD result arrays are linear zone order (row-major). Set this to 1 if
 * hardware orientation testing shows that increasing columns point left.
 */
#ifndef OBSTACLE_REVERSE_HORIZONTAL
#define OBSTACLE_REVERSE_HORIZONTAL 0
#endif

static const char *TAG = "R2_OBSTACLE";
static bool s_initialized;
static uint32_t s_last_processed_frame;
static obstacle_detection_result_t s_result;

static obstacle_region_id_t zone_region(unsigned int column)
{
#if OBSTACLE_REVERSE_HORIZONTAL
    column = 7U - column;
#endif

    if (column <= 2U) {
        return OBSTACLE_REGION_LEFT;
    }
    if (column <= 4U) {
        return OBSTACLE_REGION_CENTER;
    }
    return OBSTACLE_REGION_RIGHT;
}

esp_err_t obstacle_detection_init(void)
{
    if (s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    s_last_processed_frame = 0U;
    s_result = (obstacle_detection_result_t){0};
    s_initialized = true;
    ESP_LOGI(TAG, "Obstacle interpretation initialized (threshold %d mm)",
             TOF_OBSTACLE_THRESHOLD_MM);
    return ESP_OK;
}

esp_err_t obstacle_detection_process(void)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    tof_sensor_snapshot_t snapshot;
    esp_err_t err = tof_sensor_get_snapshot(&snapshot);
    if (err != ESP_OK) {
        return err;
    }
    if (snapshot.frame_number == s_last_processed_frame) {
        return ESP_ERR_NOT_FOUND;
    }

    obstacle_detection_result_t result = {
        .source_frame_number = snapshot.frame_number,
    };
    for (unsigned int zone = 0U; zone < TOF_SENSOR_ZONE_COUNT; ++zone) {
        unsigned int column = zone % 8U;
        obstacle_region_id_t region_id = zone_region(column);
        obstacle_region_result_t *region = &result.regions[region_id];
        uint8_t target_status = snapshot.target_status[zone];
        int16_t distance_mm = snapshot.distance_mm[zone];

        if ((target_status != 5U && target_status != 9U) ||
            distance_mm <= 0 || distance_mm > 4000) {
            continue;
        }

        result.valid_zone_count++;
        if (!region->has_valid_distance ||
            distance_mm < region->nearest_distance_mm) {
            region->nearest_distance_mm = distance_mm;
        }
        region->has_valid_distance = true;

        if (!result.has_valid_distance ||
            distance_mm < result.nearest_distance_mm) {
            result.has_valid_distance = true;
            result.nearest_distance_mm = distance_mm;
        }

        if (distance_mm <= TOF_OBSTACLE_THRESHOLD_MM) {
            result.obstacle_detected = true;
            result.obstacle_zone_count++;
            region->obstacle_detected = true;
            region->obstacle_zone_count++;
            if (!result.has_obstacle_distance ||
                distance_mm < result.nearest_obstacle_distance_mm) {
                result.has_obstacle_distance = true;
                result.nearest_obstacle_distance_mm = distance_mm;
            }
        }
    }

    s_result = result;
    s_last_processed_frame = snapshot.frame_number;
    return ESP_OK;
}

esp_err_t obstacle_detection_get_result(obstacle_detection_result_t *result)
{
    if (result == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    *result = s_result;
    return ESP_OK;
}
