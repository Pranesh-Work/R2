#include "spatial_analysis.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "R2_SPATIAL";
static StaticSemaphore_t s_state_mutex_storage;
static SemaphoreHandle_t s_state_mutex;
static bool s_initialized;
static bool s_has_result;
static bool s_grid_logged;
static uint16_t s_occupancy_threshold_mm;
static uint32_t s_generation;
static uint32_t s_last_processed_frame;
static spatial_analysis_result_t s_result;

/* Snapshot order stays row-major (index = row * 8 + column); no flipping. */
static spatial_region_t zone_region(unsigned int column)
{
    if (column <= 2U) {
        return SPATIAL_REGION_LEFT;
    }
    if (column <= 4U) {
        return SPATIAL_REGION_CENTER;
    }
    return SPATIAL_REGION_RIGHT;
}

static bool frame_is_newer(uint32_t candidate, uint32_t previous)
{
    uint32_t difference = candidate - previous;
    return difference != 0U && difference < 0x80000000U;
}

static void log_result(const spatial_analysis_result_t *result)
{
    for (unsigned int row = 0U; row < 8U; ++row) {
        char row_text[9U];
        for (unsigned int column = 0U; column < 8U; ++column) {
            const spatial_analysis_zone_t *zone =
                &result->zones[(row * 8U) + column];
            row_text[column] =
                zone->state == SPATIAL_ZONE_OCCUPIED ? '#' :
                zone->state == SPATIAL_ZONE_FREE ? '.' : '?';
        }
        row_text[8] = '\0';
        ESP_LOGI(TAG, "Occupancy ROW%u %s", row, row_text);
    }

    ESP_LOGI(TAG,
             "Zones: %u occupied, %u free, %u invalid",
             (unsigned)result->occupied_zone_count,
             (unsigned)result->free_zone_count,
             (unsigned)result->invalid_zone_count);
    ESP_LOGI(TAG,
             "Occupied by region: LEFT %u, CENTER %u, RIGHT %u",
             (unsigned)result->occupied_region_zone_count[SPATIAL_REGION_LEFT],
             (unsigned)result->occupied_region_zone_count[SPATIAL_REGION_CENTER],
             (unsigned)result->occupied_region_zone_count[SPATIAL_REGION_RIGHT]);
    if (result->has_valid_zones) {
        ESP_LOGI(TAG, "Occupancy: %.1f%% of valid zones",
                 (double)result->occupancy_percentage);
    } else {
        ESP_LOGI(TAG, "Occupancy: N/A (no valid zones)");
    }
}

esp_err_t spatial_analysis_init(const spatial_analysis_config_t *config)
{
    if (config == NULL || config->occupancy_threshold_mm == 0U) {
        return ESP_ERR_INVALID_ARG;
    }

    if (s_state_mutex == NULL) {
        s_state_mutex = xSemaphoreCreateMutexStatic(&s_state_mutex_storage);
        if (s_state_mutex == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }

    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    if (s_initialized) {
        xSemaphoreGive(s_state_mutex);
        return ESP_ERR_INVALID_STATE;
    }

    s_occupancy_threshold_mm = config->occupancy_threshold_mm;
    s_result = (spatial_analysis_result_t){0};
    s_last_processed_frame = 0U;
    s_has_result = false;
    s_grid_logged = false;
    ++s_generation;
    s_initialized = true;
    xSemaphoreGive(s_state_mutex);

    ESP_LOGI(TAG, "Spatial analysis initialized (threshold %u mm)",
             (unsigned)config->occupancy_threshold_mm);
    return ESP_OK;
}

esp_err_t spatial_analysis_process(void)
{
    uint16_t threshold_mm;
    uint32_t generation;
    uint32_t last_processed_frame;
    bool has_result;

    if (s_state_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    if (!s_initialized) {
        xSemaphoreGive(s_state_mutex);
        return ESP_ERR_INVALID_STATE;
    }
    threshold_mm = s_occupancy_threshold_mm;
    generation = s_generation;
    last_processed_frame = s_last_processed_frame;
    has_result = s_has_result;
    xSemaphoreGive(s_state_mutex);

    tof_sensor_snapshot_t snapshot;
    esp_err_t err = tof_sensor_get_snapshot(&snapshot);
    if (err != ESP_OK) {
        return err;
    }
    if (has_result && snapshot.frame_number == last_processed_frame) {
        return ESP_ERR_NOT_FOUND;
    }

    spatial_analysis_result_t result = {
        .has_frame = true,
        .source_frame_number = snapshot.frame_number,
    };
    for (unsigned int zone_index = 0U;
         zone_index < SPATIAL_ANALYSIS_ZONE_COUNT;
         ++zone_index) {
        spatial_analysis_zone_t *zone = &result.zones[zone_index];
        zone->distance_mm = snapshot.distance_mm[zone_index];
        zone->target_status = snapshot.target_status[zone_index];
        zone->is_valid = tof_sensor_measurement_is_valid(
            zone->target_status, zone->distance_mm);

        if (!zone->is_valid) {
            zone->state = SPATIAL_ZONE_INVALID;
            ++result.invalid_zone_count;
            continue;
        }

        if ((uint32_t)zone->distance_mm <= (uint32_t)threshold_mm) {
            zone->state = SPATIAL_ZONE_OCCUPIED;
            ++result.occupied_zone_count;
            unsigned int column = zone_index % 8U;
            ++result.occupied_region_zone_count[zone_region(column)];
        } else {
            zone->state = SPATIAL_ZONE_FREE;
            ++result.free_zone_count;
        }
    }

    uint8_t valid_zone_count =
        (uint8_t)(result.occupied_zone_count + result.free_zone_count);
    result.has_valid_zones = valid_zone_count > 0U;
    if (result.has_valid_zones) {
        result.occupancy_percentage =
            100.0f * (float)result.occupied_zone_count /
            (float)valid_zone_count;
    }

    bool grid_changed;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    if (!s_initialized || generation != s_generation) {
        xSemaphoreGive(s_state_mutex);
        return ESP_ERR_INVALID_STATE;
    }
    if (s_has_result &&
        !frame_is_newer(snapshot.frame_number, s_last_processed_frame)) {
        xSemaphoreGive(s_state_mutex);
        return ESP_ERR_NOT_FOUND;
    }

    grid_changed = !s_grid_logged;
    for (unsigned int zone_index = 0U;
         !grid_changed && zone_index < SPATIAL_ANALYSIS_ZONE_COUNT;
         ++zone_index) {
        grid_changed =
            s_result.zones[zone_index].state != result.zones[zone_index].state;
    }
    s_result = result;
    s_last_processed_frame = snapshot.frame_number;
    s_has_result = true;
    s_grid_logged = true;
    xSemaphoreGive(s_state_mutex);

    if (grid_changed) {
        log_result(&result);
    }
    return ESP_OK;
}

esp_err_t spatial_analysis_get_result(spatial_analysis_result_t *result)
{
    if (result == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (s_state_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    if (!s_initialized) {
        xSemaphoreGive(s_state_mutex);
        return ESP_ERR_INVALID_STATE;
    }
    *result = s_result;
    xSemaphoreGive(s_state_mutex);
    return ESP_OK;
}

esp_err_t spatial_analysis_deinit(void)
{
    if (s_state_mutex == NULL) {
        return ESP_OK;
    }
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    s_initialized = false;
    s_has_result = false;
    s_grid_logged = false;
    s_occupancy_threshold_mm = 0U;
    s_last_processed_frame = 0U;
    s_result = (spatial_analysis_result_t){0};
    ++s_generation;
    xSemaphoreGive(s_state_mutex);
    return ESP_OK;
}
