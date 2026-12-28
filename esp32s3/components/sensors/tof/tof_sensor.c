#include "tof_sensor.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "driver/i2c_master.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "i2c_bus.h"
#include "platform.h"
#include "vl53l5cx_api.h"

#define TOF_I2C_ADDRESS             0x29U
#define TOF_I2C_FREQUENCY_HZ     100000U
#define TOF_I2C_INIT_TIMEOUT_MS     5000
#define TOF_I2C_RUNTIME_TIMEOUT_MS   250
#define TOF_I2C_PROBE_TIMEOUT_MS    1000
#define TOF_RANGING_FREQUENCY_HZ       5U
#define TOF_POLL_INTERVAL_MS          20U
#define TOF_NO_DATA_TIMEOUT_MS      5000U
#define TOF_MAX_CONSECUTIVE_ERRORS    10U
#define TOF_TASK_STACK_SIZE         4096U
#define TOF_TASK_PRIORITY              1
#define TOF_STOP_NOTIFICATION          1U
#define TOF_STOP_WAIT_MS           10000U

static const char *TAG = "R2_TOF";

static i2c_master_dev_handle_t s_i2c_device;
static VL53L5CX_Configuration *s_sensor;
static bool s_initialization_attempted;
static bool s_initialized;
static bool s_ranging_active;
static TaskHandle_t s_ranging_task;
static SemaphoreHandle_t s_task_done;
static SemaphoreHandle_t s_ranging_started;
static SemaphoreHandle_t s_control_mutex;
static tof_sensor_snapshot_t s_latest_snapshot;
static bool s_snapshot_available;
static esp_err_t s_ranging_start_result;

bool tof_sensor_measurement_is_valid(uint8_t target_status,
                                     int16_t distance_mm)
{
    return (target_status == 5U || target_status == 9U) &&
           distance_mm > 0 &&
           distance_mm <= TOF_SENSOR_MAX_VALID_DISTANCE_MM;
}

static int tof_platform_timeout_ms(void)
{
    return s_initialized ? TOF_I2C_RUNTIME_TIMEOUT_MS :
                           TOF_I2C_INIT_TIMEOUT_MS;
}

static int32_t tof_platform_write(uint16_t address,
                                  uint16_t register_address,
                                  uint8_t *data,
                                  uint16_t size)
{
    if (s_i2c_device == NULL || address != TOF_I2C_ADDRESS ||
        data == NULL || size == 0U) {
        return 1;
    }

    const uint8_t register_bytes[] = {
        (uint8_t)(register_address >> 8),
        (uint8_t)(register_address & 0xFFU),
    };
    i2c_master_transmit_multi_buffer_info_t buffers[] = {
        {
            .write_buffer = register_bytes,
            .buffer_size = sizeof(register_bytes),
        },
        {
            .write_buffer = data,
            .buffer_size = size,
        },
    };

    int timeout_ms = tof_platform_timeout_ms();
    esp_err_t err = i2c_bus_lock((uint32_t)timeout_ms);
    if (err != ESP_OK) {
        return 1;
    }

    err = i2c_master_multi_buffer_transmit(
        s_i2c_device,
        buffers,
        sizeof(buffers) / sizeof(buffers[0]),
        timeout_ms);
    esp_err_t unlock_err = i2c_bus_unlock();
    return (err == ESP_OK && unlock_err == ESP_OK) ? 0 : 1;
}

static int32_t tof_platform_read(uint16_t address,
                                 uint16_t register_address,
                                 uint8_t *data,
                                 uint16_t size)
{
    if (s_i2c_device == NULL || address != TOF_I2C_ADDRESS ||
        data == NULL || size == 0U) {
        return 1;
    }

    const uint8_t register_bytes[] = {
        (uint8_t)(register_address >> 8),
        (uint8_t)(register_address & 0xFFU),
    };

    int timeout_ms = tof_platform_timeout_ms();
    esp_err_t err = i2c_bus_lock((uint32_t)timeout_ms);
    if (err != ESP_OK) {
        return 1;
    }

    err = i2c_master_transmit_receive(
        s_i2c_device,
        register_bytes,
        sizeof(register_bytes),
        data,
        size,
        timeout_ms);
    esp_err_t unlock_err = i2c_bus_unlock();
    return (err == ESP_OK && unlock_err == ESP_OK) ? 0 : 1;
}

uint8_t VL53L5CX_RdByte(VL53L5CX_Platform *platform,
                        uint16_t register_address,
                        uint8_t *value)
{
    if (platform == NULL || platform->Read == NULL || value == NULL) {
        return 1U;
    }

    return (uint8_t)platform->Read(platform->address,
                                   register_address,
                                   value,
                                   1U);
}

uint8_t VL53L5CX_WrByte(VL53L5CX_Platform *platform,
                        uint16_t register_address,
                        uint8_t value)
{
    if (platform == NULL || platform->Write == NULL) {
        return 1U;
    }

    return (uint8_t)platform->Write(platform->address,
                                    register_address,
                                    &value,
                                    1U);
}

uint8_t VL53L5CX_RdMulti(VL53L5CX_Platform *platform,
                         uint16_t register_address,
                         uint8_t *values,
                         uint32_t size)
{
    if (platform == NULL || platform->Read == NULL || values == NULL ||
        size == 0U || size > UINT16_MAX) {
        return 1U;
    }

    return (uint8_t)platform->Read(platform->address,
                                   register_address,
                                   values,
                                   (uint16_t)size);
}

uint8_t VL53L5CX_WrMulti(VL53L5CX_Platform *platform,
                         uint16_t register_address,
                         uint8_t *values,
                         uint32_t size)
{
    if (platform == NULL || platform->Write == NULL || values == NULL ||
        size == 0U || size > UINT16_MAX) {
        return 1U;
    }

    return (uint8_t)platform->Write(platform->address,
                                    register_address,
                                    values,
                                    (uint16_t)size);
}

void VL53L5CX_SwapBuffer(uint8_t *buffer, uint16_t size)
{
    for (uint32_t i = 0U; i < size; i += 4U) {
        uint32_t value = ((uint32_t)buffer[i] << 24) |
                         ((uint32_t)buffer[i + 1U] << 16) |
                         ((uint32_t)buffer[i + 2U] << 8) |
                         (uint32_t)buffer[i + 3U];
        memcpy(&buffer[i], &value, sizeof(value));
    }
}

uint8_t VL53L5CX_WaitMs(VL53L5CX_Platform *platform, uint32_t time_ms)
{
    (void)platform;
    if (time_ms > 0U) {
        TickType_t ticks = pdMS_TO_TICKS(time_ms);
        vTaskDelay((ticks > 0U) ? ticks : 1U);
    }

    return 0U;
}

static int32_t tof_platform_get_tick(void)
{
    return (int32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

static void tof_release_resources(void)
{
    if (s_task_done != NULL) {
        vSemaphoreDelete(s_task_done);
        s_task_done = NULL;
    }
    if (s_ranging_started != NULL) {
        vSemaphoreDelete(s_ranging_started);
        s_ranging_started = NULL;
    }
    if (s_control_mutex != NULL) {
        vSemaphoreDelete(s_control_mutex);
        s_control_mutex = NULL;
    }

    if (s_i2c_device != NULL) {
        esp_err_t err = i2c_master_bus_rm_device(s_i2c_device);
        if (err == ESP_OK) {
            s_i2c_device = NULL;
        } else {
            ESP_LOGE(TAG, "Failed to remove I2C device after initialization failure: %s",
                     esp_err_to_name(err));
        }
    }

    if (s_sensor != NULL) {
        heap_caps_free(s_sensor);
        s_sensor = NULL;
    }
}

static esp_err_t tof_check_uld_status(const char *operation, uint8_t status)
{
    if (status != VL53L5CX_STATUS_OK) {
        ESP_LOGE(TAG, "%s failed (ST ULD status 0x%02X)",
                 operation, (unsigned)status);
        return ESP_ERR_INVALID_RESPONSE;
    }

    return ESP_OK;
}

esp_err_t tof_sensor_init(void)
{
    if (s_initialization_attempted) {
        ESP_LOGW(TAG, "Initialization may only be attempted once per boot");
        return ESP_ERR_INVALID_STATE;
    }
    s_initialization_attempted = true;

    ESP_LOGI(TAG, "Starting VL53L5CX initialization");

    i2c_master_bus_handle_t bus_handle = NULL;
    esp_err_t err = i2c_bus_get_handle(&bus_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to obtain shared I2C bus: %s",
                 esp_err_to_name(err));
        s_initialization_attempted = false;
        return err;
    }

    const i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = TOF_I2C_ADDRESS,
        .scl_speed_hz = TOF_I2C_FREQUENCY_HZ,
    };

    err = i2c_master_bus_add_device(bus_handle,
                                    &device_config,
                                    &s_i2c_device);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register VL53L5CX at 7-bit address 0x%02X: %s",
                 TOF_I2C_ADDRESS, esp_err_to_name(err));
        s_i2c_device = NULL;
        s_initialization_attempted = false;
        return err;
    }
    ESP_LOGI(TAG, "Registered I2C device at 0x%02X, 100 kHz",
             TOF_I2C_ADDRESS);

    err = i2c_bus_lock(TOF_I2C_PROBE_TIMEOUT_MS);
    if (err == ESP_OK) {
        err = i2c_master_probe(bus_handle,
                               TOF_I2C_ADDRESS,
                               TOF_I2C_PROBE_TIMEOUT_MS);
        esp_err_t unlock_err = i2c_bus_unlock();
        if (err == ESP_OK) {
            err = unlock_err;
        }
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "No response from VL53L5CX at 0x%02X: %s",
                 TOF_I2C_ADDRESS, esp_err_to_name(err));
        goto initialization_failed;
    }
    ESP_LOGI(TAG, "VL53L5CX acknowledged on the shared I2C bus");

    s_sensor = heap_caps_calloc(1U,
                                sizeof(*s_sensor),
                                MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_sensor == NULL) {
        err = ESP_ERR_NO_MEM;
        ESP_LOGE(TAG, "Could not allocate ST ULD state in PSRAM");
        goto initialization_failed;
    }

    s_sensor->platform.address = TOF_I2C_ADDRESS;
    s_sensor->platform.Write = tof_platform_write;
    s_sensor->platform.Read = tof_platform_read;
    s_sensor->platform.GetTick = tof_platform_get_tick;

    ESP_LOGI(TAG, "Uploading sensor firmware with ST VL53L5CX ULD %s",
             VL53L5CX_API_REVISION);
    err = tof_check_uld_status("Firmware upload and ULD initialization",
                               vl53l5cx_init(s_sensor));
    if (err != ESP_OK) {
        goto initialization_failed;
    }

    uint8_t is_alive = 0U;
    err = tof_check_uld_status("Sensor communication check",
                               vl53l5cx_is_alive(s_sensor, &is_alive));
    if (err != ESP_OK) {
        goto initialization_failed;
    }
    if (is_alive == 0U) {
        ESP_LOGE(TAG, "VL53L5CX did not pass the ULD sensor identity check");
        err = ESP_ERR_INVALID_RESPONSE;
        goto initialization_failed;
    }

    err = tof_check_uld_status("8x8 resolution configuration",
                               vl53l5cx_set_resolution(
                                   s_sensor,
                                   VL53L5CX_RESOLUTION_8X8));
    if (err != ESP_OK) {
        goto initialization_failed;
    }

    err = tof_check_uld_status("Continuous ranging-mode configuration",
                               vl53l5cx_set_ranging_mode(
                                   s_sensor,
                                   VL53L5CX_RANGING_MODE_CONTINUOUS));
    if (err != ESP_OK) {
        goto initialization_failed;
    }

    s_control_mutex = xSemaphoreCreateMutex();
    s_task_done = xSemaphoreCreateBinary();
    s_ranging_started = xSemaphoreCreateBinary();
    if (s_control_mutex == NULL || s_task_done == NULL ||
        s_ranging_started == NULL) {
        err = ESP_ERR_NO_MEM;
        ESP_LOGE(TAG, "Could not allocate ranging-task synchronization objects");
        goto initialization_failed;
    }

    s_initialized = true;
    ESP_LOGI(TAG, "VL53L5CX initialized successfully (8x8, continuous mode; ranging not started)");
    return ESP_OK;

initialization_failed:
    tof_release_resources();
    if (s_i2c_device == NULL) {
        s_initialization_attempted = false;
    }
    return err;
}

bool tof_sensor_is_initialized(void)
{
    return s_initialized;
}

static void tof_log_measurement(const VL53L5CX_ResultsData *results)
{
    unsigned int valid_zones = 0U;
    int16_t nearest_distance_mm = INT16_MAX;

    ESP_LOGI(TAG, "Measurement update (8x8, distances in mm)");
    ESP_LOGI(TAG, "       COL0  COL1  COL2  COL3  COL4  COL5  COL6  COL7");

    for (unsigned int row = 0U; row < 8U; ++row) {
        char row_text[8U * 7U + 1U] = {0};
        size_t used = 0U;

        for (unsigned int column = 0U; column < 8U; ++column) {
            unsigned int zone = (row * 8U) + column;
            unsigned int result_index =
                zone * VL53L5CX_NB_TARGET_PER_ZONE;
            uint8_t target_status = results->target_status[result_index];
            int16_t distance_mm = results->distance_mm[result_index];
            if (tof_sensor_measurement_is_valid(target_status,
                                                distance_mm)) {
                int written = snprintf(row_text + used,
                                       sizeof(row_text) - used,
                                       "%5d ",
                                       (int)distance_mm);
                if (written > 0) {
                    used += (size_t)written;
                }
                ++valid_zones;
                if (distance_mm < nearest_distance_mm) {
                    nearest_distance_mm = distance_mm;
                }
            } else {
                int written = snprintf(row_text + used,
                                       sizeof(row_text) - used,
                                       " ---- ");
                if (written > 0) {
                    used += (size_t)written;
                }
            }
        }

        ESP_LOGI(TAG, "ROW%u %s", row, row_text);
    }

    if (valid_zones > 0U) {
        ESP_LOGI(TAG, "Nearest valid distance: %d mm; valid zones: %u/64",
                 (int)nearest_distance_mm, valid_zones);
    } else {
        ESP_LOGI(TAG, "Nearest valid distance: none; valid zones: 0/64");
    }
}

static void tof_ranging_task(void *argument)
{
    (void)argument;

    uint8_t status = vl53l5cx_set_power_mode(
        s_sensor, VL53L5CX_POWER_MODE_WAKEUP);
    if (status != VL53L5CX_STATUS_OK) {
        ESP_LOGE(TAG, "Failed to wake sensor from standby (ST ULD status 0x%02X)",
                 (unsigned)status);
        s_ranging_start_result = ESP_ERR_INVALID_RESPONSE;
        xSemaphoreGive(s_ranging_started);
        goto task_finished;
    }

    status = vl53l5cx_set_ranging_frequency_hz(
        s_sensor, TOF_RANGING_FREQUENCY_HZ);
    if (status != VL53L5CX_STATUS_OK) {
        ESP_LOGE(TAG, "Failed to configure 5 Hz ranging (ST ULD status 0x%02X)",
                 (unsigned)status);
        s_ranging_start_result = ESP_ERR_INVALID_RESPONSE;
        xSemaphoreGive(s_ranging_started);
        goto task_finished;
    }

    status = vl53l5cx_start_ranging(s_sensor);
    if (status != VL53L5CX_STATUS_OK) {
        ESP_LOGE(TAG, "Failed to start ranging (ST ULD status 0x%02X)",
                 (unsigned)status);
        s_ranging_start_result = ESP_ERR_INVALID_RESPONSE;
        xSemaphoreGive(s_ranging_started);
        goto task_finished;
    }

    xSemaphoreTake(s_control_mutex, portMAX_DELAY);
    s_ranging_active = true;
    xSemaphoreGive(s_control_mutex);
    s_ranging_start_result = ESP_OK;
    xSemaphoreGive(s_ranging_started);
    ESP_LOGI(TAG, "Continuous ranging started at 5 Hz");

    VL53L5CX_ResultsData results = {0};
    TickType_t no_data_started_tick = xTaskGetTickCount();
    unsigned int consecutive_errors = 0U;
    bool error_reported = false;

    for (;;) {
        uint32_t notification = 0U;
        if (xTaskNotifyWait(0U,
                            TOF_STOP_NOTIFICATION,
                            &notification,
                            0U) == pdTRUE &&
            (notification & TOF_STOP_NOTIFICATION) != 0U) {
            break;
        }

        uint8_t data_ready = 0U;
        status = vl53l5cx_check_data_ready(s_sensor, &data_ready);
        if (status != VL53L5CX_STATUS_OK) {
            ++consecutive_errors;
            if (!error_reported) {
                ESP_LOGW(TAG, "I2C/data-ready check failed (ST ULD status 0x%02X)",
                         (unsigned)status);
                error_reported = true;
            }
            if (consecutive_errors >= TOF_MAX_CONSECUTIVE_ERRORS) {
                ESP_LOGE(TAG, "Stopping ranging after repeated data-ready failures");
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(TOF_POLL_INTERVAL_MS));
            continue;
        }

        if (data_ready == 0U) {
            TickType_t elapsed_ticks =
                xTaskGetTickCount() - no_data_started_tick;
            if (elapsed_ticks >= pdMS_TO_TICKS(TOF_NO_DATA_TIMEOUT_MS)) {
                ESP_LOGE(TAG, "No ranging data became ready within %u ms",
                         TOF_NO_DATA_TIMEOUT_MS);
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(TOF_POLL_INTERVAL_MS));
            continue;
        }

        no_data_started_tick = xTaskGetTickCount();
        status = vl53l5cx_get_ranging_data(s_sensor, &results);
        if (status != VL53L5CX_STATUS_OK) {
            ++consecutive_errors;
            if (!error_reported) {
                ESP_LOGW(TAG, "Ranging data retrieval failed (ST ULD status 0x%02X)",
                         (unsigned)status);
                error_reported = true;
            }
            if (consecutive_errors >= TOF_MAX_CONSECUTIVE_ERRORS) {
                ESP_LOGE(TAG, "Stopping ranging after repeated data retrieval failures");
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(TOF_POLL_INTERVAL_MS));
            continue;
        }

        if (error_reported) {
            ESP_LOGI(TAG, "VL53L5CX data communication recovered");
            error_reported = false;
        }
        consecutive_errors = 0U;

        if (xSemaphoreTake(s_control_mutex, portMAX_DELAY) == pdTRUE) {
            for (unsigned int zone = 0U;
                 zone < TOF_SENSOR_ZONE_COUNT;
                 ++zone) {
                unsigned int result_index =
                    zone * VL53L5CX_NB_TARGET_PER_ZONE;
                s_latest_snapshot.distance_mm[zone] =
                    results.distance_mm[result_index];
                s_latest_snapshot.target_status[zone] =
                    results.target_status[result_index];
            }
            ++s_latest_snapshot.frame_number;
            s_snapshot_available = true;
            xSemaphoreGive(s_control_mutex);
        }

        tof_log_measurement(&results);
        vTaskDelay(pdMS_TO_TICKS(TOF_POLL_INTERVAL_MS));
    }

    if (s_ranging_active) {
        status = vl53l5cx_stop_ranging(s_sensor);
        if (status != VL53L5CX_STATUS_OK) {
            ESP_LOGE(TAG, "Failed to stop ranging (ST ULD status 0x%02X)",
                     (unsigned)status);
        } else {
            ESP_LOGI(TAG, "Continuous ranging stopped");
        }
    }

task_finished:
    if (s_control_mutex != NULL) {
        xSemaphoreTake(s_control_mutex, portMAX_DELAY);
        s_ranging_active = false;
        s_ranging_task = NULL;
        if (s_task_done != NULL) {
            xSemaphoreGive(s_task_done);
        }
        xSemaphoreGive(s_control_mutex);
    } else {
        s_ranging_active = false;
        s_ranging_task = NULL;
        if (s_task_done != NULL) {
            xSemaphoreGive(s_task_done);
        }
    }
    vTaskDelete(NULL);
}

esp_err_t tof_sensor_start_ranging(void)
{
    if (!s_initialized || s_sensor == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (s_control_mutex == NULL || s_task_done == NULL ||
        s_ranging_started == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(s_control_mutex, portMAX_DELAY);
    if (s_ranging_task != NULL) {
        xSemaphoreGive(s_control_mutex);
        return ESP_ERR_INVALID_STATE;
    }
    (void)xSemaphoreTake(s_task_done, 0U);
    (void)xSemaphoreTake(s_ranging_started, 0U);

    BaseType_t created = xTaskCreate(tof_ranging_task,
                                    "tof_ranging",
                                    TOF_TASK_STACK_SIZE,
                                    NULL,
                                    TOF_TASK_PRIORITY,
                                    &s_ranging_task);
    if (created != pdPASS) {
        s_ranging_task = NULL;
        xSemaphoreGive(s_control_mutex);
        return ESP_ERR_NO_MEM;
    }

    xSemaphoreGive(s_control_mutex);

    if (xSemaphoreTake(s_ranging_started,
                       pdMS_TO_TICKS(TOF_STOP_WAIT_MS)) != pdTRUE) {
        ESP_LOGE(TAG, "Timed out waiting for ranging startup");
        return ESP_ERR_TIMEOUT;
    }
    return s_ranging_start_result;
}

esp_err_t tof_sensor_stop_ranging(void)
{
    if (s_control_mutex == NULL) {
        return ESP_OK;
    }

    xSemaphoreTake(s_control_mutex, portMAX_DELAY);
    TaskHandle_t task = s_ranging_task;
    if (task == NULL) {
        xSemaphoreGive(s_control_mutex);
        if (!s_initialized || s_sensor == NULL) {
            return ESP_OK;
        }
    } else {
        xTaskNotify(task, TOF_STOP_NOTIFICATION, eSetBits);
        xSemaphoreGive(s_control_mutex);
        if (s_task_done == NULL ||
            xSemaphoreTake(s_task_done,
                           pdMS_TO_TICKS(TOF_STOP_WAIT_MS)) != pdTRUE) {
            return ESP_ERR_TIMEOUT;
        }
    }

    uint8_t status = vl53l5cx_set_power_mode(
        s_sensor, VL53L5CX_POWER_MODE_SLEEP);
    if (status != VL53L5CX_STATUS_OK) {
        ESP_LOGE(TAG, "Failed to put sensor into standby (ST ULD status 0x%02X)",
                 (unsigned)status);
        return ESP_ERR_INVALID_RESPONSE;
    }

    return ESP_OK;
}

bool tof_sensor_is_ranging(void)
{
    if (s_control_mutex == NULL) {
        return false;
    }

    xSemaphoreTake(s_control_mutex, portMAX_DELAY);
    bool ranging = s_ranging_task != NULL && s_ranging_active;
    xSemaphoreGive(s_control_mutex);
    return ranging;
}

esp_err_t tof_sensor_get_snapshot(tof_sensor_snapshot_t *snapshot)
{
    if (snapshot == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized || s_control_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(s_control_mutex, portMAX_DELAY);
    if (!s_snapshot_available) {
        xSemaphoreGive(s_control_mutex);
        return ESP_ERR_NOT_FOUND;
    }
    *snapshot = s_latest_snapshot;
    xSemaphoreGive(s_control_mutex);
    return ESP_OK;
}
