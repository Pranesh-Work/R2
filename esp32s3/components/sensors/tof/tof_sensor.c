#include "tof_sensor.h"

#include <stdint.h>
#include <string.h>

#include "driver/i2c_master.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "i2c_bus.h"
#include "platform.h"
#include "vl53l5cx_api.h"

#define TOF_I2C_ADDRESS             0x29U
#define TOF_I2C_FREQUENCY_HZ     100000U
#define TOF_I2C_TIMEOUT_MS          5000
#define TOF_I2C_PROBE_TIMEOUT_MS    1000

static const char *TAG = "R2_TOF";

static i2c_master_dev_handle_t s_i2c_device;
static VL53L5CX_Configuration *s_sensor;
static bool s_initialization_attempted;
static bool s_initialized;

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

    return (int32_t)i2c_master_multi_buffer_transmit(
        s_i2c_device,
        buffers,
        sizeof(buffers) / sizeof(buffers[0]),
        TOF_I2C_TIMEOUT_MS);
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

    return (int32_t)i2c_master_transmit_receive(
        s_i2c_device,
        register_bytes,
        sizeof(register_bytes),
        data,
        size,
        TOF_I2C_TIMEOUT_MS);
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
        return err;
    }
    ESP_LOGI(TAG, "Registered I2C device at 0x%02X, 100 kHz",
             TOF_I2C_ADDRESS);

    err = i2c_master_probe(bus_handle,
                           TOF_I2C_ADDRESS,
                           TOF_I2C_PROBE_TIMEOUT_MS);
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

    s_initialized = true;
    ESP_LOGI(TAG, "VL53L5CX initialized successfully (8x8, continuous mode; ranging not started)");
    return ESP_OK;

initialization_failed:
    tof_release_resources();
    return err;
}

bool tof_sensor_is_initialized(void)
{
    return s_initialized;
}
