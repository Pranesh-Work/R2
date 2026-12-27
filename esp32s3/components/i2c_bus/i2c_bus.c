#include "i2c_bus.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#define I2C_BUS_PORT       I2C_NUM_0
#define I2C_BUS_SDA_GPIO  GPIO_NUM_8
#define I2C_BUS_SCL_GPIO  GPIO_NUM_9

static const char *TAG = "r2_i2c_bus";

static i2c_master_bus_handle_t s_i2c_bus = NULL;
static SemaphoreHandle_t s_i2c_bus_mutex;

esp_err_t i2c_bus_init(void)
{
    if (s_i2c_bus != NULL || s_i2c_bus_mutex != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    s_i2c_bus_mutex = xSemaphoreCreateMutex();
    if (s_i2c_bus_mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create shared I2C bus mutex");
        return ESP_ERR_NO_MEM;
    }

    const i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_BUS_PORT,
        .sda_io_num = I2C_BUS_SDA_GPIO,
        .scl_io_num = I2C_BUS_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    esp_err_t err = i2c_new_master_bus(&bus_config, &s_i2c_bus);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C bus initialization failed: %s",
                 esp_err_to_name(err));
        s_i2c_bus = NULL;
        vSemaphoreDelete(s_i2c_bus_mutex);
        s_i2c_bus_mutex = NULL;
        return err;
    }

    ESP_LOGI(TAG,
             "I2C bus initialized successfully "
             "(I2C%d, SDA GPIO%d, SCL GPIO%d)",
             I2C_BUS_PORT,
             I2C_BUS_SDA_GPIO,
             I2C_BUS_SCL_GPIO);

    return ESP_OK;
}

esp_err_t i2c_bus_lock(uint32_t timeout_ms)
{
    if (s_i2c_bus_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    TickType_t timeout_ticks = pdMS_TO_TICKS(timeout_ms);
    if (timeout_ms > 0U && timeout_ticks == 0U) {
        timeout_ticks = 1U;
    }
    if (xSemaphoreTake(s_i2c_bus_mutex, timeout_ticks) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    return ESP_OK;
}

esp_err_t i2c_bus_unlock(void)
{
    if (s_i2c_bus_mutex == NULL ||
        xSemaphoreGive(s_i2c_bus_mutex) != pdTRUE) {
        return ESP_ERR_INVALID_STATE;
    }

    return ESP_OK;
}

esp_err_t i2c_bus_get_handle(i2c_master_bus_handle_t *bus_handle)
{
    if (bus_handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (s_i2c_bus == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    *bus_handle = s_i2c_bus;

    return ESP_OK;
}
