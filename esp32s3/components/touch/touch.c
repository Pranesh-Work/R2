#include "touch.h"

#include "driver/gpio.h"
#include "esp_log.h"

#define TOUCH_GPIO GPIO_NUM_10

/* TTP223 modules are active-high by default; set to 0 for active-low boards. */
#define TTP223_ACTIVE_LEVEL 1

static const char *TAG = "r2_touch";
static bool s_initialized;

esp_err_t touch_init(void)
{
    if (s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    const gpio_config_t config = {
        .pin_bit_mask = 1ULL << TOUCH_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    esp_err_t err = gpio_config(&config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure touch input GPIO %d: %s",
                 TOUCH_GPIO, esp_err_to_name(err));
        return err;
    }

    s_initialized = true;
    ESP_LOGI(TAG, "TTP223 touch input initialized on GPIO %d (active level %d)",
             TOUCH_GPIO, TTP223_ACTIVE_LEVEL);
    return ESP_OK;
}

esp_err_t touch_read(bool *is_touched)
{
    if (is_touched == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    *is_touched = gpio_get_level(TOUCH_GPIO) == TTP223_ACTIVE_LEVEL;
    return ESP_OK;
}

esp_err_t touch_deinit(void)
{
    if (!s_initialized) {
        return ESP_OK;
    }

    esp_err_t err = gpio_reset_pin(TOUCH_GPIO);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to reset touch input GPIO %d: %s",
                 TOUCH_GPIO, esp_err_to_name(err));
        return err;
    }

    s_initialized = false;
    ESP_LOGI(TAG, "TTP223 touch input deinitialized");
    return ESP_OK;
}
