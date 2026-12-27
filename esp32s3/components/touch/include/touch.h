#pragma once

#include <stdbool.h>

#include "esp_err.h"

esp_err_t touch_init(void);
esp_err_t touch_deinit(void);
esp_err_t touch_read(bool *is_touched);
