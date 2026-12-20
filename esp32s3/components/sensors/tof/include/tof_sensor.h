#pragma once

#include <stdbool.h>

#include "esp_err.h"

esp_err_t tof_sensor_init(void);
bool tof_sensor_is_initialized(void);
