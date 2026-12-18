#pragma once

#include "driver/i2c_master.h"
#include "esp_err.h"

/*
 * Initialize the shared I2C master bus.
 *
 * Bus configuration:
 * Controller : I2C_NUM_0
 * SDA        : GPIO8
 * SCL        : GPIO9
 * Frequency  : Device-specific
 */
esp_err_t i2c_bus_init(void);

/*
 * Retrieve the initialized I2C bus handle.
 *
 * The returned handle is shared by all I2C devices.
 */
esp_err_t i2c_bus_get_handle(i2c_master_bus_handle_t *bus_handle);
