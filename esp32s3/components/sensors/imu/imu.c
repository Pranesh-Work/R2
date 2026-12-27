
#include "imu.h"

#include <stdbool.h>
#include <stdint.h>

#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "i2c_bus.h"

#define BMI323_I2C_ADDRESS       0x68
#define BMI323_CHIP_ID           0x00
#define BMI323_CMD_REG           0x7E
#define BMI323_SOFT_RESET        0xDEAF
#define BMI323_ACC_CONF          0x20
#define BMI323_GYR_CONF          0x21
#define BMI323_ACC_DATA_X        0x03

#define BMI323_EXPECTED_CHIP_ID  0x43
#define BMI323_CHIP_ID_RETRIES   5
#define BMI323_WRITE_RETRIES     5
#define BMI323_RETRY_DELAY_MS    10
#define BMI323_RESET_DELAY_MS    10

#define BMI323_I2C_TIMEOUT_MS    100

/* Configuration: 100 Hz, normal mode, accelerometer ±4 g,
 * gyroscope ±500 degrees/second.
 */
#define BMI323_ACC_CONFIG        0x4018
#define BMI323_GYR_CONFIG        0x4028

#define BMI323_ACC_LSB_PER_G     8192.0f
#define BMI323_GYR_LSB_PER_DPS   65.536f

#define BMI323_READ_DUMMY_BYTES  2

static const char *TAG = "BMI323";

static i2c_master_dev_handle_t bmi323_handle = NULL;
static bool s_initialized;

/* Read a register or a sequence of registers.
 * BMI323 I2C reads return two dummy bytes before the register data.
 */
static esp_err_t bmi323_read_registers(
    uint8_t reg,
    uint8_t *data,
    size_t data_length)
{
    if (bmi323_handle == NULL || data == NULL || data_length == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t rx_buffer[data_length + BMI323_READ_DUMMY_BYTES];

    esp_err_t err = i2c_bus_lock(BMI323_I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        return err;
    }

    err = i2c_master_transmit_receive(
        bmi323_handle,
        &reg,
        1,
        rx_buffer,
        sizeof(rx_buffer),
        BMI323_I2C_TIMEOUT_MS
    );
    esp_err_t unlock_err = i2c_bus_unlock();

    if (err != ESP_OK) {
        return err;
    }
    if (unlock_err != ESP_OK) {
        return unlock_err;
    }

    for (size_t i = 0; i < data_length; i++) {
        data[i] = rx_buffer[i + BMI323_READ_DUMMY_BYTES];
    }

    return ESP_OK;
}

/* Write one 16-bit BMI323 register. */
static esp_err_t bmi323_write_register(uint8_t reg, uint16_t value)
{
    if (bmi323_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t tx_buffer[3] = {
        reg,
        (uint8_t)(value & 0xFF),
        (uint8_t)((value >> 8) & 0xFF)
    };

    esp_err_t err = i2c_bus_lock(BMI323_I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        return err;
    }

    err = i2c_master_transmit(
        bmi323_handle,
        tx_buffer,
        sizeof(tx_buffer),
        BMI323_I2C_TIMEOUT_MS
    );
    esp_err_t unlock_err = i2c_bus_unlock();
    return (err != ESP_OK) ? err : unlock_err;
}

static esp_err_t bmi323_write_register_retry(
    uint8_t reg,
    uint16_t value,
    const char *operation)
{
    esp_err_t err = ESP_FAIL;

    for (int attempt = 1;
         attempt <= BMI323_WRITE_RETRIES;
         attempt++) {

        err = bmi323_write_register(reg, value);

        if (err == ESP_OK) {
            if (attempt > 1) {
                ESP_LOGI(TAG,
                         "%s succeeded on attempt %d",
                         operation,
                         attempt);
            }

            return ESP_OK;
        }

        ESP_LOGW(TAG,
                 "%s failed on attempt %d/%d: %s",
                 operation,
                 attempt,
                 BMI323_WRITE_RETRIES,
                 esp_err_to_name(err));

        if (err == ESP_ERR_INVALID_ARG || err == ESP_ERR_NO_MEM) {
            return err;
        }

        if (attempt < BMI323_WRITE_RETRIES) {
            vTaskDelay(pdMS_TO_TICKS(BMI323_RETRY_DELAY_MS));
        }
    }

    ESP_LOGE(TAG,
             "%s failed after %d attempts",
             operation,
             BMI323_WRITE_RETRIES);

    return err;
}

static int16_t bmi323_decode_int16(const uint8_t *data)
{
    uint16_t raw = (uint16_t)data[0] |
                   ((uint16_t)data[1] << 8);

    return (int16_t)raw;
}

esp_err_t imu_init(void)
{
    if (s_initialized) {
        return ESP_OK;
    }

    i2c_master_bus_handle_t bus_handle = NULL;

    esp_err_t err = i2c_bus_get_handle(&bus_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to get shared I2C bus: %s",
                 esp_err_to_name(err));
        return err;
    }

    const i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = BMI323_I2C_ADDRESS,
        .scl_speed_hz = 100000
    };

    if (bmi323_handle == NULL) {
        err = i2c_master_bus_add_device(
            bus_handle,
            &device_config,
            &bmi323_handle
        );

        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to add BMI323 to I2C bus: %s",
                     esp_err_to_name(err));
            bmi323_handle = NULL;
            return err;
        }
    }

    /*
     * Reset the BMI323 to establish a known state.
     */
    ESP_LOGI(TAG, "Performing BMI323 soft reset");

    err = bmi323_write_register_retry(
        BMI323_CMD_REG,
        BMI323_SOFT_RESET,
        "BMI323 soft reset"
    );

    if (err != ESP_OK) {
        goto init_failed;
    }

    vTaskDelay(pdMS_TO_TICKS(BMI323_RESET_DELAY_MS));

    /*
     * Verify CHIP_ID.
     * Retry because a single incorrect I2C read must not
     * cause the complete R2 application to restart.
     */
    bool chip_detected = false;

    for (int attempt = 1;
         attempt <= BMI323_CHIP_ID_RETRIES;
         attempt++) {

        uint8_t chip_id_data[2] = {0};

        err = bmi323_read_registers(
            BMI323_CHIP_ID,
            chip_id_data,
            sizeof(chip_id_data)
        );

        if (err == ESP_OK) {

            uint16_t chip_id =
                (uint16_t)chip_id_data[0] |
                ((uint16_t)chip_id_data[1] << 8);

            ESP_LOGI(TAG,
                     "CHIP_ID attempt %d: raw bytes %02X %02X, value 0x%04X",
                     attempt,
                     chip_id_data[0],
                     chip_id_data[1],
                     chip_id);

            if ((chip_id & 0x00FF) == BMI323_EXPECTED_CHIP_ID) {

                chip_detected = true;

                ESP_LOGI(TAG,
                         "BMI323 detected successfully: 0x%04X",
                         chip_id);

                break;
            }

            ESP_LOGW(TAG,
                     "Invalid CHIP_ID on attempt %d",
                     attempt);

        } else {
            ESP_LOGW(TAG,
                     "CHIP_ID I2C read failed on attempt %d: %s",
                     attempt,
                     esp_err_to_name(err));
        }

        if (attempt < BMI323_CHIP_ID_RETRIES) {
            vTaskDelay(pdMS_TO_TICKS(BMI323_RETRY_DELAY_MS));
        }
    }

    if (!chip_detected) {
        ESP_LOGE(TAG,
                 "BMI323 detection failed after %d attempts",
                 BMI323_CHIP_ID_RETRIES);

        err = ESP_ERR_NOT_FOUND;
        goto init_failed;
    }

    /* Enable accelerometer and configure it. */
    err = bmi323_write_register(
        BMI323_ACC_CONF,
        BMI323_ACC_CONFIG
    );

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Accelerometer configuration failed: %s",
                 esp_err_to_name(err));
        goto init_failed;
    }

    /* Enable gyroscope and configure it. */
    err = bmi323_write_register(
        BMI323_GYR_CONF,
        BMI323_GYR_CONFIG
    );

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Gyroscope configuration failed: %s",
                 esp_err_to_name(err));
        goto init_failed;
    }

    /* Allow the sensors to start producing data. */
    vTaskDelay(pdMS_TO_TICKS(50));

    ESP_LOGI(TAG, "Accelerometer configured: 100 Hz, ±4 g");
    ESP_LOGI(TAG, "Gyroscope configured: 100 Hz, ±500 dps");
    ESP_LOGI(TAG, "BMI323 initialization completed");

    s_initialized = true;
    return ESP_OK;

init_failed:
    if (bmi323_handle != NULL) {
        esp_err_t remove_err = i2c_master_bus_rm_device(bmi323_handle);

        if (remove_err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to remove BMI323 I2C device: %s",
                     esp_err_to_name(remove_err));
        }

        bmi323_handle = NULL;
    }

    return err;
}

esp_err_t imu_read(imu_data_t *data)
{
    if (data == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!s_initialized || bmi323_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    /* Six consecutive 16-bit values:
     * Accel X, Y, Z followed by Gyro X, Y, Z.
     */
    uint8_t raw_data[12] = {0};

    esp_err_t err = bmi323_read_registers(
        BMI323_ACC_DATA_X,
        raw_data,
        sizeof(raw_data)
    );

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read sensor data: %s",
                 esp_err_to_name(err));
        return err;
    }

    int16_t acc_x = bmi323_decode_int16(&raw_data[0]);
    int16_t acc_y = bmi323_decode_int16(&raw_data[2]);
    int16_t acc_z = bmi323_decode_int16(&raw_data[4]);

    int16_t gyr_x = bmi323_decode_int16(&raw_data[6]);
    int16_t gyr_y = bmi323_decode_int16(&raw_data[8]);
    int16_t gyr_z = bmi323_decode_int16(&raw_data[10]);

    data->acceleration_g.x = (float)acc_x / BMI323_ACC_LSB_PER_G;
    data->acceleration_g.y = (float)acc_y / BMI323_ACC_LSB_PER_G;
    data->acceleration_g.z = (float)acc_z / BMI323_ACC_LSB_PER_G;

    data->angular_velocity_dps.x =
        (float)gyr_x / BMI323_GYR_LSB_PER_DPS;
    data->angular_velocity_dps.y =
        (float)gyr_y / BMI323_GYR_LSB_PER_DPS;
    data->angular_velocity_dps.z =
        (float)gyr_z / BMI323_GYR_LSB_PER_DPS;

    return ESP_OK;
}

esp_err_t imu_deinit(void)
{
    bool temporary_handle = false;
    if (bmi323_handle == NULL) {
        i2c_master_bus_handle_t bus_handle = NULL;
        esp_err_t err = i2c_bus_get_handle(&bus_handle);
        if (err != ESP_OK) {
            return err;
        }

        const i2c_device_config_t device_config = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = BMI323_I2C_ADDRESS,
            .scl_speed_hz = 100000,
        };
        err = i2c_master_bus_add_device(
            bus_handle,
            &device_config,
            &bmi323_handle);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to register BMI323 for standby reset: %s",
                     esp_err_to_name(err));
            bmi323_handle = NULL;
            return err;
        }
        temporary_handle = true;
    }

    esp_err_t err = bmi323_write_register_retry(
        BMI323_CMD_REG,
        BMI323_SOFT_RESET,
        "BMI323 standby reset");
    if (err != ESP_OK) {
        if (temporary_handle) {
            esp_err_t remove_err =
                i2c_master_bus_rm_device(bmi323_handle);
            if (remove_err != ESP_OK) {
                ESP_LOGE(TAG,
                         "Failed to remove BMI323 standby-reset device: %s",
                         esp_err_to_name(remove_err));
            } else {
                bmi323_handle = NULL;
            }
        }
        return err;
    }

    err = i2c_master_bus_rm_device(bmi323_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to remove BMI323 I2C device: %s",
                 esp_err_to_name(err));
        return err;
    }

    bmi323_handle = NULL;
    s_initialized = false;
    ESP_LOGI(TAG, "BMI323 reset and deinitialized");
    return ESP_OK;
}
