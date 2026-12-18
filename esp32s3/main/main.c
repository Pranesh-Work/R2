#include "display.h"
#include "i2c_bus.h"
#include "imu.h"
#include "touch.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define BLUSH_DURATION_MS              3000U
#define EMOTION_DURATION_MS            5000U
#define DIZZY_DURATION_MS              3500U
#define DIZZY_COOLDOWN_MS              2000U
#define NORMAL_BLINK_DURATION_MS      15000U
#define SPEED_BLINK_DURATION_MS       10000U
#define MAIN_LOOP_DELAY_MS               20U
#define IMU_LOG_INTERVAL_MS             500U

/* Tune these if R2 reacts too easily or not easily enough. */
#define SHAKE_ACCEL_DELTA_THRESHOLD_G   2.00f
#define SHAKE_GYRO_THRESHOLD_DPS      2000.0f
#define SHAKE_REQUIRED_HITS                2U

static const char *TAG = "r2_main";

static const display_emotion_t s_emotion_sequence[] = {
    DISPLAY_EMOTION_HAPPY,
    DISPLAY_EMOTION_SAD,
    DISPLAY_EMOTION_ANGRY,
    DISPLAY_EMOTION_SLEEPY,
    DISPLAY_EMOTION_SURPRISED,
};

static const char *s_emotion_names[] = {
    "happy",
    "sad",
    "angry",
    "sleepy",
    "surprised",
};

typedef enum {
    R2_STATE_STANDARD,
    R2_STATE_BLUSH,
    R2_STATE_EMOTION,
    R2_STATE_DIZZY,
} r2_state_t;

static void enter_standard_mode(TickType_t now,
                                bool *speed_mode_active,
                                TickType_t *mode_started_tick)
{
    *speed_mode_active = false;
    *mode_started_tick = now;

    ESP_ERROR_CHECK(
        display_set_standard_blink_mode(DISPLAY_BLINK_NORMAL));

    ESP_LOGI(TAG, "Entering standard mode: normal blinking");
}

static float vector_magnitude(float x, float y, float z)
{
    return sqrtf((x * x) + (y * y) + (z * z));
}

static bool shake_detected(const imu_data_t *current,
                           imu_vector3_t *previous_acceleration,
                           bool *previous_sample_valid,
                           unsigned int *consecutive_hits)
{
    float gyro_magnitude = vector_magnitude(
        current->angular_velocity_dps.x,
        current->angular_velocity_dps.y,
        current->angular_velocity_dps.z);

    bool threshold_crossed = false;

    if (*previous_sample_valid) {
        float delta_x = current->acceleration_g.x - previous_acceleration->x;
        float delta_y = current->acceleration_g.y - previous_acceleration->y;
        float delta_z = current->acceleration_g.z - previous_acceleration->z;
        float acceleration_delta = vector_magnitude(delta_x, delta_y, delta_z);

        threshold_crossed =
            (acceleration_delta >= SHAKE_ACCEL_DELTA_THRESHOLD_G) ||
            (gyro_magnitude >= SHAKE_GYRO_THRESHOLD_DPS);
    }

    *previous_acceleration = current->acceleration_g;
    *previous_sample_valid = true;

    if (threshold_crossed) {
        if (*consecutive_hits < SHAKE_REQUIRED_HITS) {
            (*consecutive_hits)++;
        }
    } else {
        *consecutive_hits = 0;
    }

    if (*consecutive_hits >= SHAKE_REQUIRED_HITS) {
        *consecutive_hits = 0;
        return true;
    }

    return false;
}

static void log_imu_data(const imu_data_t *imu_data)
{
    ESP_LOGI("R2_IMU",
             "ACC [g] X: %.3f Y: %.3f Z: %.3f | "
             "GYR [dps] X: %.2f Y: %.2f Z: %.2f",
             (double)imu_data->acceleration_g.x,
             (double)imu_data->acceleration_g.y,
             (double)imu_data->acceleration_g.z,
             (double)imu_data->angular_velocity_dps.x,
             (double)imu_data->angular_velocity_dps.y,
             (double)imu_data->angular_velocity_dps.z);
}

void app_main(void)
{
    const size_t emotion_count =
        sizeof(s_emotion_sequence) / sizeof(s_emotion_sequence[0]);

    size_t next_emotion_index = 0;
    display_emotion_t pending_emotion = DISPLAY_EMOTION_HAPPY;

    r2_state_t state = R2_STATE_STANDARD;

    bool was_touched = false;
    bool speed_mode_active = false;
    bool previous_imu_sample_valid = false;
    unsigned int shake_hits = 0;

    imu_vector3_t previous_acceleration = {0};
    imu_data_t imu_data = {0};

    TickType_t now;
    TickType_t state_started_tick = 0;
    TickType_t standard_mode_started_tick = 0;
    TickType_t last_imu_log_tick = 0;
    TickType_t last_shake_tick = 0;

    ESP_LOGI(TAG, "Starting R2 touch, emotion and shake reaction system");

    ESP_ERROR_CHECK(i2c_bus_init());
    ESP_LOGI(TAG, "Initializing BMI323 IMU");
    ESP_ERROR_CHECK(imu_init());
    ESP_ERROR_CHECK(display_init());
    ESP_ERROR_CHECK(touch_init());

    now = xTaskGetTickCount();
    last_imu_log_tick = now;
    enter_standard_mode(now, &speed_mode_active,
                        &standard_mode_started_tick);

    for (;;) {
        bool is_touched = false;
        bool imu_sample_valid = false;
        now = xTaskGetTickCount();

        ESP_ERROR_CHECK(touch_read(&is_touched));

        esp_err_t imu_err = imu_read(&imu_data);
        if (imu_err == ESP_OK) {
            imu_sample_valid = true;
        } else {
            ESP_LOGW(TAG, "IMU read failed: %s", esp_err_to_name(imu_err));
            shake_hits = 0;
            previous_imu_sample_valid = false;
        }

        if (is_touched && !was_touched && state != R2_STATE_BLUSH &&
            state != R2_STATE_DIZZY) {
            pending_emotion = s_emotion_sequence[next_emotion_index];
            next_emotion_index =
                (next_emotion_index + 1U) % emotion_count;

            state = R2_STATE_BLUSH;
            state_started_tick = now;

            ESP_ERROR_CHECK(display_set_emotion(DISPLAY_EMOTION_BLUSH));

            ESP_LOGI(TAG,
                     "Touch detected: blush for %u ms; next emotion: %s",
                     (unsigned)BLUSH_DURATION_MS,
                     s_emotion_names[(next_emotion_index + emotion_count - 1U)
                                     % emotion_count]);
        }

        was_touched = is_touched;

        if (imu_sample_valid && state == R2_STATE_STANDARD) {
            bool shake = shake_detected(&imu_data,
                                        &previous_acceleration,
                                        &previous_imu_sample_valid,
                                        &shake_hits);

            bool cooldown_complete =
                (last_shake_tick == 0) ||
                ((now - last_shake_tick) >= pdMS_TO_TICKS(DIZZY_COOLDOWN_MS));

            if (shake && cooldown_complete) {
                state = R2_STATE_DIZZY;
                state_started_tick = now;
                last_shake_tick = now;
                speed_mode_active = false;

                ESP_ERROR_CHECK(display_start_dizzy_animation());
                ESP_LOGI(TAG, "Shake detected: playing dizzy animation");
            }
        } else if (imu_sample_valid) {
            previous_acceleration = imu_data.acceleration_g;
            previous_imu_sample_valid = true;
            shake_hits = 0;
        }

        if (state == R2_STATE_DIZZY) {
            if ((now - state_started_tick) >=
                pdMS_TO_TICKS(DIZZY_DURATION_MS)) {
                state = R2_STATE_STANDARD;
                enter_standard_mode(now, &speed_mode_active,
                                    &standard_mode_started_tick);
                ESP_LOGI(TAG, "Dizzy reaction finished; returning to normal");
            }
        } else if (state == R2_STATE_BLUSH) {
            if ((now - state_started_tick) >=
                pdMS_TO_TICKS(BLUSH_DURATION_MS)) {
                state = R2_STATE_EMOTION;
                state_started_tick = now;

                ESP_ERROR_CHECK(display_set_emotion(pending_emotion));

                ESP_LOGI(TAG, "Showing %s emotion for %u ms",
                         s_emotion_names[(next_emotion_index +
                                          emotion_count - 1U) % emotion_count],
                         (unsigned)EMOTION_DURATION_MS);
            }
        } else if (state == R2_STATE_EMOTION) {
            if ((now - state_started_tick) >=
                pdMS_TO_TICKS(EMOTION_DURATION_MS)) {
                state = R2_STATE_STANDARD;
                enter_standard_mode(now, &speed_mode_active,
                                    &standard_mode_started_tick);
            }
        } else if (state == R2_STATE_STANDARD) {
            TickType_t mode_elapsed =
                now - standard_mode_started_tick;

            if (!speed_mode_active &&
                mode_elapsed >= pdMS_TO_TICKS(NORMAL_BLINK_DURATION_MS)) {
                speed_mode_active = true;
                standard_mode_started_tick = now;

                ESP_ERROR_CHECK(
                    display_set_standard_blink_mode(DISPLAY_BLINK_SPEED));

                ESP_LOGI(TAG, "Switching to speed blinking for 10 seconds");
            } else if (speed_mode_active &&
                       mode_elapsed >=
                       pdMS_TO_TICKS(SPEED_BLINK_DURATION_MS)) {
                speed_mode_active = false;
                standard_mode_started_tick = now;

                ESP_ERROR_CHECK(
                    display_set_standard_blink_mode(DISPLAY_BLINK_NORMAL));

                ESP_LOGI(TAG, "Switching to normal blinking for 15 seconds");
            }
        }

        if (imu_sample_valid &&
            (now - last_imu_log_tick) >=
                pdMS_TO_TICKS(IMU_LOG_INTERVAL_MS)) {
            last_imu_log_tick = now;
            log_imu_data(&imu_data);
        }

        ESP_ERROR_CHECK(display_update());
        vTaskDelay(pdMS_TO_TICKS(MAIN_LOOP_DELAY_MS));
    }
}
