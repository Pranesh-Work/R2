#include "display.h"
#include "audio_input.h"
#include "i2c_bus.h"
#include "imu.h"
#include "touch.h"
#include "tof_sensor.h"
#include "voice_recognition.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define BLUSH_DURATION_MS              3000U
#define EMOTION_DURATION_MS            4000U
#define SLEEP_DURATION_MS              4000U
#define DIZZY_DURATION_MS              3500U
#define DIZZY_COOLDOWN_MS              2000U
#define NORMAL_BLINK_DURATION_MS      15000U
#define SPEED_BLINK_DURATION_MS       10000U
#define MAIN_LOOP_DELAY_MS               20U
#define AUDIO_INPUT_READ_SAMPLES        512U
#define AUDIO_INPUT_READ_TIMEOUT_MS    1000U
#define AUDIO_INPUT_TASK_STACK_SIZE    8192U
#define AUDIO_INPUT_TASK_PRIORITY         4U

/* Tune these if R2 reacts too easily or not easily enough. */
#define SHAKE_ACCEL_DELTA_THRESHOLD_G   2.00f
#define SHAKE_GYRO_THRESHOLD_DPS      2000.0f
#define SHAKE_REQUIRED_HITS                2U

static const char *TAG = "r2_main";
static bool s_voice_recognition_ready;

static void log_psram_heap(void)
{
    const uint32_t psram_caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
    const size_t total_bytes = heap_caps_get_total_size(psram_caps);
    const size_t free_bytes = heap_caps_get_free_size(psram_caps);
    const size_t largest_block = heap_caps_get_largest_free_block(psram_caps);

    ESP_LOGI("R2_PSRAM", "PSRAM available: %s",
             (total_bytes > 0U) ? "yes" : "no");
    ESP_LOGI("R2_PSRAM",
             "Heap total: %u bytes, free: %u bytes, largest free block: %u bytes",
             (unsigned)total_bytes,
             (unsigned)free_bytes,
             (unsigned)largest_block);
}

typedef enum {
    DISPLAY_OFF,
    DISPLAY_NORMAL,
    DISPLAY_EMOTION,
    DISPLAY_SLEEP_ANIMATION,
    DISPLAY_TOUCH_BLUSH,
    DISPLAY_DIZZY,
} r2_display_state_t;

static void enter_standard_mode(TickType_t now,
                                bool *speed_mode_active,
                                TickType_t *mode_started_tick)
{
    *speed_mode_active = false;
    *mode_started_tick = now;

    ESP_ERROR_CHECK(
        display_set_standard_blink_mode(DISPLAY_BLINK_NORMAL));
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

static void audio_input_task(void *parameter)
{
    (void)parameter;

    int32_t samples[AUDIO_INPUT_READ_SAMPLES];

    for (;;) {
        size_t samples_read = 0;
        esp_err_t err = audio_input_read(samples,
                                         AUDIO_INPUT_READ_SAMPLES,
                                         &samples_read,
                                         AUDIO_INPUT_READ_TIMEOUT_MS);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Microphone read failed: %s",
                     esp_err_to_name(err));
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        if (samples_read == 0U) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }

        if (s_voice_recognition_ready) {
            err = voice_recognition_process_samples(samples, samples_read);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "AFE input failed: %s", esp_err_to_name(err));
            }
        }
    }
}

static void start_audio_input(void)
{
    esp_err_t err = audio_input_init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Microphone initialization failed; continuing without it: %s",
                 esp_err_to_name(err));
        return;
    }

    err = voice_recognition_init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG,
                 "ESP-SR AFE initialization failed; continuing with raw audio: %s",
                 esp_err_to_name(err));
    } else {
        s_voice_recognition_ready = true;
    }

    BaseType_t task_result = xTaskCreate(audio_input_task,
                                         "audio_input",
                                         AUDIO_INPUT_TASK_STACK_SIZE,
                                         NULL,
                                         AUDIO_INPUT_TASK_PRIORITY,
                                         NULL);
    if (task_result != pdPASS) {
        ESP_LOGE(TAG, "Failed to create microphone capture task");
        if (s_voice_recognition_ready) {
            err = voice_recognition_deinit();
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "Failed to release ESP-SR AFE: %s",
                         esp_err_to_name(err));
            }
            s_voice_recognition_ready = false;
        }
        err = audio_input_deinit();
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to release microphone I2S channel: %s",
                     esp_err_to_name(err));
        }
    }
}

static bool handle_wake_events(TickType_t now,
                               r2_display_state_t *display_state,
                               bool *speed_mode_active,
                               TickType_t *standard_mode_started_tick)
{
    if (!s_voice_recognition_ready) {
        return false;
    }

    bool wake_detected = false;
    voice_wake_event_t event;
    esp_err_t err;
    do {
        err = voice_recognition_get_wake_event(&event, 0U);
        if (err == ESP_OK) {
            if (event.wakenet_model_index == 1 &&
                event.wake_word_index == 1) {
                ESP_LOGI(TAG,
                         "Wake word detected: Hi, ESP "
                         "(model %d, word %d)",
                         event.wakenet_model_index,
                         event.wake_word_index);
                wake_detected = true;
                ESP_ERROR_CHECK(display_set_power(true));
                *display_state = DISPLAY_NORMAL;
                enter_standard_mode(now,
                                    speed_mode_active,
                                    standard_mode_started_tick);
                ESP_LOGI(TAG,
                         "Action: WakeNet restored normal blinking");
            } else {
                ESP_LOGW(TAG,
                         "WakeNet event has unknown indices: "
                         "model %d, word %d",
                         event.wakenet_model_index,
                         event.wake_word_index);
            }
        }
    } while (err == ESP_OK);

    if (err != ESP_ERR_TIMEOUT) {
        ESP_LOGW(TAG, "Failed to receive WakeNet event: %s",
                 esp_err_to_name(err));
    }

    return wake_detected;
}

static const char *command_name(int command_id)
{
    switch (command_id) {
    case 1:
        return "MOVE FRONT";
    case 2:
        return "MOVE BACK";
    case 3:
        return "TURN LEFT";
    case 4:
        return "TURN RIGHT";
    case 5:
        return "STOP";
    case 6:
        return "BE HAPPY";
    case 7:
        return "BE SAD";
    case 8:
        return "BE ANGRY";
    case 9:
        return "BE SURPRISED";
    case 10:
        return "GO TO SLEEP";
    case 11:
        return "WAKE UP";
    case 12:
        return "ENJOY";
    default:
        return NULL;
    }
}

static bool handle_command_events(TickType_t now,
                                  r2_display_state_t *display_state,
                                  TickType_t *display_state_started_tick,
                                  bool *speed_mode_active,
                                  TickType_t *standard_mode_started_tick)
{
    if (!s_voice_recognition_ready ||
        !voice_recognition_multinet_ready()) {
        return false;
    }

    bool display_command_handled = false;
    voice_command_event_t event;
    esp_err_t err;
    do {
        err = voice_recognition_get_command_event(&event, 0U);
        if (err == ESP_OK) {
            const char *name = command_name(event.command_id);
            if (name == NULL) {
                ESP_LOGW(TAG, "MultiNet returned unknown command ID %d",
                         event.command_id);
                continue;
            }

            ESP_LOGI(TAG, "MultiNet recognized: %s (ID %d)",
                     name, event.command_id);

            display_emotion_t emotion;
            const char *emotion_name = NULL;
            switch (event.command_id) {
            case 6:
                emotion = DISPLAY_EMOTION_HAPPY;
                emotion_name = "happy";
                break;
            case 7:
                emotion = DISPLAY_EMOTION_SAD;
                emotion_name = "sad";
                break;
            case 8:
                emotion = DISPLAY_EMOTION_ANGRY;
                emotion_name = "angry";
                break;
            case 9:
                emotion = DISPLAY_EMOTION_SURPRISED;
                emotion_name = "surprised";
                break;
            case 10:
                display_command_handled = true;
                if (*display_state == DISPLAY_OFF) {
                    continue;
                }

                ESP_ERROR_CHECK(
                    display_set_emotion(DISPLAY_EMOTION_SLEEPY));
                *display_state = DISPLAY_SLEEP_ANIMATION;
                *display_state_started_tick = now;
                *speed_mode_active = false;
                ESP_LOGI(TAG,
                         "Action: Showing sleep animation for %u ms",
                         (unsigned)SLEEP_DURATION_MS);
                continue;
            case 11:
                display_command_handled = true;
                if (*display_state == DISPLAY_OFF) {
                    continue;
                }

                *display_state = DISPLAY_NORMAL;
                enter_standard_mode(now,
                                    speed_mode_active,
                                    standard_mode_started_tick);
                ESP_LOGI(TAG, "Action: Returning to normal blinking");
                continue;
            default:
                continue;
            }

            display_command_handled = true;
            if (*display_state == DISPLAY_OFF ||
                *display_state == DISPLAY_SLEEP_ANIMATION) {
                continue;
            }

            ESP_ERROR_CHECK(display_set_emotion(emotion));
            *speed_mode_active = false;
            *display_state = DISPLAY_EMOTION;
            *display_state_started_tick = now;
            ESP_LOGI(TAG, "Action: Displaying %s emotion for %u ms",
                     emotion_name,
                     (unsigned)EMOTION_DURATION_MS);
        }
    } while (err == ESP_OK);

    if (err != ESP_ERR_TIMEOUT) {
        ESP_LOGW(TAG, "Failed to receive MultiNet command event: %s",
                 esp_err_to_name(err));
    }

    return display_command_handled;
}

void app_main(void)
{
    r2_display_state_t display_state = DISPLAY_OFF;

    bool was_touched = false;
    bool speed_mode_active = false;
    bool previous_imu_sample_valid = false;
    unsigned int shake_hits = 0;

    imu_vector3_t previous_acceleration = {0};
    imu_data_t imu_data = {0};

    TickType_t now;
    TickType_t state_started_tick = 0;
    TickType_t standard_mode_started_tick = 0;
    TickType_t last_shake_tick = 0;

    ESP_LOGI(TAG, "Starting R2 touch, emotion and shake reaction system");
    log_psram_heap();

    ESP_ERROR_CHECK(i2c_bus_init());
    ESP_LOGI(TAG, "Initializing BMI323 IMU");
    ESP_ERROR_CHECK(imu_init());
    ESP_ERROR_CHECK(display_init());
    ESP_ERROR_CHECK(touch_init());
    esp_err_t tof_err = tof_sensor_init();
    if (tof_err != ESP_OK) {
        ESP_LOGE(TAG, "VL53L5CX initialization failed; continuing without ToF: %s",
                 esp_err_to_name(tof_err));
    }
    start_audio_input();

    now = xTaskGetTickCount();
    standard_mode_started_tick = now;

    for (;;) {
        bool is_touched = false;
        bool imu_sample_valid = false;
        now = xTaskGetTickCount();

        const bool wake_detected = handle_wake_events(
            now,
            &display_state,
            &speed_mode_active,
            &standard_mode_started_tick);
        const bool display_command_handled = handle_command_events(
            now,
            &display_state,
            &state_started_tick,
            &speed_mode_active,
            &standard_mode_started_tick);

        ESP_ERROR_CHECK(touch_read(&is_touched));

        esp_err_t imu_err = imu_read(&imu_data);
        if (imu_err == ESP_OK) {
            imu_sample_valid = true;
        } else {
            ESP_LOGW(TAG, "IMU read failed: %s", esp_err_to_name(imu_err));
            shake_hits = 0;
            previous_imu_sample_valid = false;
        }

        if (!wake_detected && !display_command_handled &&
            is_touched && !was_touched &&
            display_state == DISPLAY_NORMAL) {
            display_state = DISPLAY_TOUCH_BLUSH;
            state_started_tick = now;

            ESP_ERROR_CHECK(display_set_emotion(DISPLAY_EMOTION_BLUSH));

            ESP_LOGI(TAG,
                     "Touch detected: displaying blush for %u ms",
                     (unsigned)BLUSH_DURATION_MS);
        }

        was_touched = is_touched;

        if (imu_sample_valid && display_state == DISPLAY_NORMAL) {
            bool shake = shake_detected(&imu_data,
                                        &previous_acceleration,
                                        &previous_imu_sample_valid,
                                        &shake_hits);

            bool cooldown_complete =
                (last_shake_tick == 0) ||
                ((now - last_shake_tick) >= pdMS_TO_TICKS(DIZZY_COOLDOWN_MS));

            if (shake && cooldown_complete) {
                display_state = DISPLAY_DIZZY;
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

        if (display_state == DISPLAY_DIZZY) {
            if ((now - state_started_tick) >=
                pdMS_TO_TICKS(DIZZY_DURATION_MS)) {
                display_state = DISPLAY_NORMAL;
                enter_standard_mode(now, &speed_mode_active,
                                    &standard_mode_started_tick);
            }
        } else if (display_state == DISPLAY_TOUCH_BLUSH) {
            if ((now - state_started_tick) >=
                pdMS_TO_TICKS(BLUSH_DURATION_MS)) {
                display_state = DISPLAY_NORMAL;
                enter_standard_mode(now, &speed_mode_active,
                                    &standard_mode_started_tick);
            }
        } else if (display_state == DISPLAY_EMOTION) {
            if ((now - state_started_tick) >=
                pdMS_TO_TICKS(EMOTION_DURATION_MS)) {
                display_state = DISPLAY_NORMAL;
                enter_standard_mode(now, &speed_mode_active,
                                    &standard_mode_started_tick);
            }
        } else if (display_state == DISPLAY_SLEEP_ANIMATION) {
            if ((now - state_started_tick) >=
                pdMS_TO_TICKS(SLEEP_DURATION_MS)) {
                ESP_ERROR_CHECK(display_set_power(false));
                display_state = DISPLAY_OFF;
                ESP_LOGI(TAG, "Action: OLED off after sleep animation");
            }
        } else if (display_state == DISPLAY_NORMAL) {
            TickType_t mode_elapsed =
                now - standard_mode_started_tick;

            if (!speed_mode_active &&
                mode_elapsed >= pdMS_TO_TICKS(NORMAL_BLINK_DURATION_MS)) {
                speed_mode_active = true;
                standard_mode_started_tick = now;

                ESP_ERROR_CHECK(
                    display_set_standard_blink_mode(DISPLAY_BLINK_SPEED));
            } else if (speed_mode_active &&
                       mode_elapsed >=
                       pdMS_TO_TICKS(SPEED_BLINK_DURATION_MS)) {
                speed_mode_active = false;
                standard_mode_started_tick = now;

                ESP_ERROR_CHECK(
                    display_set_standard_blink_mode(DISPLAY_BLINK_NORMAL));
            }
        }

        ESP_ERROR_CHECK(display_update());
        vTaskDelay(pdMS_TO_TICKS(MAIN_LOOP_DELAY_MS));
    }
}
