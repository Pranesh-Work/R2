#include "display.h"
#include "audio_input.h"
#include "i2c_bus.h"
#include "imu.h"
#include "touch.h"
#include "tof_sensor.h"
#include "obstacle_detection.h"
#include "spatial_analysis.h"
#include "r2_dashboard.h"
#include "voice_recognition.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#define BLUSH_DURATION_MS              3000U
#define EMOTION_DURATION_MS            4000U
#define SLEEP_DURATION_MS              4000U
#define DIZZY_DURATION_MS              3500U
#define DIZZY_COOLDOWN_MS              2000U
#define NORMAL_BLINK_DURATION_MS      15000U
#define NORMAL_MODE_SETTLE_MS           500U
#define SPEED_BLINK_DURATION_MS       10000U
#define MAIN_LOOP_DELAY_MS               20U
#define AUDIO_INPUT_READ_SAMPLES        512U
#define AUDIO_INPUT_READ_TIMEOUT_MS    1000U
#define AUDIO_INPUT_TASK_STACK_SIZE    8192U
#define AUDIO_INPUT_TASK_PRIORITY         4U
#define PERIPHERAL_MANAGER_TASK_STACK_SIZE 6144U
#define PERIPHERAL_MANAGER_TASK_PRIORITY     2U
#define PERIPHERAL_ACTIVATE_NOTIFICATION (1UL << 0)
#define PERIPHERAL_DEACTIVATE_NOTIFICATION (1UL << 1)
#define PERIPHERAL_MOTION_MODE_NOTIFICATION (1UL << 2)
#define PERIPHERAL_NORMAL_MODE_NOTIFICATION (1UL << 3)
#define PERIPHERAL_NOTIFICATION_MASK \
    (PERIPHERAL_ACTIVATE_NOTIFICATION | PERIPHERAL_DEACTIVATE_NOTIFICATION | \
     PERIPHERAL_MOTION_MODE_NOTIFICATION | \
     PERIPHERAL_NORMAL_MODE_NOTIFICATION)
#define PERIPHERAL_EVENT_QUEUE_LENGTH       4U
#define MOTION_SHUTDOWN_RETRY_MS           250U

/* Tune these if R2 reacts too easily or not easily enough. */
#define SHAKE_ACCEL_DELTA_THRESHOLD_G   2.00f
#define SHAKE_GYRO_THRESHOLD_DPS      2000.0f
#define SHAKE_REQUIRED_HITS                2U

static const char *TAG = "r2_main";
static bool s_voice_recognition_ready;

static esp_err_t initialize_nvs(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
        err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG,
                 "NVS requires recovery; erasing the NVS partition before retry");
        err = nvs_flash_erase();
        if (err == ESP_OK) {
            err = nvs_flash_init();
        }
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS initialization failed: %s", esp_err_to_name(err));
    }
    return err;
}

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

typedef enum {
    R2_STATE_STANDBY,
    R2_STATE_ACTIVATING,
    R2_STATE_ACTIVE,
    R2_STATE_MOTION_ACTIVATING,
    R2_STATE_MOTION_ACTIVE,
    R2_STATE_MOTION_DEACTIVATING,
    R2_STATE_DEACTIVATING,
} r2_operating_state_t;

typedef enum {
    R2_MODE_REQUEST_NONE,
    R2_MODE_REQUEST_MOTION,
    R2_MODE_REQUEST_NORMAL,
} r2_mode_request_t;

typedef enum {
    PERIPHERAL_EVENT_ACTIVE,
    PERIPHERAL_EVENT_MOTION_ACTIVE,
    PERIPHERAL_EVENT_MOTION_STOPPED,
    PERIPHERAL_EVENT_STANDBY,
} peripheral_event_kind_t;

typedef struct {
    peripheral_event_kind_t kind;
    bool succeeded;
    bool imu_ready;
    bool touch_ready;
    bool tof_ready;
    bool spatial_ready;
    bool multinet_ready;
    bool peripherals_off;
} peripheral_event_t;

static TaskHandle_t s_peripheral_manager_task;
static QueueHandle_t s_peripheral_event_queue;
static r2_operating_state_t s_operating_state = R2_STATE_STANDBY;
static bool s_dashboard_ready;
static bool s_touch_initialized;
static bool s_motion_imu_initialized;
static bool s_motion_tof_initialized;
static bool s_motion_spatial_initialized;

static bool state_is_active(r2_operating_state_t state)
{
    return state == R2_STATE_ACTIVE || state == R2_STATE_MOTION_ACTIVE;
}

static bool state_has_touch(r2_operating_state_t state)
{
    return state_is_active(state) ||
           state == R2_STATE_MOTION_ACTIVATING ||
           state == R2_STATE_MOTION_DEACTIVATING;
}

static bool state_is_motion(r2_operating_state_t state)
{
    return state == R2_STATE_MOTION_ACTIVE;
}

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

static bool handle_wake_events(void)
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
    case 13:
        return "MOTION MODE ON";
    case 14:
        return "MOTION MODE OFF";
    default:
        return NULL;
    }
}

static bool handle_command_events(TickType_t now,
                                  r2_operating_state_t operating_state,
                                  r2_display_state_t *display_state,
                                  TickType_t *display_state_started_tick,
                                  bool *speed_mode_active,
                                  TickType_t *standard_mode_started_tick,
                                  bool *sleep_requested,
                                  r2_mode_request_t *mode_request)
{
    if (!state_is_active(operating_state) ||
        !s_voice_recognition_ready ||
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
                    ESP_ERROR_CHECK(display_set_power(true));
                }
                ESP_ERROR_CHECK(
                    display_set_emotion(DISPLAY_EMOTION_SLEEPY));
                *display_state = DISPLAY_SLEEP_ANIMATION;
                *display_state_started_tick = now;
                *speed_mode_active = false;
                *sleep_requested = true;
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
            case 13:
                display_command_handled = true;
                if (operating_state == R2_STATE_ACTIVE &&
                    mode_request != NULL) {
                    *mode_request = R2_MODE_REQUEST_MOTION;
                }
                continue;
            case 14:
                display_command_handled = true;
                if (operating_state == R2_STATE_MOTION_ACTIVE &&
                    mode_request != NULL) {
                    *mode_request = R2_MODE_REQUEST_NORMAL;
                }
                continue;
            default:
                continue;
            }

            display_command_handled = true;
            if (*display_state == DISPLAY_SLEEP_ANIMATION) {
                continue;
            }
            if (*display_state == DISPLAY_OFF) {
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
        if (*sleep_requested ||
            (mode_request != NULL &&
             *mode_request != R2_MODE_REQUEST_NONE)) {
            break;
        }
    } while (err == ESP_OK);

    if (err != ESP_ERR_TIMEOUT) {
        ESP_LOGW(TAG, "Failed to receive MultiNet command event: %s",
                 esp_err_to_name(err));
    }

    return display_command_handled;
}

static void peripheral_manager_send_event(const peripheral_event_t *event)
{
    if (xQueueSend(s_peripheral_event_queue, event, 0U) != pdTRUE) {
        ESP_LOGE(TAG, "Peripheral state event queue is full");
    }
}

static bool peripheral_manager_stop_motion_sensors(void)
{
    bool stopped = true;

    if (s_motion_tof_initialized || tof_sensor_is_initialized()) {
        esp_err_t err = tof_sensor_deinit();
        if (err == ESP_OK) {
            s_motion_tof_initialized = false;
        } else {
            stopped = false;
            ESP_LOGE("R2_STATE", "Failed to stop/deinitialize VL53L5CX: %s",
                     esp_err_to_name(err));
        }
    }

    if (s_motion_imu_initialized) {
        esp_err_t err = imu_deinit();
        if (err == ESP_OK) {
            s_motion_imu_initialized = false;
        } else {
            stopped = false;
            ESP_LOGE("R2_STATE", "Failed to deinitialize BMI323: %s",
                     esp_err_to_name(err));
        }
    }

    if (s_motion_spatial_initialized) {
        esp_err_t err = spatial_analysis_deinit();
        if (err == ESP_OK) {
            s_motion_spatial_initialized = false;
        } else {
            stopped = false;
            ESP_LOGE("R2_STATE", "Failed to deinitialize spatial analysis: %s",
                     esp_err_to_name(err));
        }
    }

    return stopped;
}

static void peripheral_manager_deactivate(void)
{
    ESP_LOGI("R2_STATE", "Stopping active peripherals and releasing MultiNet");
    bool peripherals_off = true;

    if (s_voice_recognition_ready) {
        esp_err_t err = voice_recognition_release_multinet();
        if (err != ESP_OK) {
            peripherals_off = false;
            ESP_LOGE("R2_STATE", "Failed to release MultiNet: %s",
                     esp_err_to_name(err));
        }
    }

    if (!peripheral_manager_stop_motion_sensors()) {
        peripherals_off = false;
    }

    if (s_touch_initialized) {
        esp_err_t err = touch_deinit();
        if (err == ESP_OK) {
            s_touch_initialized = false;
        } else {
            peripherals_off = false;
            ESP_LOGE("R2_STATE", "Failed to stop TTP223: %s",
                     esp_err_to_name(err));
        }
    }

    const peripheral_event_t event = {
        .kind = PERIPHERAL_EVENT_STANDBY,
        .peripherals_off = peripherals_off,
    };
    peripheral_manager_send_event(&event);
}

static void peripheral_manager_activate(void)
{
    ESP_LOGI("R2_STATE", "Activating touch and MultiNet");

    esp_err_t touch_err = ESP_OK;
    if (!s_touch_initialized) {
        touch_err = touch_init();
        s_touch_initialized = touch_err == ESP_OK;
    }
    if (touch_err != ESP_OK) {
        ESP_LOGE("R2_STATE", "TTP223 activation failed: %s",
                 esp_err_to_name(touch_err));
    }

    esp_err_t multinet_err = ESP_FAIL;
    if (s_voice_recognition_ready) {
        multinet_err = voice_recognition_prepare_multinet();
        if (multinet_err == ESP_OK) {
            multinet_err = voice_recognition_set_multinet_enabled(true);
        }
    }
    if (multinet_err != ESP_OK) {
        ESP_LOGE("R2_STATE", "MultiNet activation failed: %s",
                 esp_err_to_name(multinet_err));
    }

    const peripheral_event_t event = {
        .kind = PERIPHERAL_EVENT_ACTIVE,
        .succeeded = touch_err == ESP_OK && multinet_err == ESP_OK,
        .touch_ready = s_touch_initialized,
        .multinet_ready = multinet_err == ESP_OK,
    };
    peripheral_manager_send_event(&event);
}

static bool peripheral_manager_start_motion_sensors(void)
{
    esp_err_t err = imu_init();
    if (err != ESP_OK) {
        ESP_LOGE("R2_STATE", "BMI323 activation failed: %s",
                 esp_err_to_name(err));
        return false;
    }
    s_motion_imu_initialized = true;

    if (!tof_sensor_is_initialized()) {
        esp_err_t pause_err = display_set_updates_enabled(false);
        if (pause_err != ESP_OK) {
            ESP_LOGE("R2_STATE", "Could not pause OLED updates for ToF init: %s",
                     esp_err_to_name(pause_err));
            (void)peripheral_manager_stop_motion_sensors();
            return false;
        }

        err = tof_sensor_init();
        s_motion_tof_initialized = err == ESP_OK;
        if (err != ESP_OK) {
            esp_err_t cleanup_err = tof_sensor_deinit();
            if (cleanup_err != ESP_OK) {
                s_motion_tof_initialized = true;
                ESP_LOGE("R2_STATE",
                         "VL53L5CX initialization cleanup failed: %s",
                         esp_err_to_name(cleanup_err));
            }
        }
        esp_err_t resume_err = display_set_updates_enabled(true);
        if (err != ESP_OK) {
            ESP_LOGE("R2_STATE", "VL53L5CX initialization failed: %s",
                     esp_err_to_name(err));
        }
        if (resume_err != ESP_OK) {
            ESP_LOGE("R2_STATE", "Could not resume OLED updates after ToF init: %s",
                     esp_err_to_name(resume_err));
        }
        if (err != ESP_OK || resume_err != ESP_OK) {
            (void)peripheral_manager_stop_motion_sensors();
            return false;
        }
    }

    err = tof_sensor_start_ranging();
    if (err != ESP_OK) {
        ESP_LOGE("R2_STATE", "VL53L5CX ranging failed to start: %s",
                 esp_err_to_name(err));
        (void)peripheral_manager_stop_motion_sensors();
        return false;
    }

    const spatial_analysis_config_t config = {
        .occupancy_threshold_mm =
            SPATIAL_ANALYSIS_DEFAULT_OCCUPANCY_THRESHOLD_MM,
    };
    err = spatial_analysis_init(&config);
    if (err != ESP_OK) {
        ESP_LOGE("R2_STATE", "Spatial analysis initialization failed: %s",
                 esp_err_to_name(err));
        (void)peripheral_manager_stop_motion_sensors();
        return false;
    }
    s_motion_spatial_initialized = true;

    return true;
}

static void peripheral_manager_enter_motion_mode(void)
{
    ESP_LOGI("R2_STATE", "Initializing BMI323 and VL53L5CX for motion mode");
    bool succeeded = peripheral_manager_start_motion_sensors();

    const peripheral_event_t event = {
        .kind = PERIPHERAL_EVENT_MOTION_ACTIVE,
        .succeeded = succeeded,
        .imu_ready = s_motion_imu_initialized,
        .touch_ready = s_touch_initialized,
        .tof_ready = s_motion_tof_initialized,
        .spatial_ready = s_motion_spatial_initialized,
    };
    peripheral_manager_send_event(&event);
}

static void peripheral_manager_enter_normal_mode(void)
{
    ESP_LOGI("R2_STATE", "Stopping motion-mode sensors; retaining ACTIVE UI");
    bool succeeded = peripheral_manager_stop_motion_sensors();

    const peripheral_event_t event = {
        .kind = PERIPHERAL_EVENT_MOTION_STOPPED,
        .succeeded = succeeded,
        .touch_ready = s_touch_initialized,
    };
    peripheral_manager_send_event(&event);
}

static void peripheral_manager_task(void *parameter)
{
    (void)parameter;

    for (;;) {
        uint32_t notifications = 0U;
        if (xTaskNotifyWait(0U,
                            PERIPHERAL_NOTIFICATION_MASK,
                            &notifications,
                            portMAX_DELAY) != pdTRUE) {
            continue;
        }

        if ((notifications & PERIPHERAL_DEACTIVATE_NOTIFICATION) != 0U) {
            peripheral_manager_deactivate();
            continue;
        }
        if ((notifications & PERIPHERAL_MOTION_MODE_NOTIFICATION) != 0U) {
            peripheral_manager_enter_motion_mode();
            continue;
        }
        if ((notifications & PERIPHERAL_NORMAL_MODE_NOTIFICATION) != 0U) {
            peripheral_manager_enter_normal_mode();
            continue;
        }
        if ((notifications & PERIPHERAL_ACTIVATE_NOTIFICATION) == 0U) {
            continue;
        }

        peripheral_manager_activate();
    }
}

static void begin_activation(TickType_t now,
                             r2_display_state_t *display_state,
                             bool *speed_mode_active,
                             TickType_t *standard_mode_started_tick,
                             TickType_t *activation_notify_tick,
                             bool *activation_notify_pending)
{
    ESP_LOGI("R2_STATE", "Restoring NORMAL MODE emotion");
    ESP_ERROR_CHECK(display_set_power(true));
    *display_state = DISPLAY_NORMAL;
    enter_standard_mode(now,
                        speed_mode_active,
                        standard_mode_started_tick);
    s_operating_state = R2_STATE_ACTIVATING;
    *activation_notify_tick =
        now + pdMS_TO_TICKS(NORMAL_MODE_SETTLE_MS);
    *activation_notify_pending = true;
}

static r2_dashboard_status_t dashboard_status_for_state(
    r2_operating_state_t operating_state,
    r2_display_state_t display_state)
{
    if (operating_state == R2_STATE_STANDBY ||
        operating_state == R2_STATE_DEACTIVATING) {
        return R2_DASHBOARD_STATUS_SLEEP;
    }
    if (operating_state == R2_STATE_MOTION_DEACTIVATING) {
        return R2_DASHBOARD_STATUS_AWAKE;
    }
    if (display_state == DISPLAY_DIZZY) {
        return R2_DASHBOARD_STATUS_DIZZY;
    }
    if (display_state == DISPLAY_EMOTION) {
        display_emotion_t emotion;
        if (display_get_emotion(&emotion) == ESP_OK) {
            switch (emotion) {
            case DISPLAY_EMOTION_HAPPY:
                return R2_DASHBOARD_STATUS_HAPPY;
            case DISPLAY_EMOTION_SAD:
                return R2_DASHBOARD_STATUS_SAD;
            case DISPLAY_EMOTION_ANGRY:
                return R2_DASHBOARD_STATUS_ANGRY;
            case DISPLAY_EMOTION_SURPRISED:
                return R2_DASHBOARD_STATUS_SURPRISED;
            default:
                break;
            }
        }
    }
    if (operating_state == R2_STATE_MOTION_ACTIVE) {
        return R2_DASHBOARD_STATUS_MOTION;
    }
    return R2_DASHBOARD_STATUS_AWAKE;
}

static void publish_dashboard_state(
    r2_dashboard_status_t status,
    bool motion_mode,
    bool imu_valid,
    const imu_data_t *imu_data,
    uint32_t imu_sequence,
    uint64_t imu_timestamp_ms,
    bool dizzy,
    const spatial_analysis_result_t *spatial_result)
{
    if (!s_dashboard_ready) {
        return;
    }

    r2_dashboard_data_t data = {
        .status = status,
        .motion_mode = motion_mode,
        .timestamp_ms = (uint64_t)(esp_timer_get_time() / 1000),
        .dizzy = dizzy,
    };

    if (data.motion_mode && spatial_result != NULL &&
        spatial_result->has_frame) {
        data.has_tof_data = true;
        data.tof_frame_number = spatial_result->source_frame_number;
        data.occupied_zone_count = spatial_result->occupied_zone_count;
        data.free_zone_count = spatial_result->free_zone_count;
        data.invalid_zone_count = spatial_result->invalid_zone_count;
        data.has_valid_zones = spatial_result->has_valid_zones;
        data.occupancy_percentage = spatial_result->occupancy_percentage;
        for (unsigned int region = 0U; region < 3U; ++region) {
            data.occupied_region_zone_count[region] =
                spatial_result->occupied_region_zone_count[region];
        }
        for (unsigned int zone = 0U;
             zone < R2_DASHBOARD_ZONE_COUNT;
             ++zone) {
            const spatial_analysis_zone_t *source =
                &spatial_result->zones[zone];
            data.zones[zone] = (r2_dashboard_zone_t) {
                .state = (uint8_t)source->state,
                .distance_mm = source->distance_mm,
                .target_status = source->target_status,
                .valid = source->is_valid,
            };
            if (source->is_valid &&
                (!data.has_nearest_distance ||
                 source->distance_mm < data.nearest_distance_mm)) {
                data.has_nearest_distance = true;
                data.nearest_distance_mm = source->distance_mm;
            }
        }
    }

    if (data.motion_mode && imu_valid && imu_data != NULL) {
        data.has_imu_data = true;
        data.imu_sequence = imu_sequence;
        data.imu_timestamp_ms = imu_timestamp_ms;
        data.acceleration_g[0] = imu_data->acceleration_g.x;
        data.acceleration_g[1] = imu_data->acceleration_g.y;
        data.acceleration_g[2] = imu_data->acceleration_g.z;
        data.angular_velocity_dps[0] =
            imu_data->angular_velocity_dps.x;
        data.angular_velocity_dps[1] =
            imu_data->angular_velocity_dps.y;
        data.angular_velocity_dps[2] =
            imu_data->angular_velocity_dps.z;
    }
    data.has_sensor_data = data.has_tof_data || data.has_imu_data;

    esp_err_t err = r2_dashboard_publish(&data);
    if (err != ESP_OK) {
        ESP_LOGD(TAG, "Dashboard update could not be queued: %s",
                 esp_err_to_name(err));
    }
}

void app_main(void)
{
    r2_display_state_t display_state = DISPLAY_OFF;

    bool was_touched = false;
    bool speed_mode_active = false;
    bool previous_imu_sample_valid = false;
    unsigned int shake_hits = 0;
    bool imu_ready = false;
    bool touch_ready = false;
    bool tof_ready = false;
    bool spatial_analysis_ready = false;
    bool latest_imu_valid = false;
    bool dashboard_status_known = false;
    bool wake_after_deactivation = false;
    bool peripherals_deactivated = false;

    imu_vector3_t previous_acceleration = {0};
    imu_data_t imu_data = {0};
    spatial_analysis_result_t latest_spatial_result = {0};
    bool latest_spatial_result_valid = false;
    uint32_t imu_sequence = 0U;
    uint64_t imu_timestamp_ms = 0U;
    r2_dashboard_status_t previous_dashboard_status =
        R2_DASHBOARD_STATUS_SLEEP;

    TickType_t now;
    TickType_t state_started_tick = 0;
    TickType_t standard_mode_started_tick = 0;
    TickType_t last_shake_tick = 0;
    TickType_t last_dashboard_imu_tick = 0;
    TickType_t last_display_error_tick = 0;
    TickType_t display_retry_started_tick = 0;
    TickType_t motion_shutdown_retry_tick = 0;
    TickType_t activation_notify_tick = 0;
    bool activation_notify_pending = false;
    bool display_retry_pending = false;

    ESP_LOGI("R2_STATE", "Booting in STANDBY MODE");
    log_psram_heap();

    ESP_ERROR_CHECK(i2c_bus_init());
    ESP_ERROR_CHECK(display_init());
    ESP_ERROR_CHECK(display_set_power(false));

    esp_err_t obstacle_err = obstacle_detection_init();
    if (obstacle_err != ESP_OK) {
        ESP_LOGE(TAG, "Obstacle interpretation initialization failed: %s",
                 esp_err_to_name(obstacle_err));
    }

    s_peripheral_event_queue = xQueueCreate(
        PERIPHERAL_EVENT_QUEUE_LENGTH,
        sizeof(peripheral_event_t));
    if (s_peripheral_event_queue == NULL) {
        ESP_LOGE("R2_STATE", "Failed to create peripheral event queue");
    } else {
        BaseType_t task_result = xTaskCreate(
            peripheral_manager_task,
            "peripheral_manager",
            PERIPHERAL_MANAGER_TASK_STACK_SIZE,
            NULL,
            PERIPHERAL_MANAGER_TASK_PRIORITY,
            &s_peripheral_manager_task);
        if (task_result != pdPASS) {
            ESP_LOGE("R2_STATE", "Failed to create peripheral manager task");
            s_peripheral_manager_task = NULL;
        }
    }

    start_audio_input();
    if (s_voice_recognition_ready) {
        ESP_LOGI("R2_STATE", "WakeNet remains active");
    } else {
        ESP_LOGE("R2_STATE", "WakeNet is unavailable; microphone audio remains active");
    }

    esp_err_t nvs_err = initialize_nvs();
    esp_err_t dashboard_err =
        nvs_err == ESP_OK ? r2_dashboard_start() : nvs_err;
    s_dashboard_ready = dashboard_err == ESP_OK;
    if (!s_dashboard_ready) {
        ESP_LOGW(TAG, "Dashboard unavailable; local R2 functions continue: %s",
                 esp_err_to_name(dashboard_err));
    }

    now = xTaskGetTickCount();
    standard_mode_started_tick = now;

    for (;;) {
        bool is_touched = false;
        bool imu_sample_valid = false;
        bool sleep_requested = false;
        bool spatial_frame_updated = false;
        r2_mode_request_t mode_request = R2_MODE_REQUEST_NONE;
        now = xTaskGetTickCount();

        if (activation_notify_pending &&
            (TickType_t)(now - activation_notify_tick) <
                (TickType_t)(portMAX_DELAY / 2U)) {
            activation_notify_pending = false;
            ESP_LOGI("R2_STATE",
                     "Starting touch and MultiNet after NORMAL MODE");
            if (s_peripheral_manager_task == NULL ||
                xTaskNotify(s_peripheral_manager_task,
                            PERIPHERAL_ACTIVATE_NOTIFICATION,
                            eSetBits) != pdPASS) {
                ESP_LOGE("R2_STATE",
                         "Failed to notify peripheral activation manager");
                s_operating_state = R2_STATE_STANDBY;
                ESP_ERROR_CHECK(display_set_power(false));
                display_state = DISPLAY_OFF;
            }
        }

        const bool wake_detected = handle_wake_events();
        if (wake_detected) {
            ESP_LOGI("R2_STATE", "WakeNet detected wake word");
            if (s_operating_state == R2_STATE_STANDBY) {

                peripherals_deactivated = false;
                begin_activation(now,
                                 &display_state,
                                 &speed_mode_active,
                                 &standard_mode_started_tick,
                                 &activation_notify_tick,
                                 &activation_notify_pending);
            } else if (s_operating_state == R2_STATE_DEACTIVATING) {
                wake_after_deactivation = true;
                if (display_state == DISPLAY_SLEEP_ANIMATION ||
                    display_state == DISPLAY_OFF) {
                    ESP_ERROR_CHECK(display_set_power(true));
                    display_state = DISPLAY_NORMAL;
                    enter_standard_mode(now,
                                        &speed_mode_active,
                                        &standard_mode_started_tick);
                }
            }
        }

        peripheral_event_t peripheral_event;
        while (s_peripheral_event_queue != NULL &&
               xQueueReceive(s_peripheral_event_queue,
                             &peripheral_event,
                             0U) == pdTRUE) {
            if (peripheral_event.kind == PERIPHERAL_EVENT_ACTIVE &&
                s_operating_state == R2_STATE_ACTIVATING) {
                touch_ready = peripheral_event.touch_ready;
                imu_ready = false;
                tof_ready = false;
                spatial_analysis_ready = false;
                s_operating_state = R2_STATE_ACTIVE;
                ESP_LOGI("R2_STATE",
                         "ACTIVE MODE (touch=%s, MultiNet=%s; motion sensors off)",
                         touch_ready ? "ready" : "unavailable",
                         peripheral_event.multinet_ready ?
                             "listening" : "unavailable");
            } else if (peripheral_event.kind ==
                           PERIPHERAL_EVENT_MOTION_ACTIVE &&
                       s_operating_state == R2_STATE_MOTION_ACTIVATING) {
                imu_ready = peripheral_event.imu_ready;
                touch_ready = peripheral_event.touch_ready;
                tof_ready = peripheral_event.tof_ready;
                spatial_analysis_ready = peripheral_event.spatial_ready;
                if (peripheral_event.succeeded) {
                    s_operating_state = R2_STATE_MOTION_ACTIVE;
                    ESP_LOGI("R2_STATE", "MOTION ACTIVE MODE");
                } else if (imu_ready || tof_ready ||
                           spatial_analysis_ready) {
                    s_operating_state = R2_STATE_MOTION_DEACTIVATING;
                    motion_shutdown_retry_tick =
                        now + pdMS_TO_TICKS(MOTION_SHUTDOWN_RETRY_MS);
                    ESP_LOGE("R2_STATE",
                             "Motion startup rollback incomplete; retrying shutdown");
                } else {
                    s_operating_state = R2_STATE_ACTIVE;
                    ESP_LOGW("R2_STATE",
                             "Motion sensor startup failed; normal ACTIVE retained");
                }
                latest_imu_valid = false;
                latest_spatial_result_valid = false;
                imu_data = (imu_data_t){0};
                latest_spatial_result = (spatial_analysis_result_t){0};
                previous_imu_sample_valid = false;
                shake_hits = 0U;
            } else if (peripheral_event.kind ==
                           PERIPHERAL_EVENT_MOTION_STOPPED &&
                       s_operating_state == R2_STATE_MOTION_DEACTIVATING) {
                touch_ready = peripheral_event.touch_ready;
                if (peripheral_event.succeeded) {
                    s_operating_state = R2_STATE_ACTIVE;
                    imu_ready = false;
                    tof_ready = false;
                    spatial_analysis_ready = false;
                    display_state = DISPLAY_NORMAL;
                    enter_standard_mode(now, &speed_mode_active,
                                        &standard_mode_started_tick);
                    motion_shutdown_retry_tick = 0U;
                    ESP_LOGI("R2_STATE",
                             "MOTION MODE OFF; returned to normal ACTIVE MODE");
                } else {
                    motion_shutdown_retry_tick =
                        now + pdMS_TO_TICKS(MOTION_SHUTDOWN_RETRY_MS);
                    ESP_LOGW("R2_STATE",
                             "Motion sensor shutdown incomplete; retry scheduled");
                }
                latest_imu_valid = false;
                latest_spatial_result_valid = false;
                imu_data = (imu_data_t){0};
                latest_spatial_result = (spatial_analysis_result_t){0};
                previous_imu_sample_valid = false;
                shake_hits = 0U;
            } else if (peripheral_event.kind == PERIPHERAL_EVENT_STANDBY &&
                       s_operating_state == R2_STATE_DEACTIVATING) {
                if (peripheral_event.peripherals_off) {
                    imu_ready = false;
                    touch_ready = false;
                    tof_ready = false;
                    spatial_analysis_ready = false;
                    latest_imu_valid = false;
                    latest_spatial_result_valid = false;
                    imu_data = (imu_data_t){0};
                    latest_spatial_result =
                        (spatial_analysis_result_t){0};
                    was_touched = false;
                    previous_imu_sample_valid = false;
                    shake_hits = 0U;

                    peripherals_deactivated = true;
                    ESP_LOGI("R2_STATE", "Peripherals deactivated");
                } else if (s_peripheral_manager_task != NULL) {
                    ESP_LOGW("R2_STATE",
                             "Peripheral shutdown incomplete; retrying");
                    xTaskNotify(s_peripheral_manager_task,
                                PERIPHERAL_DEACTIVATE_NOTIFICATION,
                                eSetBits);
                }
            }
        }

        if (wake_after_deactivation &&
            peripherals_deactivated &&
            s_operating_state == R2_STATE_DEACTIVATING) {
            wake_after_deactivation = false;
            peripherals_deactivated = false;

            begin_activation(now,
                             &display_state,
                             &speed_mode_active,
                             &standard_mode_started_tick,
                             &activation_notify_tick,
                             &activation_notify_pending);
        }

        const bool display_command_handled = handle_command_events(
            now,
            s_operating_state,
            &display_state,
            &state_started_tick,
            &speed_mode_active,
            &standard_mode_started_tick,
            &sleep_requested,
            &mode_request);
        if (sleep_requested && state_is_active(s_operating_state)) {
            ESP_LOGI("R2_STATE", "GO TO SLEEP received");
            s_operating_state = R2_STATE_DEACTIVATING;
            peripherals_deactivated = false;
            latest_imu_valid = false;
            latest_spatial_result_valid = false;
            if (s_peripheral_manager_task != NULL) {
                xTaskNotify(s_peripheral_manager_task,
                            PERIPHERAL_DEACTIVATE_NOTIFICATION,
                            eSetBits);
            } else {
                ESP_LOGE("R2_STATE", "Peripheral manager is unavailable");
            }
        }

        if (mode_request == R2_MODE_REQUEST_MOTION &&
            s_operating_state == R2_STATE_ACTIVE) {
            s_operating_state = R2_STATE_MOTION_ACTIVATING;
            imu_ready = false;
            tof_ready = false;
            spatial_analysis_ready = false;
            if (s_peripheral_manager_task == NULL ||
                xTaskNotify(s_peripheral_manager_task,
                            PERIPHERAL_MOTION_MODE_NOTIFICATION,
                            eSetBits) != pdPASS) {
                s_operating_state = R2_STATE_ACTIVE;
                ESP_LOGE("R2_STATE",
                         "Could not notify peripheral manager to start motion mode");
            }
        } else if (mode_request == R2_MODE_REQUEST_NORMAL &&
                   s_operating_state == R2_STATE_MOTION_ACTIVE) {
            s_operating_state = R2_STATE_MOTION_DEACTIVATING;
            latest_imu_valid = false;
            latest_spatial_result_valid = false;
            imu_data = (imu_data_t){0};
            latest_spatial_result = (spatial_analysis_result_t){0};
            motion_shutdown_retry_tick = 0U;
            if (s_peripheral_manager_task == NULL ||
                xTaskNotify(s_peripheral_manager_task,
                            PERIPHERAL_NORMAL_MODE_NOTIFICATION,
                            eSetBits) != pdPASS) {
                s_operating_state = R2_STATE_MOTION_ACTIVE;
                ESP_LOGE("R2_STATE",
                         "Could not notify peripheral manager to stop motion mode");
            }
        }

        if (s_operating_state == R2_STATE_MOTION_DEACTIVATING &&
            motion_shutdown_retry_tick != 0U &&
            (TickType_t)(now - motion_shutdown_retry_tick) <
                (TickType_t)(portMAX_DELAY / 2U) &&
            s_peripheral_manager_task != NULL) {
            if (xTaskNotify(s_peripheral_manager_task,
                            PERIPHERAL_NORMAL_MODE_NOTIFICATION,
                            eSetBits) == pdPASS) {
                motion_shutdown_retry_tick = 0U;
            } else {
                ESP_LOGE("R2_STATE",
                         "Could not retry motion sensor shutdown");
                motion_shutdown_retry_tick =
                    now + pdMS_TO_TICKS(MOTION_SHUTDOWN_RETRY_MS);
            }
        }

        if (state_has_touch(s_operating_state) && touch_ready) {
            esp_err_t touch_err = touch_read(&is_touched);
            if (touch_err != ESP_OK) {
                ESP_LOGE(TAG, "Touch read failed: %s",
                         esp_err_to_name(touch_err));
                touch_ready = false;
            }
        }

        if (state_is_motion(s_operating_state) && imu_ready) {
            esp_err_t imu_err = imu_read(&imu_data);
            if (imu_err == ESP_OK) {
                imu_sample_valid = true;
                latest_imu_valid = true;
                ++imu_sequence;
                imu_timestamp_ms =
                    (uint64_t)(esp_timer_get_time() / 1000);
            } else {
                ESP_LOGW(TAG, "IMU read failed: %s", esp_err_to_name(imu_err));
                shake_hits = 0;
                previous_imu_sample_valid = false;
                latest_imu_valid = false;
            }
        }

        if (state_is_motion(s_operating_state) && tof_ready &&
            !tof_sensor_is_ranging()) {
            ESP_LOGE(TAG, "VL53L5CX ranging task stopped unexpectedly");
            tof_ready = false;
        }

        if (state_is_motion(s_operating_state) && tof_ready) {
            esp_err_t obstacle_err = obstacle_detection_process();
            if (obstacle_err != ESP_OK &&
                obstacle_err != ESP_ERR_NOT_FOUND) {
                ESP_LOGW(TAG, "Obstacle frame processing failed: %s",
                         esp_err_to_name(obstacle_err));
            }
        }

        if (state_is_motion(s_operating_state) && tof_ready &&
            spatial_analysis_ready) {
            esp_err_t spatial_err = spatial_analysis_process();
            if (spatial_err == ESP_OK) {
                spatial_err =
                    spatial_analysis_get_result(&latest_spatial_result);
                if (spatial_err == ESP_OK) {
                    latest_spatial_result_valid = true;
                    spatial_frame_updated = true;
                }
            }
            if (spatial_err != ESP_OK &&
                spatial_err != ESP_ERR_NOT_FOUND) {
                ESP_LOGW(TAG, "Spatial analysis frame failed: %s",
                         esp_err_to_name(spatial_err));
            }
        }

        if (state_has_touch(s_operating_state) &&
            !wake_detected && !display_command_handled &&
            is_touched && !was_touched &&
            display_state == DISPLAY_NORMAL) {
            display_state = DISPLAY_TOUCH_BLUSH;
            state_started_tick = now;

            ESP_ERROR_CHECK(display_set_emotion(DISPLAY_EMOTION_BLUSH));

            ESP_LOGI(TAG,
                     "Touch detected: displaying blush for %u ms",
                     (unsigned)BLUSH_DURATION_MS);
        }

        if (state_has_touch(s_operating_state) && touch_ready) {
            was_touched = is_touched;
        }

        if (state_is_motion(s_operating_state) &&
            imu_sample_valid && display_state == DISPLAY_NORMAL) {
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
        } else if (state_is_motion(s_operating_state) && imu_sample_valid) {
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
                    pdMS_TO_TICKS(SLEEP_DURATION_MS) &&
                !wake_after_deactivation) {
                ESP_ERROR_CHECK(display_set_power(false));
                display_state = DISPLAY_OFF;
                ESP_LOGI(TAG, "Action: OLED off after sleep animation");
            }
        } else if (display_state == DISPLAY_NORMAL &&
                   (s_operating_state == R2_STATE_ACTIVE ||
                    s_operating_state == R2_STATE_ACTIVATING ||
                    s_operating_state == R2_STATE_MOTION_ACTIVE ||
                    s_operating_state == R2_STATE_MOTION_ACTIVATING ||
                    s_operating_state == R2_STATE_MOTION_DEACTIVATING)) {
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

        if (s_operating_state == R2_STATE_DEACTIVATING &&
            peripherals_deactivated &&
            display_state == DISPLAY_OFF &&
            !wake_after_deactivation) {
            s_operating_state = R2_STATE_STANDBY;
            ESP_LOGI("R2_STATE", "Returning to STANDBY MODE");
            ESP_LOGI("R2_STATE", "WakeNet remains active");
        }

        r2_dashboard_status_t dashboard_status =
            dashboard_status_for_state(s_operating_state,
                                       display_state);
        if (!dashboard_status_known ||
            dashboard_status != previous_dashboard_status) {
            publish_dashboard_state(
                dashboard_status,
                state_is_motion(s_operating_state),
                latest_imu_valid,
                &imu_data,
                imu_sequence,
                imu_timestamp_ms,
                display_state == DISPLAY_DIZZY,
                spatial_frame_updated &&
                        state_is_motion(s_operating_state) &&
                        latest_spatial_result_valid ?
                    &latest_spatial_result : NULL);
            if (spatial_frame_updated) {
                last_dashboard_imu_tick = now;
            }
            previous_dashboard_status = dashboard_status;
            dashboard_status_known = true;
        } else if (spatial_frame_updated &&
                   state_is_motion(s_operating_state)) {
            publish_dashboard_state(
                dashboard_status,
                true,
                latest_imu_valid,
                &imu_data,
                imu_sequence,
                imu_timestamp_ms,
                display_state == DISPLAY_DIZZY,
                latest_spatial_result_valid ?
                    &latest_spatial_result : NULL);
            last_dashboard_imu_tick = now;
        } else if (state_is_motion(s_operating_state) &&
                   latest_imu_valid &&
                   (last_dashboard_imu_tick == 0U ||
                    (now - last_dashboard_imu_tick) >=
                        pdMS_TO_TICKS(100U))) {
            publish_dashboard_state(
                dashboard_status,
                true,
                true,
                &imu_data,
                imu_sequence,
                imu_timestamp_ms,
                display_state == DISPLAY_DIZZY,
                NULL);
            last_dashboard_imu_tick = now;
        }

        TickType_t display_now = xTaskGetTickCount();
        if (!display_retry_pending ||
            (display_now - display_retry_started_tick) >=
                pdMS_TO_TICKS(500U)) {
            esp_err_t display_err = display_update();
            if (display_err != ESP_OK) {
                display_now = xTaskGetTickCount();
                if (last_display_error_tick == 0U ||
                    (display_now - last_display_error_tick) >=
                        pdMS_TO_TICKS(1000U)) {
                    ESP_LOGW(TAG, "OLED update failed; will retry: %s",
                             esp_err_to_name(display_err));
                    last_display_error_tick = display_now;
                }
                display_retry_pending = true;
                display_retry_started_tick = display_now;
            } else {
                display_retry_pending = false;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(MAIN_LOOP_DELAY_MS));
    }
}
