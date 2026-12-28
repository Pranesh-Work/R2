#include "display.h"
#include "audio_input.h"
#include "i2c_bus.h"
#include "imu.h"
#include "touch.h"
#include "tof_sensor.h"
#include "obstacle_detection.h"
#include "spatial_analysis.h"
#include "voice_recognition.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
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
#define PERIPHERAL_MANAGER_TASK_STACK_SIZE 6144U
#define PERIPHERAL_MANAGER_TASK_PRIORITY     2U
#define PERIPHERAL_ACTIVATE_NOTIFICATION (1UL << 0)
#define PERIPHERAL_DEACTIVATE_NOTIFICATION (1UL << 1)
#define PERIPHERAL_ENABLE_MULTINET_NOTIFICATION (1UL << 2)
#define PERIPHERAL_NOTIFICATION_MASK \
    (PERIPHERAL_ACTIVATE_NOTIFICATION | PERIPHERAL_DEACTIVATE_NOTIFICATION | \
     PERIPHERAL_ENABLE_MULTINET_NOTIFICATION)
#define PERIPHERAL_EVENT_QUEUE_LENGTH       4U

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

typedef enum {
    R2_STATE_STANDBY,
    R2_STATE_ACTIVATING,
    R2_STATE_ACTIVE,
    R2_STATE_DEACTIVATING,
} r2_operating_state_t;

typedef enum {
    PERIPHERAL_EVENT_ACTIVE,
    PERIPHERAL_EVENT_STANDBY,
} peripheral_event_kind_t;

typedef struct {
    peripheral_event_kind_t kind;
    bool imu_ready;
    bool touch_ready;
    bool tof_ready;
    bool peripherals_off;
} peripheral_event_t;

static TaskHandle_t s_peripheral_manager_task;
static QueueHandle_t s_peripheral_event_queue;
static r2_operating_state_t s_operating_state = R2_STATE_STANDBY;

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
                                  bool *sleep_requested)
{
    if (operating_state != R2_STATE_ACTIVE ||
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
        if (*sleep_requested) {
            break;
        }
    } while (err == ESP_OK);

    if (err != ESP_ERR_TIMEOUT) {
        ESP_LOGW(TAG, "Failed to receive MultiNet command event: %s",
                 esp_err_to_name(err));
    }

    return display_command_handled;
}

static bool peripheral_manager_take_deactivation_request(void)
{
    uint32_t notifications = 0U;
    if (xTaskNotifyWait(0U,
                        PERIPHERAL_NOTIFICATION_MASK,
                        &notifications,
                        0U) != pdTRUE) {
        return false;
    }

    return (notifications & PERIPHERAL_DEACTIVATE_NOTIFICATION) != 0U;
}

static void peripheral_manager_send_event(const peripheral_event_t *event)
{
    if (xQueueSend(s_peripheral_event_queue, event, 0U) != pdTRUE) {
        ESP_LOGE(TAG, "Peripheral state event queue is full");
    }
}

static void peripheral_manager_deactivate(void)
{
    ESP_LOGI("R2_STATE", "Stopping peripheral tasks");
    bool peripherals_off = true;

    if (voice_recognition_multinet_ready()) {
        esp_err_t err = voice_recognition_set_multinet_enabled(false);
        if (err != ESP_OK) {
            peripherals_off = false;
            ESP_LOGE("R2_STATE", "Failed to disable MultiNet: %s",
                     esp_err_to_name(err));
        }
    }

    if (tof_sensor_is_initialized()) {
        esp_err_t err = tof_sensor_stop_ranging();
        if (err != ESP_OK) {
            peripherals_off = false;
            ESP_LOGE("R2_STATE", "Failed to stop VL53L5CX ranging: %s",
                     esp_err_to_name(err));
        }
    }

    esp_err_t imu_err = imu_deinit();
    if (imu_err != ESP_OK) {
        peripherals_off = false;
        ESP_LOGE("R2_STATE", "Failed to put BMI323 in standby: %s",
                 esp_err_to_name(imu_err));
    }

    esp_err_t touch_err = touch_deinit();
    if (touch_err != ESP_OK) {
        peripherals_off = false;
        ESP_LOGE("R2_STATE", "Failed to stop TTP223 processing: %s",
                 esp_err_to_name(touch_err));
    }

    peripheral_event_t event = {
        .kind = PERIPHERAL_EVENT_STANDBY,
        .peripherals_off = peripherals_off,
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
        if ((notifications & PERIPHERAL_ENABLE_MULTINET_NOTIFICATION) != 0U) {
            if (s_voice_recognition_ready &&
                voice_recognition_multinet_ready()) {
                esp_err_t err =
                    voice_recognition_set_multinet_enabled(true);
                if (err != ESP_OK) {
                    ESP_LOGE("R2_STATE", "Failed to enable MultiNet: %s",
                             esp_err_to_name(err));
                }
            }
            continue;
        }
        if ((notifications & PERIPHERAL_ACTIVATE_NOTIFICATION) == 0U) {
            continue;
        }

        ESP_LOGI("R2_STATE", "Initializing peripherals");
        bool imu_ready = (imu_init() == ESP_OK);
        if (!imu_ready) {
            ESP_LOGE("R2_STATE", "BMI323 activation failed");
        }
        if (peripheral_manager_take_deactivation_request()) {
            peripheral_manager_deactivate();
            continue;
        }

        bool touch_ready = (touch_init() == ESP_OK);
        if (!touch_ready) {
            ESP_LOGE("R2_STATE", "TTP223 activation failed");
        }
        if (peripheral_manager_take_deactivation_request()) {
            peripheral_manager_deactivate();
            continue;
        }

        bool tof_ready = tof_sensor_is_initialized();
        if (!tof_ready) {
            esp_err_t display_pause_err =
                display_set_updates_enabled(false);
            if (display_pause_err == ESP_OK) {
                esp_err_t err = tof_sensor_init();
                tof_ready = (err == ESP_OK);
                if (!tof_ready) {
                    ESP_LOGE("R2_STATE",
                             "VL53L5CX initialization failed: %s",
                             esp_err_to_name(err));
                }

                esp_err_t display_resume_err =
                    display_set_updates_enabled(true);
                if (display_resume_err != ESP_OK) {
                    ESP_LOGE("R2_STATE",
                             "Could not resume OLED updates after ToF init: %s",
                             esp_err_to_name(display_resume_err));
                }
            } else {
                ESP_LOGE("R2_STATE",
                         "Skipping VL53L5CX initialization because OLED "
                         "updates could not be paused: %s",
                         esp_err_to_name(display_pause_err));
            }
        }
        if (peripheral_manager_take_deactivation_request()) {
            peripheral_manager_deactivate();
            continue;
        }

        if (tof_ready) {
            esp_err_t err = tof_sensor_start_ranging();
            tof_ready = (err == ESP_OK);
            if (!tof_ready) {
                ESP_LOGE("R2_STATE", "VL53L5CX ranging failed to start: %s",
                         esp_err_to_name(err));
                esp_err_t stop_err = tof_sensor_stop_ranging();
                if (stop_err != ESP_OK) {
                    ESP_LOGE("R2_STATE",
                             "Failed to stop partially started VL53L5CX: %s",
                             esp_err_to_name(stop_err));
                }
            }
        }
        if (peripheral_manager_take_deactivation_request()) {
            peripheral_manager_deactivate();
            continue;
        }

        if (s_voice_recognition_ready) {
            esp_err_t err = voice_recognition_prepare_multinet();
            if (err != ESP_OK) {
                ESP_LOGE("R2_STATE",
                         "MultiNet unavailable; WakeNet remains active");
            }
        }

        if (imu_ready && touch_ready && tof_ready) {
            ESP_LOGI("R2_STATE", "All required peripherals activated");
        } else {
            ESP_LOGW("R2_STATE",
                     "Active mode entered with one or more unavailable peripherals");
        }

        peripheral_event_t event = {
            .kind = PERIPHERAL_EVENT_ACTIVE,
            .imu_ready = imu_ready,
            .touch_ready = touch_ready,
            .tof_ready = tof_ready,
        };
        peripheral_manager_send_event(&event);
    }
}

static void begin_activation(TickType_t now,
                             r2_display_state_t *display_state,
                             bool *speed_mode_active,
                             TickType_t *standard_mode_started_tick)
{
    ESP_LOGI("R2_STATE", "Transitioning to ACTIVE MODE");
    ESP_ERROR_CHECK(display_set_power(true));
    *display_state = DISPLAY_NORMAL;
    enter_standard_mode(now,
                        speed_mode_active,
                        standard_mode_started_tick);
    s_operating_state = R2_STATE_ACTIVATING;

    if (s_peripheral_manager_task == NULL ||
        xTaskNotify(s_peripheral_manager_task,
                    PERIPHERAL_ACTIVATE_NOTIFICATION,
                    eSetBits) != pdPASS) {
        ESP_LOGE("R2_STATE", "Failed to notify peripheral activation manager");
        s_operating_state = R2_STATE_STANDBY;
        ESP_ERROR_CHECK(display_set_power(false));
        *display_state = DISPLAY_OFF;
    }
}

static void log_obstacle_summary(
    const obstacle_detection_result_t *result)
{
    if (result->has_valid_distance) {
        ESP_LOGI("R2_OBSTACLE", "Nearest valid distance: %d mm",
                 result->nearest_distance_mm);
    } else {
        ESP_LOGI("R2_OBSTACLE", "Nearest valid distance: N/A");
    }

    if (result->has_obstacle_distance) {
        ESP_LOGI("R2_OBSTACLE", "Nearest obstacle: %d mm",
                 result->nearest_obstacle_distance_mm);
    } else {
        ESP_LOGI("R2_OBSTACLE", "Nearest obstacle: N/A");
    }

    static const char *const region_names[] = {
        "LEFT", "CENTER", "RIGHT",
    };
    for (unsigned int i = 0U; i < OBSTACLE_REGION_COUNT; ++i) {
        const obstacle_region_result_t *region = &result->regions[i];
        if (region->has_valid_distance) {
            ESP_LOGI("R2_OBSTACLE", "%s: %d mm | %s (%u zones)",
                     region_names[i],
                     region->nearest_distance_mm,
                     region->obstacle_detected ? "OBSTACLE" : "CLEAR",
                     region->obstacle_zone_count);
        } else {
            ESP_LOGI("R2_OBSTACLE", "%s: N/A | NO VALID MEASUREMENTS",
                     region_names[i]);
        }
    }
    ESP_LOGI("R2_OBSTACLE", "Obstacle zones: %u/64; valid zones: %u/64",
             result->obstacle_zone_count,
             result->valid_zone_count);
    ESP_LOGI("R2_OBSTACLE", "Overall status: %s",
             result->obstacle_detected ? "OBSTACLE DETECTED" :
             (result->has_valid_distance ? "CLEAR" : "NO VALID DATA"));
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
    bool wake_after_deactivation = false;
    bool peripherals_deactivated = false;
    bool obstacle_state_known = false;
    bool previous_have_valid_obstacle_data = false;
    bool previous_overall_obstacle = false;
    bool previous_region_obstacles[OBSTACLE_REGION_COUNT] = {false};
    bool previous_region_valid[OBSTACLE_REGION_COUNT] = {false};

    imu_vector3_t previous_acceleration = {0};
    imu_data_t imu_data = {0};

    TickType_t now;
    TickType_t state_started_tick = 0;
    TickType_t standard_mode_started_tick = 0;
    TickType_t last_shake_tick = 0;
    TickType_t last_display_error_tick = 0;
    TickType_t display_retry_started_tick = 0;
    bool display_retry_pending = false;

    ESP_LOGI("R2_STATE", "Booting in STANDBY MODE");
    log_psram_heap();

    ESP_ERROR_CHECK(i2c_bus_init());
    esp_err_t imu_standby_err = imu_deinit();
    if (imu_standby_err != ESP_OK) {
        ESP_LOGE("R2_STATE", "Could not confirm BMI323 standby at boot: %s",
                 esp_err_to_name(imu_standby_err));
    }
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

    now = xTaskGetTickCount();
    standard_mode_started_tick = now;

    for (;;) {
        bool is_touched = false;
        bool imu_sample_valid = false;
        bool sleep_requested = false;
        now = xTaskGetTickCount();

        const bool wake_detected = handle_wake_events();
        if (wake_detected) {
            ESP_LOGI("R2_STATE", "WakeNet detected wake word");
            if (s_operating_state == R2_STATE_STANDBY) {
                obstacle_state_known = false;
                peripherals_deactivated = false;
                begin_activation(now,
                                 &display_state,
                                 &speed_mode_active,
                                 &standard_mode_started_tick);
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
                imu_ready = peripheral_event.imu_ready;
                touch_ready = peripheral_event.touch_ready;
                tof_ready = peripheral_event.tof_ready;
                s_operating_state = R2_STATE_ACTIVE;
                if (tof_ready) {
                    const spatial_analysis_config_t spatial_config = {
                        .occupancy_threshold_mm =
                            SPATIAL_ANALYSIS_DEFAULT_OCCUPANCY_THRESHOLD_MM,
                    };
                    esp_err_t spatial_err =
                        spatial_analysis_init(&spatial_config);
                    spatial_analysis_ready = spatial_err == ESP_OK;
                    if (!spatial_analysis_ready) {
                        ESP_LOGE(TAG,
                                 "Spatial analysis initialization failed: %s",
                                 esp_err_to_name(spatial_err));
                    }
                }
                ESP_LOGI("R2_STATE", "ACTIVE MODE");
                if (s_voice_recognition_ready &&
                    voice_recognition_multinet_ready()) {
                    if (s_peripheral_manager_task == NULL ||
                        xTaskNotify(s_peripheral_manager_task,
                                    PERIPHERAL_ENABLE_MULTINET_NOTIFICATION,
                                    eSetBits) != pdPASS) {
                        ESP_LOGE("R2_STATE",
                                 "Failed to notify MultiNet activation");
                    }
                }
            } else if (peripheral_event.kind == PERIPHERAL_EVENT_STANDBY &&
                       s_operating_state == R2_STATE_DEACTIVATING) {
                if (peripheral_event.peripherals_off) {
                    if (spatial_analysis_ready) {
                        esp_err_t spatial_err = spatial_analysis_deinit();
                        if (spatial_err != ESP_OK) {
                            ESP_LOGE(TAG,
                                     "Spatial analysis shutdown failed: %s",
                                     esp_err_to_name(spatial_err));
                        }
                        spatial_analysis_ready = false;
                    }
                    imu_ready = false;
                    touch_ready = false;
                    tof_ready = false;
                    was_touched = false;
                    previous_imu_sample_valid = false;
                    shake_hits = 0U;
                    obstacle_state_known = false;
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
            obstacle_state_known = false;
            begin_activation(now,
                             &display_state,
                             &speed_mode_active,
                             &standard_mode_started_tick);
        }

        const bool display_command_handled = handle_command_events(
            now,
            s_operating_state,
            &display_state,
            &state_started_tick,
            &speed_mode_active,
            &standard_mode_started_tick,
            &sleep_requested);
        if (sleep_requested && s_operating_state == R2_STATE_ACTIVE) {
            ESP_LOGI("R2_STATE", "GO TO SLEEP received");
            s_operating_state = R2_STATE_DEACTIVATING;
            peripherals_deactivated = false;
            if (s_peripheral_manager_task != NULL) {
                xTaskNotify(s_peripheral_manager_task,
                            PERIPHERAL_DEACTIVATE_NOTIFICATION,
                            eSetBits);
            } else {
                ESP_LOGE("R2_STATE", "Peripheral manager is unavailable");
            }
        }

        if (s_operating_state == R2_STATE_ACTIVE && touch_ready) {
            esp_err_t touch_err = touch_read(&is_touched);
            if (touch_err != ESP_OK) {
                ESP_LOGE(TAG, "Touch read failed: %s",
                         esp_err_to_name(touch_err));
                touch_ready = false;
            }
        }

        if (s_operating_state == R2_STATE_ACTIVE && imu_ready) {
            esp_err_t imu_err = imu_read(&imu_data);
            if (imu_err == ESP_OK) {
                imu_sample_valid = true;
            } else {
                ESP_LOGW(TAG, "IMU read failed: %s", esp_err_to_name(imu_err));
                shake_hits = 0;
                previous_imu_sample_valid = false;
            }
        }

        if (s_operating_state == R2_STATE_ACTIVE && tof_ready &&
            !tof_sensor_is_ranging()) {
            ESP_LOGE(TAG, "VL53L5CX ranging task stopped unexpectedly");
            tof_ready = false;
        }

        if (s_operating_state == R2_STATE_ACTIVE && tof_ready) {
            esp_err_t obstacle_err = obstacle_detection_process();
            if (obstacle_err == ESP_OK) {
                obstacle_detection_result_t result;
                obstacle_err = obstacle_detection_get_result(&result);
                if (obstacle_err == ESP_OK) {
                    bool changed = !obstacle_state_known ||
                        result.has_valid_distance !=
                            previous_have_valid_obstacle_data ||
                        result.obstacle_detected != previous_overall_obstacle;
                    for (unsigned int i = 0U;
                         i < OBSTACLE_REGION_COUNT;
                         ++i) {
                        if (!obstacle_state_known ||
                            result.regions[i].has_valid_distance !=
                                previous_region_valid[i] ||
                            result.regions[i].obstacle_detected !=
                                previous_region_obstacles[i]) {
                            changed = true;
                        }
                        previous_region_obstacles[i] =
                            result.regions[i].obstacle_detected;
                        previous_region_valid[i] =
                            result.regions[i].has_valid_distance;
                    }
                    if (changed) {
                        log_obstacle_summary(&result);
                    }
                    previous_overall_obstacle = result.obstacle_detected;
                    previous_have_valid_obstacle_data =
                        result.has_valid_distance;
                    obstacle_state_known = true;
                }
            } else if (obstacle_err != ESP_ERR_NOT_FOUND) {
                ESP_LOGW(TAG, "Obstacle frame processing failed: %s",
                         esp_err_to_name(obstacle_err));
            }
        }

        if (s_operating_state == R2_STATE_ACTIVE &&
            tof_ready && spatial_analysis_ready) {
            esp_err_t spatial_err = spatial_analysis_process();
            if (spatial_err != ESP_OK &&
                spatial_err != ESP_ERR_NOT_FOUND) {
                ESP_LOGW(TAG, "Spatial analysis frame failed: %s",
                         esp_err_to_name(spatial_err));
            }
        }

        if (s_operating_state == R2_STATE_ACTIVE &&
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

        if (s_operating_state == R2_STATE_ACTIVE && touch_ready) {
            was_touched = is_touched;
        }

        if (s_operating_state == R2_STATE_ACTIVE &&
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
        } else if (s_operating_state == R2_STATE_ACTIVE && imu_sample_valid) {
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
                    s_operating_state == R2_STATE_ACTIVATING)) {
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
