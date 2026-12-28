#include "voice_recognition.h"

#include <stdbool.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdlib.h>

#include "local_ai.h"
#include "esp_afe_config.h"
#include "esp_afe_sr_iface.h"
#include "esp_afe_sr_models.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "model_path.h"
#include "esp_wn_iface.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#define AFE_MODEL_PARTITION_LABEL       "model"
#define AFE_SAMPLE_RATE_HZ              16000
#define WAKE_EVENT_QUEUE_LENGTH              4U
#define AFE_FETCH_TIMEOUT_MS              100U
#define AFE_FETCH_WARNING_INTERVAL_MS      500U
#define AFE_FETCH_TASK_STACK_SIZE        8192U
#define AFE_FETCH_TASK_PRIORITY             4U
#define MULTINET_ENABLE_NOTIFICATION       (1UL << 0)
#define MULTINET_DISABLE_NOTIFICATION      (1UL << 1)
#define MULTINET_RELEASE_NOTIFICATION      (1UL << 2)
#define MULTINET_CONTROL_TIMEOUT_MS         1000U

#define INMP441_SAMPLE_MIN             (-8388608)
#define INMP441_SAMPLE_MAX               8388607

static const char *TAG = "voice_afe";

static char s_wakenet_model_name[] = "wn10_hiesp";

static srmodel_list_t *s_models;
static const esp_afe_sr_iface_t *s_afe_handle;
static esp_afe_sr_data_t *s_afe_data;
static int16_t *s_feed_frame;
static size_t s_feed_frame_samples;
static size_t s_feed_samples_filled;
static size_t s_fetch_frame_samples;
static TaskHandle_t s_fetch_task;
static SemaphoreHandle_t s_fetch_stopped;
static SemaphoreHandle_t s_multinet_control_done;
static QueueHandle_t s_wake_event_queue;
static volatile bool s_stop_fetch;
static bool s_initialized;
static atomic_bool s_local_ai_ready;
static atomic_bool s_multinet_release_pending;
static bool s_multinet_enabled;
static esp_err_t s_multinet_control_result;

static bool multinet_is_prepared(void)
{
    return atomic_load_explicit(&s_local_ai_ready, memory_order_acquire);
}

static void release_resources(void)
{
    if (s_afe_data != NULL && s_afe_handle != NULL) {
        s_afe_handle->destroy(s_afe_data);
        s_afe_data = NULL;
    }

    s_afe_handle = NULL;

    free(s_feed_frame);
    s_feed_frame = NULL;
    s_feed_frame_samples = 0U;
    s_feed_samples_filled = 0U;
    s_fetch_frame_samples = 0U;

    if (multinet_is_prepared()) {
        atomic_store_explicit(&s_local_ai_ready, false, memory_order_release);
        esp_err_t err = local_ai_deinit();
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to release MultiNet: %s",
                     esp_err_to_name(err));
        }
    }

    if (s_models != NULL) {
        esp_srmodel_deinit(s_models);
        s_models = NULL;
    }

    if (s_fetch_stopped != NULL) {
        vSemaphoreDelete(s_fetch_stopped);
        s_fetch_stopped = NULL;
    }
    if (s_multinet_control_done != NULL) {
        vSemaphoreDelete(s_multinet_control_done);
        s_multinet_control_done = NULL;
    }

    if (s_wake_event_queue != NULL) {
        vQueueDelete(s_wake_event_queue);
        s_wake_event_queue = NULL;
    }

    s_fetch_task = NULL;
    s_stop_fetch = false;
    s_initialized = false;
    s_multinet_enabled = false;
    atomic_store_explicit(&s_multinet_release_pending,
                          false,
                          memory_order_release);
}

static void process_multinet_control_request(void)
{
    uint32_t notifications = 0U;
    if (xTaskNotifyWait(0U,
                        MULTINET_ENABLE_NOTIFICATION |
                            MULTINET_DISABLE_NOTIFICATION |
                            MULTINET_RELEASE_NOTIFICATION,
                        &notifications,
                        0U) != pdTRUE) {
        return;
    }

    esp_err_t control_result = ESP_OK;
    if ((notifications & MULTINET_RELEASE_NOTIFICATION) != 0U) {
        if (multinet_is_prepared()) {
            if (s_multinet_enabled) {
                esp_err_t stop_err = local_ai_stop_command_listening();
                if (stop_err != ESP_OK) {
                    ESP_LOGW(TAG, "Could not stop MultiNet before release: %s",
                             esp_err_to_name(stop_err));
                }
            }
            s_multinet_enabled = false;
            atomic_store_explicit(&s_local_ai_ready,
                                  false,
                                  memory_order_release);
            control_result = local_ai_deinit();
            if (control_result != ESP_OK) {
                atomic_store_explicit(&s_local_ai_ready,
                                      true,
                                      memory_order_release);
                ESP_LOGE(TAG, "Failed to release MultiNet: %s",
                         esp_err_to_name(control_result));
            }
        }
    } else if ((notifications & MULTINET_DISABLE_NOTIFICATION) != 0U) {
        if (multinet_is_prepared() && s_multinet_enabled) {
            control_result = local_ai_stop_command_listening();
            if (control_result != ESP_OK) {
                ESP_LOGE(TAG, "Failed to stop MultiNet listening: %s",
                         esp_err_to_name(control_result));
            }
        }
        s_multinet_enabled = false;
    } else if ((notifications & MULTINET_ENABLE_NOTIFICATION) != 0U) {
        if (multinet_is_prepared()) {
            control_result = local_ai_start_command_listening();
            if (control_result != ESP_OK) {
                ESP_LOGE(TAG, "Failed to enable MultiNet listening: %s",
                         esp_err_to_name(control_result));
            } else {
                s_multinet_enabled = true;
            }
        }
    }

    s_multinet_control_result = control_result;
    if ((notifications & MULTINET_RELEASE_NOTIFICATION) != 0U) {
        atomic_store_explicit(&s_multinet_release_pending,
                              false,
                              memory_order_release);
    }
    if (s_multinet_control_done != NULL) {
        xSemaphoreGive(s_multinet_control_done);
    }
}

static void afe_fetch_task(void *parameter)
{
    (void)parameter;

    bool wake_detection_reported = false;
    TickType_t last_fetch_warning_tick = 0;

    while (!s_stop_fetch) {
        process_multinet_control_request();
        afe_fetch_result_t *result = s_afe_handle->fetch_with_delay(
            s_afe_data,
            pdMS_TO_TICKS(AFE_FETCH_TIMEOUT_MS));
        bool wake_detection_frame = false;

        if (s_stop_fetch) {
            break;
        }

        if (result == NULL) {
            TickType_t now = xTaskGetTickCount();
            if (last_fetch_warning_tick == 0U ||
                (now - last_fetch_warning_tick) >=
                    pdMS_TO_TICKS(AFE_FETCH_WARNING_INTERVAL_MS)) {
                ESP_LOGW(TAG, "AFE fetch returned no result");
                last_fetch_warning_tick = now;
            }
            continue;
        }

        if (result->wakeup_state == WAKENET_DETECTED) {
            if (!wake_detection_reported) {
                if (result->wake_word_index <= 0 ||
                    result->wakenet_model_index <= 0) {
                    ESP_LOGW(TAG,
                             "WakeNet detected a wake word with invalid "
                             "indices: model %d, word %d",
                             result->wakenet_model_index,
                             result->wake_word_index);
                } else {
                    const voice_wake_event_t event = {
                        .wake_word_index = result->wake_word_index,
                        .wakenet_model_index = result->wakenet_model_index,
                    };

                    ESP_LOGI(TAG,
                             "WakeNet detected event: model %d, word %d",
                             event.wakenet_model_index,
                             event.wake_word_index);
                    if (xQueueSend(s_wake_event_queue, &event, 0) != pdTRUE) {
                        ESP_LOGW(TAG,
                                 "WakeNet event queue full; dropping event");
                    }

                    if (event.wakenet_model_index == 1 &&
                        event.wake_word_index == 1 &&
                        multinet_is_prepared() && s_multinet_enabled) {
                        esp_err_t err = local_ai_start_command_listening();
                        if (err != ESP_OK) {
                            ESP_LOGW(TAG,
                                     "Failed to start MultiNet listening: %s",
                                     esp_err_to_name(err));
                        } else {
                            wake_detection_frame = true;
                        }
                    }
                }
            }
            wake_detection_reported = true;
        } else {
            wake_detection_reported = false;
        }

        if (result->data == NULL || result->data_size <= 0 ||
            (result->data_size % (int)sizeof(int16_t)) != 0 ||
            (size_t)(result->data_size / (int)sizeof(int16_t)) !=
                s_fetch_frame_samples) {
            ESP_LOGW(TAG, "AFE returned an invalid output frame");
            continue;
        }

        if (multinet_is_prepared() && s_multinet_enabled &&
            !wake_detection_frame) {
            esp_err_t err = local_ai_process_audio_frame(
                result->data,
                s_fetch_frame_samples);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "MultiNet audio processing failed: %s",
                         esp_err_to_name(err));
            }
        }
    }

    xSemaphoreGive(s_fetch_stopped);
    vTaskDelete(NULL);
}

esp_err_t voice_recognition_init(void)
{
    if (s_initialized || s_models != NULL || s_afe_data != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    s_models = esp_srmodel_init(AFE_MODEL_PARTITION_LABEL);
    if (s_models == NULL) {
        ESP_LOGE(TAG, "Failed to load ESP-SR models from partition '%s'",
                 AFE_MODEL_PARTITION_LABEL);
        return ESP_ERR_NOT_FOUND;
    }
    ESP_LOGI(TAG, "Loaded ESP-SR model partition '%s'",
             AFE_MODEL_PARTITION_LABEL);

    if (esp_srmodel_exists(s_models, s_wakenet_model_name) < 0) {
        ESP_LOGE(TAG, "WakeNet model '%s' is missing from the model partition",
                 s_wakenet_model_name);
        release_resources();
        return ESP_ERR_NOT_FOUND;
    }
    ESP_LOGI(TAG, "WakeNet model '%s' is available",
             s_wakenet_model_name);

    afe_config_t *afe_config = afe_config_init(
        "M",
        s_models,
        AFE_TYPE_SR,
        AFE_MODE_HIGH_PERF);
    if (afe_config == NULL) {
        ESP_LOGE(TAG, "Failed to create AFE configuration");
        release_resources();
        return ESP_ERR_NO_MEM;
    }

    afe_config->memory_alloc_mode = AFE_MEMORY_ALLOC_MORE_PSRAM;
    afe_config->aec_init = false;
    afe_config->vad_init = true;
    afe_config->vad_model_name = NULL;
    afe_config->wakenet_init = true;
    afe_config->wakenet_model_name = s_wakenet_model_name;
    afe_config->wakenet_model_name_2 = NULL;
    afe_config->wakenet_mode = DET_MODE_90;

    s_afe_handle = esp_afe_handle_from_config(afe_config);
    if (s_afe_handle == NULL) {
        ESP_LOGE(TAG, "No ESP-SR AFE interface supports this configuration");
        afe_config_free(afe_config);
        release_resources();
        return ESP_ERR_NOT_SUPPORTED;
    }

    s_afe_data = s_afe_handle->create_from_config(afe_config);
    afe_config_free(afe_config);
    if (s_afe_data == NULL) {
        ESP_LOGE(TAG, "Failed to create ESP-SR AFE instance");
        release_resources();
        return ESP_ERR_NO_MEM;
    }
    if (s_afe_handle->print_pipeline != NULL) {
        s_afe_handle->print_pipeline(s_afe_data);
    }
    ESP_LOGI(TAG,
             "AFE initialized: input M, 16 kHz, SR high-performance, "
             "WakeNet '%s', detection mode DET_MODE_90",
             s_wakenet_model_name);

    const int feed_samples = s_afe_handle->get_feed_chunksize(s_afe_data);
    const int feed_channels = s_afe_handle->get_feed_channel_num(s_afe_data);
    const int fetch_samples = s_afe_handle->get_fetch_chunksize(s_afe_data);
    const int sample_rate = s_afe_handle->get_samp_rate(s_afe_data);

    if (feed_samples <= 0 || feed_channels != 1 || fetch_samples <= 0 ||
        sample_rate != AFE_SAMPLE_RATE_HZ) {
        ESP_LOGE(TAG,
                 "Unsupported AFE format: feed=%d samples x %d channels, "
                 "fetch=%d samples, rate=%d Hz",
                 feed_samples,
                 feed_channels,
                 fetch_samples,
                 sample_rate);
        release_resources();
        return ESP_ERR_INVALID_SIZE;
    }

    s_feed_frame_samples = (size_t)feed_samples * (size_t)feed_channels;
    s_fetch_frame_samples = (size_t)fetch_samples;
    if (s_feed_frame_samples >
        (SIZE_MAX / sizeof(*s_feed_frame))) {
        release_resources();
        return ESP_ERR_INVALID_SIZE;
    }

    s_feed_frame = heap_caps_malloc(
        s_feed_frame_samples * sizeof(*s_feed_frame),
        MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (s_feed_frame == NULL) {
        ESP_LOGE(TAG, "Failed to allocate AFE feed frame");
        release_resources();
        return ESP_ERR_NO_MEM;
    }

    s_fetch_stopped = xSemaphoreCreateBinary();
    if (s_fetch_stopped == NULL) {
        ESP_LOGE(TAG, "Failed to create AFE task synchronization semaphore");
        release_resources();
        return ESP_ERR_NO_MEM;
    }

    s_multinet_control_done = xSemaphoreCreateBinary();
    if (s_multinet_control_done == NULL) {
        ESP_LOGE(TAG, "Failed to create MultiNet control semaphore");
        release_resources();
        return ESP_ERR_NO_MEM;
    }

    s_wake_event_queue = xQueueCreate(WAKE_EVENT_QUEUE_LENGTH,
                                      sizeof(voice_wake_event_t));
    if (s_wake_event_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create WakeNet event queue");
        release_resources();
        return ESP_ERR_NO_MEM;
    }

    s_stop_fetch = false;
    s_initialized = true;
    BaseType_t task_result = xTaskCreate(afe_fetch_task,
                                         "sr_afe_fetch",
                                         AFE_FETCH_TASK_STACK_SIZE,
                                         NULL,
                                         AFE_FETCH_TASK_PRIORITY,
                                         &s_fetch_task);
    if (task_result != pdPASS) {
        ESP_LOGE(TAG, "Failed to create AFE fetch task");
        release_resources();
        return ESP_ERR_NO_MEM;
    }

    const uint32_t internal_caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    const uint32_t psram_caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
    ESP_LOGI(TAG,
             "Heap after AFE init: internal free %u bytes (largest %u), "
             "PSRAM free %u bytes (largest %u)",
             (unsigned)heap_caps_get_free_size(internal_caps),
             (unsigned)heap_caps_get_largest_free_block(internal_caps),
             (unsigned)heap_caps_get_free_size(psram_caps),
             (unsigned)heap_caps_get_largest_free_block(psram_caps));
    ESP_LOGI(TAG,
             "AFE ready: 16 kHz mono PCM16, feed frame %d samples, "
             "fetch frame %d samples",
             feed_samples,
             fetch_samples);
    return ESP_OK;
}

esp_err_t voice_recognition_prepare_multinet(void)
{
    if (!s_initialized || s_models == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (multinet_is_prepared()) {
        return ESP_OK;
    }

    esp_err_t err = local_ai_init(s_models);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to prepare MultiNet: %s",
                 esp_err_to_name(err));
        return err;
    }

    atomic_store_explicit(&s_local_ai_ready, true, memory_order_release);
    return ESP_OK;
}

esp_err_t voice_recognition_set_multinet_enabled(bool enabled)
{
    if (!s_initialized || !multinet_is_prepared() || s_fetch_task == NULL ||
        s_multinet_control_done == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    (void)xSemaphoreTake(s_multinet_control_done, 0U);
    uint32_t notification = enabled ? MULTINET_ENABLE_NOTIFICATION :
                                      MULTINET_DISABLE_NOTIFICATION;
    if (xTaskNotify(s_fetch_task, notification, eSetBits) != pdPASS) {
        return ESP_FAIL;
    }

    if (xSemaphoreTake(s_multinet_control_done,
                       pdMS_TO_TICKS(MULTINET_CONTROL_TIMEOUT_MS)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    return s_multinet_control_result;
}

esp_err_t voice_recognition_release_multinet(void)
{
    if (!s_initialized || s_fetch_task == NULL ||
        s_multinet_control_done == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    bool release_pending = atomic_load_explicit(&s_multinet_release_pending,
                                               memory_order_acquire);
    if (!multinet_is_prepared() && !release_pending) {
        return ESP_OK;
    }

    if (!release_pending) {
        (void)xSemaphoreTake(s_multinet_control_done, 0U);
        atomic_store_explicit(&s_multinet_release_pending,
                              true,
                              memory_order_release);
        if (xTaskNotify(s_fetch_task,
                        MULTINET_RELEASE_NOTIFICATION,
                        eSetBits) != pdPASS) {
            atomic_store_explicit(&s_multinet_release_pending,
                                  false,
                                  memory_order_release);
            return ESP_FAIL;
        }
    }

    if (xSemaphoreTake(s_multinet_control_done,
                       pdMS_TO_TICKS(MULTINET_CONTROL_TIMEOUT_MS)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    return s_multinet_control_result;
}

esp_err_t voice_recognition_process_samples(const int32_t *samples,
                                            size_t sample_count)
{
    if (!s_initialized || s_stop_fetch) {
        return ESP_ERR_INVALID_STATE;
    }
    if (samples == NULL || sample_count == 0U) {
        return ESP_ERR_INVALID_ARG;
    }

    for (size_t i = 0; i < sample_count; i++) {
        if (samples[i] < INMP441_SAMPLE_MIN ||
            samples[i] > INMP441_SAMPLE_MAX) {
            return ESP_ERR_INVALID_ARG;
        }
    }

    for (size_t i = 0; i < sample_count; i++) {
        s_feed_frame[s_feed_samples_filled++] =
            (int16_t)(samples[i] / 256);

        if (s_feed_samples_filled == s_feed_frame_samples) {
            int feed_result = s_afe_handle->feed(s_afe_data, s_feed_frame);
            s_feed_samples_filled = 0U;
            if (feed_result <= 0) {
                ESP_LOGE(TAG, "AFE rejected an input frame: %d", feed_result);
                return ESP_FAIL;
            }
        }
    }

    return ESP_OK;
}

esp_err_t voice_recognition_get_wake_event(voice_wake_event_t *event,
                                           uint32_t timeout_ms)
{
    if (event == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized || s_wake_event_queue == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xQueueReceive(s_wake_event_queue,
                      event,
                      pdMS_TO_TICKS(timeout_ms)) == pdTRUE) {
        return ESP_OK;
    }

    return ESP_ERR_TIMEOUT;
}

esp_err_t voice_recognition_get_command_event(voice_command_event_t *event,
                                              uint32_t timeout_ms)
{
    if (event == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized || !multinet_is_prepared()) {
        return ESP_ERR_INVALID_STATE;
    }

    local_ai_command_event_t local_event;
    esp_err_t err = local_ai_get_command_event(&local_event, timeout_ms);
    if (err == ESP_OK) {
        event->command_id = local_event.command_id;
    }
    return err;
}

bool voice_recognition_multinet_ready(void)
{
    return s_initialized && multinet_is_prepared();
}

esp_err_t voice_recognition_deinit(void)
{
    if (!s_initialized) {
        return ESP_OK;
    }

    s_stop_fetch = true;
    if (s_fetch_task != NULL &&
        xSemaphoreTake(s_fetch_stopped,
                       pdMS_TO_TICKS(AFE_FETCH_TIMEOUT_MS + 1000U)) != pdTRUE) {
        ESP_LOGE(TAG, "Timed out waiting for the AFE fetch task to stop");
        return ESP_ERR_TIMEOUT;
    }

    release_resources();
    ESP_LOGI(TAG, "AFE and model resources released");
    return ESP_OK;
}
