#include "local_ai.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_mn_iface.h"
#include "esp_mn_models.h"
#include "esp_mn_speech_commands.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#define R2_MULTINET_MODEL_NAME              "mn7_en"
#define MULTINET_SAMPLE_RATE_HZ              16000
#define COMMAND_LISTEN_TIMEOUT_MS             5000U
#define COMMAND_EVENT_QUEUE_LENGTH                4U

typedef struct {
    int command_id;
    const char *phrase;
} local_ai_command_t;

static const char *TAG = "local_ai";
static char s_multinet_model_name[] = R2_MULTINET_MODEL_NAME;

static const local_ai_command_t s_commands[] = {
    {1, "MOVE FORWARD"},
    {2, "MOVE BACK"},
    {3, "TURN LEFT"},
    {4, "TURN RIGHT"},
    {5, "STOP"},
    {6, "BE HAPPY"},
    {7, "BE SAD"},
    {8, "BE ANGRY"},
    {9, "BE SURPRISED"},
    {10, "GO TO SLEEP"},
    {11, "WAKE UP"},
    {12, "ENJOY"},
    {13, "MOTION MODE ON"},
    {14, "MOTION MODE OFF"}
};

static const esp_mn_iface_t *s_multinet;
static model_iface_data_t *s_multinet_data;
static int16_t *s_multinet_frame;
static size_t s_multinet_frame_samples;
static size_t s_multinet_samples_filled;
static QueueHandle_t s_command_event_queue;
static TickType_t s_listening_started_tick;
static bool s_commands_allocated;
static bool s_is_listening;
static bool s_initialized;

static void reset_listening(bool timed_out)
{
    s_is_listening = false;
    s_multinet_samples_filled = 0U;
    s_multinet->clean(s_multinet_data);

    if (timed_out) {
        ESP_LOGI(TAG, "Command listening timed out; returning to WakeNet");
    }
}

static void release_resources(void)
{
    s_is_listening = false;
    s_initialized = false;
    s_multinet_samples_filled = 0U;

    if (s_command_event_queue != NULL) {
        vQueueDelete(s_command_event_queue);
        s_command_event_queue = NULL;
    }

    if (s_commands_allocated) {
        esp_mn_commands_free();
        s_commands_allocated = false;
    }

    if (s_multinet_data != NULL && s_multinet != NULL) {
        s_multinet->destroy(s_multinet_data);
        s_multinet_data = NULL;
    }

    s_multinet = NULL;
    free(s_multinet_frame);
    s_multinet_frame = NULL;
    s_multinet_frame_samples = 0U;
    s_listening_started_tick = 0U;
}

static bool command_id_is_configured(int command_id)
{
    for (size_t i = 0U; i < (sizeof(s_commands) / sizeof(s_commands[0])); i++) {
        if (s_commands[i].command_id == command_id) {
            return true;
        }
    }

    return false;
}

static void log_invalid_commands(const esp_mn_error_t *error)
{
    if (error == NULL) {
        return;
    }

    for (int i = 0; i < error->num; i++) {
        const esp_mn_phrase_t *phrase =
            (error->phrases != NULL) ? error->phrases[i] : NULL;
        if (phrase != NULL) {
            ESP_LOGE(TAG, "MultiNet rejected command %d: '%s'",
                     phrase->command_id,
                     (phrase->string != NULL) ? phrase->string : "(unknown)");
        } else {
            ESP_LOGE(TAG, "MultiNet rejected command phrase at index %d", i);
        }
    }
}

esp_err_t local_ai_init(srmodel_list_t *models)
{
    if (s_initialized || s_multinet_data != NULL || s_commands_allocated) {
        return ESP_ERR_INVALID_STATE;
    }
    if (models == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (esp_srmodel_exists(models, R2_MULTINET_MODEL_NAME) < 0) {
        ESP_LOGE(TAG, "MultiNet model '%s' is missing from the model partition",
                 R2_MULTINET_MODEL_NAME);
        return ESP_ERR_NOT_FOUND;
    }

    s_multinet = esp_mn_handle_from_name(s_multinet_model_name);
    if (s_multinet == NULL) {
        ESP_LOGE(TAG, "No MultiNet interface is available for '%s'",
                 R2_MULTINET_MODEL_NAME);
        release_resources();
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (s_multinet->create == NULL ||
        s_multinet->get_language == NULL ||
        s_multinet->get_samp_rate == NULL ||
        s_multinet->get_samp_chunksize == NULL ||
        s_multinet->detect == NULL ||
        s_multinet->get_results == NULL ||
        s_multinet->clean == NULL ||
        s_multinet->destroy == NULL) {
        ESP_LOGE(TAG, "MultiNet '%s' is missing required operations",
                 R2_MULTINET_MODEL_NAME);
        release_resources();
        return ESP_ERR_NOT_SUPPORTED;
    }

    s_multinet_data = s_multinet->create(
        R2_MULTINET_MODEL_NAME,
        (int)COMMAND_LISTEN_TIMEOUT_MS);
    if (s_multinet_data == NULL) {
        ESP_LOGE(TAG, "Failed to create MultiNet model '%s'",
                 R2_MULTINET_MODEL_NAME);
        release_resources();
        return ESP_ERR_NO_MEM;
    }

    const char *language = s_multinet->get_language(s_multinet_data);
    const int sample_rate = s_multinet->get_samp_rate(s_multinet_data);
    const int frame_samples =
        s_multinet->get_samp_chunksize(s_multinet_data);
    if (language == NULL || strcmp(language, ESP_MN_ENGLISH) != 0 ||
        sample_rate != MULTINET_SAMPLE_RATE_HZ ||
        frame_samples <= 0 ||
        (size_t)frame_samples > (SIZE_MAX / sizeof(*s_multinet_frame))) {
        ESP_LOGE(TAG,
                 "Unsupported MultiNet format: language=%s, rate=%d Hz, "
                 "frame=%d samples",
                 (language != NULL) ? language : "(unknown)",
                 sample_rate,
                 frame_samples);
        release_resources();
        return ESP_ERR_NOT_SUPPORTED;
    }

    s_multinet_frame_samples = (size_t)frame_samples;
    s_multinet_frame = heap_caps_malloc(
        s_multinet_frame_samples * sizeof(*s_multinet_frame),
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_multinet_frame == NULL) {
        ESP_LOGE(TAG, "Failed to allocate the MultiNet input frame");
        release_resources();
        return ESP_ERR_NO_MEM;
    }

    if (esp_mn_commands_alloc(s_multinet, s_multinet_data) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to allocate the MultiNet command list");
        release_resources();
        return ESP_ERR_NO_MEM;
    }
    s_commands_allocated = true;

    for (size_t i = 0U; i < (sizeof(s_commands) / sizeof(s_commands[0])); i++) {
        esp_err_t err = esp_mn_commands_add(s_commands[i].command_id,
                                            s_commands[i].phrase);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to add MultiNet command %d ('%s'): %s",
                     s_commands[i].command_id,
                     s_commands[i].phrase,
                     esp_err_to_name(err));
            release_resources();
            return err;
        }
    }

    esp_mn_error_t *command_errors = esp_mn_commands_update();
    if (command_errors != NULL) {
        log_invalid_commands(command_errors);
        release_resources();
        return ESP_ERR_INVALID_ARG;
    }

    s_command_event_queue = xQueueCreate(COMMAND_EVENT_QUEUE_LENGTH,
                                         sizeof(local_ai_command_event_t));
    if (s_command_event_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create the MultiNet command event queue");
        release_resources();
        return ESP_ERR_NO_MEM;
    }

    s_initialized = true;
    ESP_LOGI(TAG,
             "MultiNet '%s' ready: English, %d Hz, %d-sample input frames, "
             "%u commands",
             R2_MULTINET_MODEL_NAME,
             sample_rate,
             frame_samples,
             (unsigned)(sizeof(s_commands) / sizeof(s_commands[0])));
    esp_mn_active_commands_print();
    return ESP_OK;
}

esp_err_t local_ai_start_command_listening(void)
{
    if (!s_initialized || s_multinet == NULL || s_multinet_data == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (s_is_listening) {
        return ESP_OK;
    }

    s_multinet->clean(s_multinet_data);
    s_multinet_samples_filled = 0U;
    s_listening_started_tick = xTaskGetTickCount();
    s_is_listening = true;
    ESP_LOGI(TAG, "Command listening started");
    return ESP_OK;
}

esp_err_t local_ai_stop_command_listening(void)
{
    if (!s_initialized || s_multinet == NULL || s_multinet_data == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (s_is_listening) {
        reset_listening(false);
    }
    if (s_command_event_queue != NULL) {
        xQueueReset(s_command_event_queue);
    }

    return ESP_OK;
}

esp_err_t local_ai_process_audio_frame(const int16_t *samples,
                                       size_t sample_count)
{
    if (!s_initialized || s_multinet == NULL || s_multinet_data == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (samples == NULL || sample_count == 0U) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_is_listening) {
        return ESP_OK;
    }

    const TickType_t elapsed_ticks =
        xTaskGetTickCount() - s_listening_started_tick;
    if (elapsed_ticks >= pdMS_TO_TICKS(COMMAND_LISTEN_TIMEOUT_MS)) {
        reset_listening(true);
        return ESP_OK;
    }

    for (size_t i = 0U; i < sample_count; i++) {
        s_multinet_frame[s_multinet_samples_filled++] = samples[i];
        if (s_multinet_samples_filled != s_multinet_frame_samples) {
            continue;
        }

        s_multinet_samples_filled = 0U;
        const esp_mn_state_t state =
            s_multinet->detect(s_multinet_data, s_multinet_frame);
        if (state == ESP_MN_STATE_DETECTED) {
            esp_mn_results_t *results =
                s_multinet->get_results(s_multinet_data);
            if (results == NULL || results->num <= 0 ||
                results->num > ESP_MN_RESULT_MAX_NUM) {
                ESP_LOGW(TAG, "MultiNet detected speech without a valid result");
            } else {
                const int command_id = results->command_id[0];
                if (!command_id_is_configured(command_id)) {
                    ESP_LOGW(TAG,
                             "MultiNet returned unconfigured command ID %d",
                             command_id);
                } else {
                    const local_ai_command_event_t event = {
                        .command_id = command_id,
                    };
                    if (xQueueSend(s_command_event_queue, &event, 0) != pdTRUE) {
                        ESP_LOGW(TAG,
                                 "MultiNet command queue full; dropping ID %d",
                                 command_id);
                    }
                }
            }

            reset_listening(false);
            return ESP_OK;
        }
        if (state == ESP_MN_STATE_TIMEOUT) {
            reset_listening(true);
            return ESP_OK;
        }
        if (state != ESP_MN_STATE_DETECTING) {
            ESP_LOGE(TAG, "MultiNet returned unknown state %d", (int)state);
            reset_listening(false);
            return ESP_FAIL;
        }
    }

    return ESP_OK;
}

esp_err_t local_ai_get_command_event(local_ai_command_event_t *event,
                                     uint32_t timeout_ms)
{
    if (event == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized || s_command_event_queue == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xQueueReceive(s_command_event_queue,
                      event,
                      pdMS_TO_TICKS(timeout_ms)) == pdTRUE) {
        return ESP_OK;
    }

    return ESP_ERR_TIMEOUT;
}

bool local_ai_is_ready(void)
{
    return s_initialized;
}

esp_err_t local_ai_deinit(void)
{
    if (!s_initialized && s_multinet == NULL &&
        s_multinet_data == NULL && !s_commands_allocated) {
        return ESP_OK;
    }

    release_resources();
    ESP_LOGI(TAG, "MultiNet resources released");
    return ESP_OK;
}
