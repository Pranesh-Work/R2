#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

typedef struct {
    int wake_word_index;
    int wakenet_model_index;
} voice_wake_event_t;

typedef struct {
    int command_id;
} voice_command_event_t;

/* Initialize the ESP-SR AFE and enable the configured WakeNet model. */
esp_err_t voice_recognition_init(void);

/*
 * Feed signed 24-bit microphone samples returned by audio_input_read().
 * Samples are converted to PCM16 and accumulated into AFE-sized frames.
 */
esp_err_t voice_recognition_process_samples(const int32_t *samples,
                                            size_t sample_count);
/*
 * Load and prepare MultiNet outside the AFE fetch task after WakeNet
 * activation.
 */
esp_err_t voice_recognition_prepare_multinet(void);
esp_err_t voice_recognition_set_multinet_enabled(bool enabled);
esp_err_t voice_recognition_release_multinet(void);

/*
 * Receive a WakeNet event. Returns ESP_ERR_TIMEOUT when no event is available.
 */
esp_err_t voice_recognition_get_wake_event(voice_wake_event_t *event,
                                           uint32_t timeout_ms);

/*
 * Receive a MultiNet command event. Returns ESP_ERR_TIMEOUT when no event is
 * available, and ESP_ERR_INVALID_STATE if MultiNet is unavailable.
 */
esp_err_t voice_recognition_get_command_event(voice_command_event_t *event,
                                              uint32_t timeout_ms);

/* Report whether MultiNet has been prepared successfully. */
bool voice_recognition_multinet_ready(void);

/* Stop the AFE fetch task and release AFE/model resources. */
esp_err_t voice_recognition_deinit(void);
