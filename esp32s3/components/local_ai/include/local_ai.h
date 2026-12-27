#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "model_path.h"

typedef struct {
    int command_id;
} local_ai_command_event_t;

esp_err_t local_ai_init(srmodel_list_t *models);
esp_err_t local_ai_start_command_listening(void);
esp_err_t local_ai_stop_command_listening(void);
esp_err_t local_ai_process_audio_frame(const int16_t *samples,
                                       size_t sample_count);
esp_err_t local_ai_get_command_event(local_ai_command_event_t *event,
                                     uint32_t timeout_ms);
bool local_ai_is_ready(void);
esp_err_t local_ai_deinit(void);
