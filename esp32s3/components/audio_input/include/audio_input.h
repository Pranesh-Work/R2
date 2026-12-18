#pragma once

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

typedef struct {
    float rms;  /* Linear RMS amplitude, normalized to full scale (0.0-1.0). */
    float peak; /* Peak absolute amplitude, normalized to full scale (0.0-1.0). */
} audio_input_level_t;

/*
 * Initialize the INMP441 receiver on I2S0 using GPIO4 (BCLK), GPIO5 (WS),
 * and GPIO6 (DIN). The shared I2C bus is not used by this component.
 */
esp_err_t audio_input_init(void);

/*
 * Read up to sample_capacity mono PCM samples.
 * Each returned int32_t is a sign-extended 24-bit INMP441 sample.
 * samples_read receives the number of complete samples read.
 */
esp_err_t audio_input_read(int32_t *samples,
                           size_t sample_capacity,
                           size_t *samples_read,
                           uint32_t timeout_ms);

/*
 * Calculate normalized RMS and absolute peak levels from signed 24-bit PCM.
 * Both output levels are linear amplitudes relative to 24-bit full scale.
 */
esp_err_t audio_input_get_level(const int32_t *samples,
                                size_t sample_count,
                                audio_input_level_t *level);

/* Stop I2S and release its channel. Safe to call when already deinitialized. */
esp_err_t audio_input_deinit(void);
