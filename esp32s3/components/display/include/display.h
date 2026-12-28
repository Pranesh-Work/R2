#pragma once

#include <stdbool.h>

#include "esp_err.h"

typedef enum {
    DISPLAY_EMOTION_HAPPY,
    DISPLAY_EMOTION_SAD,
    DISPLAY_EMOTION_ANGRY,
    DISPLAY_EMOTION_SLEEPY,
    DISPLAY_EMOTION_SURPRISED,
    DISPLAY_EMOTION_BLUSH,
    DISPLAY_EMOTION_COUNT,
} display_emotion_t;

typedef enum {
    DISPLAY_BLINK_NORMAL,
    DISPLAY_BLINK_SPEED,
} display_blink_mode_t;

esp_err_t display_init(void);
esp_err_t display_set_power(bool enabled);
esp_err_t display_set_updates_enabled(bool enabled);
esp_err_t display_show_test_pattern(void);
esp_err_t display_set_emotion(display_emotion_t emotion);
esp_err_t display_get_emotion(display_emotion_t *emotion);
esp_err_t display_start_dizzy_animation(void);
esp_err_t display_set_standard_blink_mode(display_blink_mode_t mode);
esp_err_t display_update(void);
