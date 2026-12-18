#include "audio_input.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "driver/i2s_std.h"
#include "esp_log.h"

#define AUDIO_INPUT_I2S_PORT          I2S_NUM_0
#define AUDIO_INPUT_SAMPLE_RATE_HZ    16000
#define AUDIO_INPUT_BCLK_GPIO         GPIO_NUM_4
#define AUDIO_INPUT_WS_GPIO           GPIO_NUM_5
#define AUDIO_INPUT_DIN_GPIO          GPIO_NUM_6
#define AUDIO_INPUT_SLOT_BITS         32U
#define AUDIO_INPUT_SAMPLE_BITS       24U
#define AUDIO_INPUT_PADDING_BITS      (AUDIO_INPUT_SLOT_BITS - AUDIO_INPUT_SAMPLE_BITS)
#define AUDIO_INPUT_FULL_SCALE        8388608.0
#define AUDIO_INPUT_MIN_SAMPLE        (-8388608)
#define AUDIO_INPUT_MAX_SAMPLE        8388607

static const char *TAG = "audio_input";

static i2s_chan_handle_t s_rx_channel;
static bool s_channel_enabled;

static int32_t decode_inmp441_sample(uint32_t slot)
{
    const uint32_t payload = slot >> AUDIO_INPUT_PADDING_BITS;

    if ((payload & 0x00800000U) != 0U) {
        return (int32_t)payload - 0x01000000;
    }

    return (int32_t)payload;
}

esp_err_t audio_input_init(void)
{
    if (s_rx_channel != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    const i2s_chan_config_t channel_config =
        I2S_CHANNEL_DEFAULT_CONFIG(AUDIO_INPUT_I2S_PORT, I2S_ROLE_MASTER);

    esp_err_t err = i2s_new_channel(&channel_config, NULL, &s_rx_channel);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to allocate I2S RX channel: %s",
                 esp_err_to_name(err));
        s_rx_channel = NULL;
        return err;
    }

    i2s_std_config_t standard_config = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AUDIO_INPUT_SAMPLE_RATE_HZ),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
            I2S_DATA_BIT_WIDTH_32BIT,
            I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = AUDIO_INPUT_BCLK_GPIO,
            .ws = AUDIO_INPUT_WS_GPIO,
            .dout = I2S_GPIO_UNUSED,
            .din = AUDIO_INPUT_DIN_GPIO,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false,
            },
        },
    };

    standard_config.slot_cfg.slot_bit_width = I2S_SLOT_BIT_WIDTH_32BIT;
    standard_config.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;
#if !SOC_I2S_HW_VERSION_1
    standard_config.slot_cfg.left_align = true;
#endif

    err = i2s_channel_init_std_mode(s_rx_channel, &standard_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure standard I2S RX: %s",
                 esp_err_to_name(err));
        goto init_failed;
    }

    err = i2s_channel_enable(s_rx_channel);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enable I2S RX: %s", esp_err_to_name(err));
        goto init_failed;
    }

    s_channel_enabled = true;
    ESP_LOGI(TAG,
             "INMP441 ready: %d Hz, 32-bit Philips I2S, left mono "
             "(BCLK GPIO%d, WS GPIO%d, DIN GPIO%d)",
             AUDIO_INPUT_SAMPLE_RATE_HZ,
             AUDIO_INPUT_BCLK_GPIO,
             AUDIO_INPUT_WS_GPIO,
             AUDIO_INPUT_DIN_GPIO);

    return ESP_OK;

init_failed:
    if (s_rx_channel != NULL) {
        esp_err_t cleanup_err = i2s_del_channel(s_rx_channel);
        if (cleanup_err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to release I2S RX after init error: %s",
                     esp_err_to_name(cleanup_err));
        } else {
            s_rx_channel = NULL;
        }
    }

    return err;
}

esp_err_t audio_input_read(int32_t *samples,
                           size_t sample_capacity,
                           size_t *samples_read,
                           uint32_t timeout_ms)
{
    if (samples_read == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    *samples_read = 0;

    if (samples == NULL || sample_capacity == 0U ||
        sample_capacity > (SIZE_MAX / sizeof(*samples))) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_rx_channel == NULL || !s_channel_enabled) {
        return ESP_ERR_INVALID_STATE;
    }

    const size_t buffer_size = sample_capacity * sizeof(*samples);
    size_t bytes_read = 0;
    esp_err_t err = i2s_channel_read(s_rx_channel,
                                    samples,
                                    buffer_size,
                                    &bytes_read,
                                    timeout_ms);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2S read failed: %s", esp_err_to_name(err));
        return err;
    }
    if ((bytes_read % sizeof(*samples)) != 0U) {
        ESP_LOGE(TAG, "I2S returned a partial 32-bit slot (%u bytes)",
                 (unsigned)bytes_read);
        return ESP_ERR_INVALID_SIZE;
    }

    const size_t count = bytes_read / sizeof(*samples);
    for (size_t i = 0; i < count; i++) {
        samples[i] = decode_inmp441_sample((uint32_t)samples[i]);
    }

    *samples_read = count;
    return ESP_OK;
}

esp_err_t audio_input_get_level(const int32_t *samples,
                                size_t sample_count,
                                audio_input_level_t *level)
{
    if (samples == NULL || sample_count == 0U || level == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    double sum_squares = 0.0;
    double peak = 0.0;

    for (size_t i = 0; i < sample_count; i++) {
        const int32_t sample = samples[i];
        if (sample < AUDIO_INPUT_MIN_SAMPLE ||
            sample > AUDIO_INPUT_MAX_SAMPLE) {
            return ESP_ERR_INVALID_ARG;
        }

        const double normalized =
            (double)sample / AUDIO_INPUT_FULL_SCALE;
        const double magnitude = (normalized < 0.0) ? -normalized : normalized;

        sum_squares += normalized * normalized;
        if (magnitude > peak) {
            peak = magnitude;
        }
    }

    level->rms = (float)sqrt(sum_squares / (double)sample_count);
    level->peak = (float)peak;
    return ESP_OK;
}

esp_err_t audio_input_deinit(void)
{
    if (s_rx_channel == NULL) {
        return ESP_OK;
    }

    if (s_channel_enabled) {
        esp_err_t err = i2s_channel_disable(s_rx_channel);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to disable I2S RX: %s",
                     esp_err_to_name(err));
            return err;
        }
        s_channel_enabled = false;
    }

    esp_err_t err = i2s_del_channel(s_rx_channel);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to delete I2S RX channel: %s",
                 esp_err_to_name(err));
        return err;
    }

    s_rx_channel = NULL;
    ESP_LOGI(TAG, "INMP441 I2S channel released");
    return ESP_OK;
}
