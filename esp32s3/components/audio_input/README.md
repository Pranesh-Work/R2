# INMP441 audio input

This component captures mono audio from an INMP441 I2S MEMS microphone using
the ESP-IDF v5.5.4 standard I2S driver. It does not initialize or use the
shared I2C bus. The R2 application integrates it with the ESP-SR AFE through
one microphone-reader task.

## Microphone and wiring

The INMP441 is a bottom-port digital MEMS microphone with a 24-bit I2S output.
Power it from 3.3 V only and connect its ground to the ESP32-S3 ground.

| INMP441 pin | ESP32-S3 DevKitC-1 N16R8 |
| --- | --- |
| VDD | 3.3 V |
| GND | GND |
| SCK / BCLK | GPIO 4 |
| WS / LRCLK | GPIO 5 |
| SD / DOUT | GPIO 6 |
| L/R | GND (left channel) |

GPIOs 4, 5, and 6 are used by this microphone component. It does not alter any
other R2 pin assignments.

## I2S configuration

- Peripheral: I2S0, ESP32-S3 master receiver
- Protocol: Standard Philips I2S
- Sample rate: 16,000 samples/second
- Data width and slot width: 32 bits
- Microphone payload: signed 24-bit two's-complement PCM
- Channel: left mono slot
- BCLK / WS / DIN: GPIO 4 / GPIO 5 / GPIO 6
- DMA: enabled by the ESP-IDF I2S channel driver

The microphone places its 24 payload bits at the beginning of a 32-bit slot
(most-significant bits first); the low 8 bits of the slot are padding. The
Philips configuration accounts for the one-BCLK I2S phase shift, while the
ESP32-S3 I2S configuration uses left alignment. The component therefore
extracts bits 31:8, then explicitly sign-extends bit 23 into an `int32_t`.
Returned samples range from -8,388,608 to 8,388,607.

The software configuration follows the INMP441 I2S format and ESP-IDF's
standard-mode alignment behavior. The decoder extracts bits 31:8 and
sign-extends the 24-bit value. WakeNet detection has been observed on the
connected microphone, but the bit alignment has not been independently
measured. Do not treat the conversion as a calibrated audio-level reference.

## Public API

Include `audio_input.h`. The application that uses this component must declare
an ESP-IDF dependency on `audio_input`.

```c
esp_err_t audio_input_init(void);

esp_err_t audio_input_read(int32_t *samples,
                           size_t sample_capacity,
                           size_t *samples_read,
                           uint32_t timeout_ms);

esp_err_t audio_input_get_level(const int32_t *samples,
                                size_t sample_count,
                                audio_input_level_t *level);

esp_err_t audio_input_deinit(void);
```

`audio_input_read()` blocks for I2S data up to `timeout_ms`, writes at most
`sample_capacity` converted mono samples, and reports the number of complete
samples in `samples_read`. It returns `ESP_ERR_INVALID_STATE` if called before
initialization or after deinitialization.

`audio_input_get_level()` remains available for applications or tests that
need to measure signed 24-bit PCM returned by
`audio_input_read()`. Both output fields are linear, normalized amplitudes:

- RMS: `sqrt(sum(sample_normalized * sample_normalized) / sample_count)`
- Peak: the largest absolute normalized sample
- Normalization: divide signed PCM by 8,388,608 (negative full scale maps to
  -1.0; positive maximum is just below 1.0)

The function returns `ESP_ERR_INVALID_ARG` for null pointers, an empty input,
or samples outside the signed 24-bit range.

`audio_input_deinit()` disables the I2S channel and releases it. Calling it
when already deinitialized succeeds.

## Integration and example use

In the R2 application, the audio task in `main/main.c` is the only caller of
`audio_input_read()`. It forwards each captured block to
`voice_recognition_process_samples()`; the AFE does not open or read another
I2S channel. Periodic RMS/peak output is currently disabled, although the
level-calculation API remains available.

For an isolated component test, a test application may capture a short block
and inspect its levels. Do not run this reader concurrently with the R2
application:

```c
int32_t samples[512];
size_t samples_read = 0;
audio_input_level_t level;

ESP_ERROR_CHECK(audio_input_init());
ESP_ERROR_CHECK(audio_input_read(samples,
                                 sizeof(samples) / sizeof(samples[0]),
                                 &samples_read,
                                 1000));
if (samples_read > 0) {
    ESP_ERROR_CHECK(audio_input_get_level(samples, samples_read, &level));
    ESP_LOGI("MIC", "RMS %.5f, peak %.5f", level.rms, level.peak);
}
ESP_ERROR_CHECK(audio_input_deinit());
```

This component provides I2S capture and level calculation only. Wake-word
detection is implemented separately by `components/voice_recognition/`;
MultiNet commands and command-to-expression behavior are not implemented.
