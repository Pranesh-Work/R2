# ESP-SR AFE input

This component receives signed 24-bit mono samples from the existing INMP441
capture path, converts them to the signed 16-bit PCM format required by
ESP-SR, and feeds complete frames to the Audio Front-End (AFE).

## Current scope

- Uses the model partition labelled `model`.
- Configures ESP-SR 2.6.2 AFE for one microphone, 16 kHz, and high-performance
  speech-recognition mode.
- Enables WakeNet model `wn10_hiesp` with `DET_MODE_90` ("Hi, ESP").
- Uses the configured WebRTC voice-activity detector and leaves AEC disabled.
- Reports WakeNet events through a FreeRTOS queue for the application context.
- Logs WakeNet events without periodic AFE or microphone telemetry.
- Leaves periodic microphone level, AFE/VAD frame, and task-stack telemetry
  disabled; startup and error logs remain enabled.
- Does not initialize or run MultiNet.
- Does not create or read an I2S channel. The existing microphone task remains
  the only I2S reader.

MultiNet commands and R2 actions are later checkpoints.

## Model and partition configuration

The project selects `wn10_hiesp` and `mn7_en` in `sdkconfig.defaults` so the
model package is ready for later checkpoints. ESP-SR packages selected models
in `build/srmodels/srmodels.bin` and flashes them to the `model` partition when
`idf.py flash` is run. The current partition table reserves 6 MiB for that
partition and 4 MiB for the single factory application.

At startup, `esp_srmodel_init("model")` loads the model list. This component
checks that `wn10_hiesp` is present and activates it through the AFE. MN7 may
remain in the model package but is not initialized or run.

## Public API

```c
esp_err_t voice_recognition_init(void);

esp_err_t voice_recognition_process_samples(const int32_t *samples,
                                            size_t sample_count);

esp_err_t voice_recognition_get_wake_event(voice_wake_event_t *event,
                                           uint32_t timeout_ms);

esp_err_t voice_recognition_deinit(void);
```

`voice_recognition_process_samples()` accepts the sign-extended 24-bit PCM
returned by `audio_input_read()`. Each sample is divided by 256 to produce a
signed 16-bit PCM sample. Input is accumulated until the runtime AFE feed frame
size, queried from `get_feed_chunksize()`, is complete.

The AFE fetch task queues the one-based WakeNet model and wake-word indices.
The application receives these events with `voice_recognition_get_wake_event()`;
display and other application behavior remain outside the fetch task.
The current hardware test log has reported model index 1 and word index 1 as
"Hi, ESP". This records the observed test result, not a guarantee of detection
in every environment.

The component requires the caller to stop feeding samples before
`voice_recognition_deinit()` is called.

## Validation notes

The ESP-SR result frame size and feed frame size are queried from the created
AFE instance at runtime. Hardware bit alignment for the INMP441 must still be
confirmed using captured samples; the component relies on the existing
`audio_input` decoder's signed 24-bit output.
