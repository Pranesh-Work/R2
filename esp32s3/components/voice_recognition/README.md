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
- Keeps WakeNet running continuously. MultiNet listening is gated by the
  application's operating-state manager and runs only in active mode.
- Starts English MultiNet command listening after WakeNet or active-mode
  enablement and sends recognized command IDs through a FreeRTOS queue.
- Logs WakeNet events without periodic AFE or microphone telemetry.
- Leaves periodic microphone level, AFE/VAD frame, and task-stack telemetry
  disabled; startup and error logs remain enabled.
- Does not create or read an I2S channel. The existing microphone task remains
  the only I2S reader.

The local AI component owns MultiNet setup, command configuration, timeout, and
recognition. The application receives command IDs and remains responsible for
any future display or motor actions.

## Model and partition configuration

The project selects `wn10_hiesp` and `mn7_en` in `sdkconfig.defaults` so the
model package is ready for later checkpoints. ESP-SR packages selected models
in `build/srmodels/srmodels.bin` and flashes them to the `model` partition when
`idf.py flash` is run. The current partition table reserves 6 MiB for that
partition and 4 MiB for the single factory application.

At startup, `esp_srmodel_init("model")` loads the model list. This component
checks that `wn10_hiesp` is present and activates it through the AFE. The
peripheral manager prepares `mn7_en` only after WakeNet activation, outside the
AFE fetch task, and registers the runtime command vocabulary then. If MultiNet
initialization fails, WakeNet continues to operate.

## Public API

```c
esp_err_t voice_recognition_init(void);

esp_err_t voice_recognition_process_samples(const int32_t *samples,
                                            size_t sample_count);

esp_err_t voice_recognition_prepare_multinet(void);

esp_err_t voice_recognition_set_multinet_enabled(bool enabled);

esp_err_t voice_recognition_get_wake_event(voice_wake_event_t *event,
                                           uint32_t timeout_ms);

esp_err_t voice_recognition_get_command_event(voice_command_event_t *event,
                                              uint32_t timeout_ms);

bool voice_recognition_multinet_ready(void);

esp_err_t voice_recognition_deinit(void);
```

`voice_recognition_process_samples()` accepts the sign-extended 24-bit PCM
returned by `audio_input_read()`. Each sample is divided by 256 to produce a
signed 16-bit PCM sample. Input is accumulated until the runtime AFE feed frame
size, queried from `get_feed_chunksize()`, is complete.

MultiNet resources are not created during standby boot. The activation manager
calls `voice_recognition_prepare_multinet()` after WakeNet activation; the
fetch task remains responsible for all MultiNet listening and audio processing.
While the command gate is disabled, no AFE frames are passed to MultiNet.

The AFE fetch task queues the one-based WakeNet model and wake-word indices.
The application receives these events with `voice_recognition_get_wake_event()`;
display and other application behavior remain outside the fetch task.
The current hardware test log has reported model index 1 and word index 1 as
"Hi, ESP". This records the observed test result, not a guarantee of detection
in every environment.

After the application enables MultiNet for active mode, control requests are
handled by the AFE fetch task itself. That task starts/stops listening and
passes subsequent AFE output frames (mono signed PCM16 at 16 kHz) to MultiNet,
avoiding concurrent access to the recognizer. MultiNet input frame size is
queried from its 2.6.2 interface, and AFE frames are accumulated to that size.
The microphone capture task remains the only caller of `audio_input_read()`.

The MultiNet session ends on a detected command or after five seconds, then
cleans its recognition state and returns to WakeNet listening. The application
receives recognized command IDs using
`voice_recognition_get_command_event()`. It must stop feeding samples before
`voice_recognition_deinit()` is called.

## Validation notes

The ESP-SR result frame size and feed frame size are queried from the created
AFE instance at runtime. Hardware bit alignment for the INMP441 must still be
confirmed using captured samples; the component relies on the existing
`audio_input` decoder's signed 24-bit output.
