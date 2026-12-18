# R2 system architecture

## Firmware projects

R2 has two separate firmware directories:

- `esp32s3/` is the active main-controller ESP-IDF project.
- `esp32cam/` is a scaffold. Camera capture and UART transfer to the
  ESP32-S3 are not implemented.

The current ESP32-S3 application integrates the SH1106 display, TTP223 touch
input, BMI323 IMU, INMP441 audio input, and ESP-SR AFE with WakeNet. It does
not use cloud speech recognition.

## ESP32-S3 application flow

At startup, `main/main.c` initializes the shared I2C bus, BMI323, display,
touch input, microphone capture, and voice-recognition component. The
application loop updates the display and handles touch and shake events.

### Audio and wake-word flow

```text
INMP441
  -> I2S0 / audio_input component
  -> single audio_input_task reader
  -> signed 24-bit samples converted to PCM16
  -> AFE feed, accumulated to runtime feed chunk size
  -> ESP-SR AFE / WakeNet wn10_hiesp
  -> AFE fetch task checks wakeup_state
  -> FreeRTOS wake-event queue (model index, word index)
  -> main application loop logs "Hi, ESP"
```

Only the microphone capture task calls `audio_input_read()`. The AFE fetch
task consumes AFE results; it does not read I2S or call display APIs. Feed and
fetch chunk sizes are obtained from the created AFE instance rather than
hardcoded.

The AFE is configured for one microphone (`"M"`), 16 kHz, PCM16 input,
`AFE_TYPE_SR`, `AFE_MODE_HIGH_PERF`, WakeNet `wn10_hiesp`, and `DET_MODE_90`.
AEC is disabled for this single-microphone input. The existing WebRTC VAD and
noise-suppression selections are retained. The microphone decoder currently
interprets the 24-bit payload as bits 31:8 and sign-extends it; this alignment
assumption has not been independently measured.

The fetch task edge-filters repeated consecutive `WAKENET_DETECTED` results
and sends the one-based model and wake-word indices to the application. For
the current single model and wake word, index 1/1 is logged as "Hi, ESP".
Other indices are reported as unexpected rather than treated as the current
phrase.

## Other application behavior

- The SH1106 uses the shared I2C bus.
- The BMI323 is read by the application loop and used for shake detection.
- TTP223 is read as a GPIO input.
- Touch and shake events drive existing display animations.
- Numeric IMU, microphone RMS/peak, AFE/VAD frame, and task-stack telemetry
  are currently disabled. Startup, error, interaction, and wake-event logs
  remain enabled.

## Model, memory, and partition layout

The application targets an ESP32-S3 DevKitC-1 N16R8 with 16 MB flash and
8 MB Octal PSRAM. The custom partition table reserves a 4 MiB factory
application and a 6 MiB data partition labelled `model`. ESP-SR 2.6.2 loads
the selected model assets from that partition at startup.

`wn10_hiesp` is the active temporary wake phrase ("Hi, ESP"). MN7 English
assets may be present in the model image, but MultiNet is not initialized.
The final preferred phrase "Hey R2" is not supplied by the selected built-in
model and has not been implemented.

## Verification status and next work

A hardware serial log supplied during development showed WakeNet reporting
model index 1, word index 1, followed by the application log "Wake word
detected: Hi, ESP". This is evidence of a detection on that test run, not a
claim of detection reliability in all environments.

Remaining work includes validating audio alignment and detection performance
under varied conditions. MultiNet commands, a custom "Hey R2" model, ToF,
audio output, motor control, and ESP32-CAM communication are not part of the
current runtime application.
