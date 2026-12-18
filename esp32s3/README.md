# ESP32-S3 firmware

This project contains the R2 main-controller firmware, excluding camera capture.
It coordinates the robot modules and will receive camera data from the ESP32-CAM
through `components/communication/uart_link/`.

## OLED expressions and animation test

The SH1106 128x64 OLED uses:

| Setting | Value |
| --- | --- |
| I2C controller | I2C0 |
| I2C address | `0x3C` (7-bit) |
| I2C frequency | 100 kHz |
| SDA | GPIO 8 |
| SCL | GPIO 9 |

The TTP223 touch module connects to 3V3 and GND, with SIG/OUT on GPIO 10. Its
output is configured as active-high, the usual TTP223 default. If the module's
polarity has been changed, set `TTP223_ACTIVE_LEVEL` in
`components/touch/touch.c` to `0`.

Build the standalone ESP32-S3 project from this directory with ESP-IDF v5.5.4:

```bash
idf.py set-target esp32s3
idf.py build
idf.py -p <PORT> flash monitor
```

Replace `<PORT>` with the confirmed serial device, for example `/dev/ttyACM0`.
The firmware initializes the shared I2C bus before probing the OLED and
initializing the BMI323 and SH1106. BMI323 accelerometer and gyroscope readings
are used for shake detection and logged every 500 ms. While idle, the display
starts with random normal blinking for 15 seconds, then random speed blinking
for 10 seconds, repeating that cycle. Two consecutive samples with acceleration
delta at least 2.0 g or gyro magnitude at least 2000 dps trigger a 3.5-second
dizzy animation; shake reactions have a 2-second cooldown before another can
start.
A touch on GPIO 10 starts the fluttering blush animation for three seconds,
then shows the next emotion for five seconds. A touch during that emotion
immediately starts another blush sequence; touches during blush are ignored.
The other expressions are sad, angry, sleepy, and surprised, using the falling
tear, steam puff, floating Z, and shock-shake animations. After surprised, the
sequence returns to happy. `display_set_emotion()` selects an expression,
`display_set_standard_blink_mode()` selects normal or speed blinking, and
`display_update()` advances animations and should be called regularly by the
application. The checkerboard remains available through
`display_show_test_pattern()` for connection diagnostics.
Shake sensitivity can be tuned using the thresholds in `main/main.c`.

Blink animation targets 40 ms frame steps, but full-frame I2C transfers at
100 kHz can limit the actual refresh rate.

The serial log reports each expression change and detected touch. An I2C probe,
display write, or touch GPIO configuration failure is reported rather than
silently ignored.

The ESP-IDF driver's internal pull-ups are enabled as a weak fallback; proper
external pull-ups are preferred. Confirm OLED supply voltage and common ground
before powering the display. This test does not imply other R2 hardware is
connected or tested.

## INMP441 microphone input

The INMP441 digital MEMS microphone is supported through the
`components/audio_input/` component using the ESP-IDF v5.5.4 standard I2S
driver.

| INMP441 pin | ESP32-S3 connection |
| --- | --- |
| VDD | 3.3 V |
| GND | GND |
| SCK / BCLK | GPIO 4 |
| WS / LRCLK | GPIO 5 |
| SD / DOUT | GPIO 6 |
| L/R | GND (left channel) |

The microphone uses I2S0 in Philips standard mode, with a 16 kHz sample rate,
32-bit slots, and mono left-channel capture. The microphone provides signed
24-bit audio samples.

The component provides initialization, audio reading, RMS and peak level
calculation, and deinitialization APIs. It does not use the shared I2C bus.

**Current status:** The main application sends the microphone's signed 24-bit
samples through `components/voice_recognition/` to the ESP-SR AFE as PCM16.
This checkpoint uses WebRTC VAD. WakeNet detection and MultiNet command
recognition are not active yet; `wn10_hiesp` and `mn7_en` are selected for
later checkpoints. Hardware sample alignment and AFE processing still need
validation on the connected board.
