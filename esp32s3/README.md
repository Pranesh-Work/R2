# ESP32-S3 firmware

Main-controller firmware for the ESP32-S3 DevKitC-1 N16R8. It is built with
ESP-IDF v5.5.4 and uses 16 MB flash plus 8 MB Octal PSRAM. ESP-SR 2.6.2 is
pinned through the Component Manager manifest and lockfile.

## Implemented features

- SH1106 128x64 OLED expressions and blink animations.
- TTP223 touch input on GPIO 10.
- BMI323 accelerometer/gyroscope used for shake detection.
- INMP441 microphone capture and ESP-SR AFE/WakeNet processing.
- WakeNet model `wn10_hiesp`, which recognizes the temporary phrase
  "Hi, ESP". Detection events are logged by the AFE task and handled in the
  application loop.

The final wake phrase "Hey R2" is not in the current built-in model and has
not been replaced or implemented. MultiNet is included in the model package
but is not initialized; fixed command recognition is not active. ToF, audio
output, motor control, and camera communication are not integrated into this
application.

## Hardware connections

| Device | Signal | ESP32-S3 GPIO / setting |
| --- | --- | --- |
| Shared I2C | SDA | GPIO 8 |
| Shared I2C | SCL | GPIO 9 |
| TTP223 | SIG/OUT | GPIO 10, active high |
| INMP441 | SCK/BCLK | GPIO 4 |
| INMP441 | WS/LRCLK | GPIO 5 |
| INMP441 | SD/DOUT | GPIO 6 |
| INMP441 | L/R | GND (left channel) |
| SH1106 | I2C address | `0x3C` (7-bit), 100 kHz |

Power the microphone and display according to their module specifications,
share ground with the ESP32-S3, and use suitable external I2C pull-ups.

## Runtime behavior

The application initializes the shared I2C bus, BMI323, display, touch input,
microphone, and voice-recognition component. The microphone capture task is
the only reader of the I2S channel. It sends its captured samples to the AFE;
the AFE fetch task sends WakeNet events to the main application loop. The
application reports the `wn10_hiesp` event as "Hi, ESP".

The INMP441 uses 16 kHz, mono, 32-bit I2S slots containing signed 24-bit
samples. The audio-input component converts the existing signed samples to
PCM16 for the AFE and accumulates samples using the runtime AFE feed chunk
size. The assumed sample alignment has not been independently measured.

Standard blinking runs for 15 seconds, followed by speed blinking for
10 seconds, repeating. A touch starts a three-second blush followed by the
next emotion for five seconds. The emotion sequence is happy, sad, angry,
sleepy, and surprised. Shake detection uses the acceleration delta and gyro
thresholds in `main/main.c`; a detected shake starts a 3.5-second dizzy
animation, with a two-second cooldown.

Periodic microphone RMS/peak, AFE/VAD frame, task-stack, and numeric IMU
telemetry are disabled. Startup and error logs, interaction/animation event
logs, and WakeNet detection logs remain enabled.

## Build, flash, and monitor

Activate ESP-IDF v5.5.4, then run these commands from this directory:

```bash
idf.py set-target esp32s3
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

Replace `/dev/ttyACM0` if the board uses another port. The custom partition
table in `partitions.csv` contains a 4 MiB factory application and a 6 MiB
`model` data partition. `sdkconfig.defaults` selects 16 MB flash, Octal PSRAM,
`wn10_hiesp`, and MN7 model assets; the firmware only activates WakeNet.
