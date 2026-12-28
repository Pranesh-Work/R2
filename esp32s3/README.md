# ESP32-S3 firmware

Main-controller firmware for the ESP32-S3 DevKitC-1 N16R8. It is built with
ESP-IDF v5.5.4 and uses 16 MB flash plus 8 MB Octal PSRAM. ESP-SR 2.6.2 is
pinned through the Component Manager manifest and lockfile.

## Implemented features

- SH1106 128x64 OLED expressions and blink animations.
- TTP223 touch input on GPIO 10.
- BMI323 accelerometer/gyroscope used for shake detection.
- INMP441 microphone capture and ESP-SR AFE/WakeNet processing.
- WakeNet-controlled standby/active peripheral lifecycle.
- VL53L5CX 8x8 ranging at 5 Hz with directional obstacle awareness.
- WakeNet model `wn10_hiesp`, which recognizes the temporary phrase
  "Hi, ESP". Detection events are logged by the AFE task and handled in the
  application loop.

The final wake phrase "Hey R2" is not in the current built-in model and has
not been replaced or implemented. The existing MultiNet vocabulary remains
available only in active mode. Obstacle awareness reports measurements and
does not control motors. Audio output and camera communication are not
integrated into this application.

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
| SmartElex VL53L5CX (TIFSS0392) | Power / I2C | 3V3, GND, shared SDA/SCL |
| SH1106 | I2C address | `0x3C` (7-bit), 100 kHz |

Power the microphone and display according to their module specifications,
share ground with the ESP32-S3, and use suitable external I2C pull-ups.

## Runtime behavior

At boot the application initializes the shared I2C bus and OLED controller
(left powered off), then starts microphone capture and WakeNet. BMI323, touch
processing, and ToF ranging activate asynchronously after WakeNet detects
"Hi, ESP". `GO TO SLEEP` returns the peripherals to standby while microphone
capture and WakeNet continue. The microphone capture task is the only reader
of the I2S channel.

When ToF is active, its reader publishes a locked 64-zone snapshot for the
obstacle detector. The detector classifies zones at or below 500 mm and
reports nearest valid distance, region distances, and obstacle states. Array
columns are grouped as LEFT (0-2), CENTER (3-4), and RIGHT (5-7); physical
left/right orientation still requires confirmation on the assembled robot.
The ACTIVE-mode spatial-analysis component uses that same snapshot to maintain
an 8x8 FREE/OCCUPIED/INVALID grid (500 mm default threshold), counts occupancy
by region, and logs the grid only when its classification changes. It does not
read the sensor directly or create another ranging task.

The INMP441 uses 16 kHz, mono, 32-bit I2S slots containing signed 24-bit
samples. The audio-input component converts the existing signed samples to
PCM16 for the AFE and accumulates samples using the runtime AFE feed chunk
size. The assumed sample alignment has not been independently measured.

The installed ToF module is the SmartElex VL53L5CX 64-Zone module, SKU
TIFSS0392. Only 3V3, GND, SDA, and SCL are currently connected; LPn is unwired.
Its exact PCB revision, LPn exposure, and logic-level compatibility have not
been physically verified. GPIO7 is unassigned in project source, but its
physical availability and use elsewhere on the assembled robot are also
unverified, so firmware does not assign it.

The ST ULD platform layer controls the VL53L5CX only over I2C.
`tof_sensor_stop_ranging()` can put an initialized sensor to sleep during an
orderly standby transition, but the firmware cannot guarantee recovery if the
ESP32 resets while the sensor remains powered and ranging. A verified LPn
connection or sensor power-control connection is required for a guaranteed
hardware safe state after an unexpected MCU-only reset. Confirm the breakout
revision, LPn pinout, and logic levels before adding that control.

I2C0 transfers and probes use the shared bus mutex in addition to the ESP-IDF
master's per-transaction serialization. OLED refreshes are suspended during
the initial VL53L5CX firmware upload and resumed afterward; OLED transfer
errors are reported and retried without aborting the application.

In active mode, standard blinking runs for 15 seconds, followed by speed
blinking for 10 seconds, repeating. A touch starts a three-second blush.
Emotion and shake animations remain handled by the application loop.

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
`model` data partition. `sdkconfig.defaults` selects 16 MB flash, Octal PSRAM, `wn10_hiesp`, and MN7
model assets. WakeNet remains active across standby/active transitions.
