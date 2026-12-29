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
- Wi-Fi STA dashboard with WebSocket status, occupancy, and IMU telemetry.
- Voice-controlled motion monitoring mode.
- WakeNet model `wn10_hiesp`, which recognizes the temporary phrase
  "Hi, ESP". Detection events are logged by the AFE task and handled in the
  application loop.

The final wake phrase "Hey R2" is not in the current built-in model and has
not been replaced or implemented. The existing MultiNet vocabulary remains
available only in active mode. Obstacle detection and spatial analysis run in
Motion Mode and do not control motors. Sensor measurements are sent to the web
dashboard, not printed as routine terminal readings. Audio output and camera
communication are not integrated into this application.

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
(left powered off), then starts microphone capture, WakeNet, and the Wi-Fi
dashboard. Touch, BMI323, VL53L5CX, spatial analysis, and MultiNet resources
are inactive in standby. WakeNet detection of "Hi, ESP" powers the OLED,
initializes touch, and prepares/enables MultiNet; BMI323 and ToF remain
uninitialized in normal ACTIVE mode. The microphone capture task is the only
reader of the I2S channel.

When ToF is active, its reader publishes a locked 64-zone snapshot for the
obstacle detector. The detector classifies zones at or below 500 mm and
maintains nearest valid distance, region distances, and obstacle states. Array
columns are grouped as LEFT (0-2), CENTER (3-4), and RIGHT (5-7); physical
left/right orientation still requires confirmation on the assembled robot.
The ACTIVE-mode spatial-analysis component uses that same snapshot to maintain
an 8x8 FREE/OCCUPIED/INVALID grid (500 mm default threshold), counts occupancy
by region, and does not print sensor readings or the occupancy grid to the
terminal. It does not read the sensor directly or create another ranging task.
IMU and ToF telemetry remain available through the web dashboard.

The Wi-Fi dashboard connects to a configured mobile hotspot in STA mode and
remains available in standby. To configure it, run `idf.py menuconfig`, open
**R2 Wi-Fi dashboard**, and enter the hotspot SSID and password. These values
are stored in the local `sdkconfig`; do not commit that file or place hotspot
credentials in source. If the SSID is empty or the hotspot is unavailable, the
local robot behavior continues without the dashboard. On successful DHCP, the
serial log prints the dashboard URL; open that `http://<IP>/` address from the
laptop connected to the same hotspot.

The added MultiNet commands are ID 13 `MOTION MODE ON` and ID 14
`MOTION MODE OFF`; IDs 1–12, including ID 12 `ENJOY`, remain unchanged. Only
`MOTION MODE ON` initializes the BMI323, uploads/configures the VL53L5CX
firmware, starts 5 Hz ranging, and initializes spatial analysis. The OLED,
touch, microphone, WakeNet, MultiNet, and Wi-Fi stay enabled. The dashboard
receives IMU updates at about 10 Hz and each new ToF frame at the sensor's
5 Hz rate. `MOTION MODE OFF` safely stops and deinitializes the ToF and BMI323,
deinitializes spatial analysis, clears dashboard sensor readings, and returns
to normal ACTIVE mode without disabling touch, the OLED, or MultiNet. `GO TO
SLEEP` works from normal ACTIVE or motion mode, stops any motion sensors,
releases MultiNet resources, disables touch, runs the existing four-second
sleep animation, and returns to standby while microphone capture, WakeNet, and
Wi-Fi remain operational.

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
