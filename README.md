# R2 - Mini AI Pet Robot

R2 is an offline-first robot project with separate ESP32-S3 and ESP32-CAM
firmware projects. The ESP32-S3 currently runs the display, touch, IMU,
microphone, and built-in offline WakeNet detection. The ESP32-CAM directory is
still a scaffold; camera capture and board-to-board communication are not
implemented.

## Current firmware status

**ESP32-S3**

- SH1106 OLED expressions and blink animations over the shared I2C bus.
- TTP223 touch interaction and BMI323 shake detection.
- INMP441 audio capture through one I2S reader task.
- ESP-SR 2.6.2 AFE with the built-in `wn10_hiesp` WakeNet model ("Hi, ESP").
- Wake events are passed from the AFE fetch task to the application loop.
- MultiNet is packaged but not initialized or used. The final "Hey R2" wake
  phrase requires a custom model and is not implemented.

Periodic microphone, AFE, and IMU value telemetry is disabled. Startup,
failure, interaction, and wake-event logs remain enabled.

**Not yet integrated into the running application:** ToF, audio output, motor
control, MultiNet commands, custom wake-word recognition, and camera data
transfer.

## Repository layout

```text
R2/
├── README.md
├── requirements.txt              # No Python dependencies
├── docs/
│   ├── architecture/system-overview.md
│   └── hardware/esp32s3-connections.md
├── esp32s3/
│   ├── main/main.c               # Application loop and microphone reader task
│   ├── components/
│   │   ├── audio_input/          # INMP441 I2S capture
│   │   ├── voice_recognition/    # ESP-SR AFE and WakeNet event queue
│   │   ├── display/              # SH1106 OLED
│   │   ├── i2c_bus/              # Shared I2C bus
│   │   ├── touch/                # TTP223 input
│   │   └── sensors/              # BMI323 IMU and ToF component
│   ├── partitions.csv
│   └── main/idf_component.yml    # Pinned ESP-SR dependency
└── esp32cam/                     # Camera firmware scaffold
```

## Hardware and development environment

The current main controller is an ESP32-S3 DevKitC-1 N16R8 with 16 MB flash
and 8 MB Octal PSRAM. The active firmware is built with ESP-IDF v5.5.4.
ESP-SR is pinned to 2.6.2 through the ESP-IDF Component Manager.

The main controller uses GPIO 8/9 for shared I2C, GPIO 10 for touch, and
GPIO 4/5/6 for the INMP441 BCLK/WS/data signals. See the
[ESP32-S3 firmware guide](./esp32s3/README.md) for wiring and behavior details.

Additional documentation:

- [System architecture](./docs/architecture/system-overview.md)
- [ESP32-S3 hardware connections](./docs/hardware/esp32s3-connections.md)

## Build the ESP32-S3 firmware

Activate the ESP-IDF v5.5.4 environment, then build from the project directory:

```bash
cd esp32s3
idf.py set-target esp32s3
idf.py build
```

To flash and monitor a connected board, use the appropriate serial port, for
example:

```bash
idf.py -p /dev/ttyACM0 flash monitor
```

The model image is included in the ESP-IDF flash operation and uses the
partition labelled `model`. The partition table reserves 4 MiB for the
application and 6 MiB for ESP-SR models.

## Python requirements

The firmware is written in C and built with ESP-IDF. This repository has no
Python package requirements; ESP-IDF component dependencies are managed by the
component manifest and lockfile in `esp32s3/`.
