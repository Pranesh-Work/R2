# R2 - Mini AI Pet Robot

R2 is an offline-first mini pet robot built as two ESP-IDF firmware projects:

- `esp32s3/` is the main controller for the display, touch input, audio, sensors, motors, local behavior, and memory.
- `esp32cam/` handles the OV2640 camera and transfers camera data to the ESP32-S3 over UART.

The two boards are separate controllers with separate firmware builds. No cloud services or internet connection are part of the planned runtime architecture.

## Project layout

```text
R2/
├── esp32s3/
│   ├── main/app/                  # Application startup and task coordination
│   ├── components/
│   │   ├── display/               # SH1106 display and expressions
│   │   ├── touch/                 # TTP223 input
│   │   ├── audio_input/           # INMP441 input and audio processing
│   │   ├── audio_output/          # MAX98357A and speaker output
│   │   ├── sensors/               # VL53L5CX and BMI323
│   │   ├── motors/                # Motor control
│   │   ├── local_ai/              # Offline command and response logic
│   │   ├── memory/                # Local memory
│   │   └── communication/uart_link/ # UART receiver/link for the camera board
│   └── test/
├── esp32cam/
│   ├── main/app/                  # Camera-board application startup
│   ├── components/
│   │   ├── camera/                # OV2640 capture and camera handling
│   │   └── communication/uart_link/ # UART sender/link to the ESP32-S3
│   └── test/
└── docs/
    ├── architecture/
    └── hardware/
```

Component folders are reserved for later implementation. Hardware pins, UART settings, data framing, and exact board variants must be confirmed before configuring or implementing hardware interfaces.

## Development environment

- Ubuntu Linux
- Visual Studio Code
- ESP-IDF v5.5.4
- C

Each board will be built independently from its project directory once its ESP-IDF project files are added. No firmware source or hardware configuration has been added yet.

## Python requirements

The firmware is written in C and built with ESP-IDF. There are currently no Python project dependencies; `requirements.txt` is intentionally empty apart from an explanatory comment.
