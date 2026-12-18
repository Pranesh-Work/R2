# ESP32-S3 hardware connections

## Main controller

The active firmware targets an ESP32-S3 DevKitC-1 N16R8:

| Resource | Configuration |
| --- | --- |
| Flash | 16 MB |
| PSRAM | 8 MB Octal, configured for 80 MHz |
| ESP-IDF | v5.5.4 |
| ESP-SR | 2.6.2 |

Use a common ground between the controller and attached modules. Confirm each
module's supply-voltage requirements before connecting power. The signal
assignments below describe the current firmware; they do not imply that every
planned module is integrated.

## Active signal assignments

| Device | Signal | ESP32-S3 connection | Firmware configuration |
| --- | --- | --- | --- |
| Shared I2C bus | SDA | GPIO 8 | I2C0 master |
| Shared I2C bus | SCL | GPIO 9 | I2C0 master |
| SH1106 OLED | SDA/SCL | Shared I2C bus | 7-bit address `0x3C`, 100 kHz |
| BMI323 IMU | SDA/SCL | Shared I2C bus | 7-bit address `0x68`, 100 kHz |
| TTP223 touch | SIG/OUT | GPIO 10 | Active high |
| INMP441 microphone | SCK/BCLK | GPIO 4 | I2S0 |
| INMP441 microphone | WS/LRCLK | GPIO 5 | 16 kHz |
| INMP441 microphone | SD/DOUT | GPIO 6 | Left mono slot |
| INMP441 microphone | L/R | GND | Selects left channel |

The I2C bus is initialized before the display and BMI323. The bus enables
ESP-IDF internal pull-ups as a weak fallback; suitable external pull-ups are
preferred. Check that the pull-up voltage is safe for every device on the bus.

The TTP223 is read through GPIO 10 and does not use I2C. Its module should be
powered and wired according to its specifications.

## INMP441 capture format

| Parameter | Value |
| --- | --- |
| Controller role | ESP32-S3 I2S master receiver |
| I2S standard | Philips |
| Sample rate | 16,000 samples/second |
| Slot width | 32 bits |
| Payload | Signed 24-bit PCM |
| Channel | Left mono |
| Reader | One `audio_input_task` calls `audio_input_read()` |

The current decoder shifts each received slot right by eight bits, then
sign-extends the 24-bit value. `voice_recognition` divides the signed sample
by 256 to provide PCM16 to the AFE. WakeNet detection has been observed on the
connected microphone, but the slot alignment has not been independently
measured. Treat audio-level conversion as uncalibrated.

## Flash partitions

| Partition | Type | Size | Purpose |
| --- | --- | ---: | --- |
| `factory` | App | 4 MiB | ESP32-S3 firmware |
| `model` | Data | 6 MiB | ESP-SR model package |

The model partition label must remain `model` for the current model-loading
code. The selected model image includes `wn10_hiesp`; MN7 assets are packaged
but not used by the running application.

## Planned hardware without active assignments

The current application does not configure final connections for the ToF
sensor, motors, audio-output hardware, or ESP32-CAM. Do not infer their GPIO,
bus, address, or power assignments from the active connections above.
