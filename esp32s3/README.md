# ESP32-S3 firmware

This project will contain the R2 main-controller firmware, excluding camera capture.
It will coordinate the robot modules and receive camera data from the ESP32-CAM
through `components/communication/uart_link/`.

Hardware pin assignments and the exact ESP32-S3 board variant are to be confirmed
before implementation.
