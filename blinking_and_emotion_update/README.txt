R2 SHAKE / DIZZY ANIMATION UPDATE

This ZIP contains only the three files that need updating. Extract/copy them into:
  /home/pranesh/Projects/R2/esp32s3

Files:
  main/main.c
  components/display/display.c
  components/display/include/display.h

Do not replace imu.c, imu.h, i2c_bus.c, or any CMakeLists.txt.

Shake detection settings are near the top of main/main.c:
  SHAKE_ACCEL_DELTA_THRESHOLD_G = 0.35f
  SHAKE_GYRO_THRESHOLD_DPS = 120.0f
  SHAKE_REQUIRED_HITS = 2

Lower the acceleration/gyro thresholds to make R2 more sensitive. Raise them to make it less sensitive. Start with the supplied values.

Build and flash from a system terminal:
  cd /home/pranesh/Projects/R2/esp32s3
  . ~/esp/esp-idf/export.sh
  idf.py build
  idf.py -p /dev/ttyACM0 flash monitor

Expected logs after a shake:
  r2_display: Dizzy animation started
  r2_main: Shake detected: playing dizzy animation
  r2_main: Dizzy reaction finished; returning to normal
