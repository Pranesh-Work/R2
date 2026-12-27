cmake_minimum_required(VERSION 3.16)

set(EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_LIST_DIR}/components/sensors/imu"
    "${CMAKE_CURRENT_LIST_DIR}/components/sensors/tof"
    "${CMAKE_CURRENT_LIST_DIR}/components/sensors/tof/obstacle_detection"
)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

project(r2_esp32s3)
