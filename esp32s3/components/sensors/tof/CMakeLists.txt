idf_component_register(
    SRCS
        "tof_sensor.c"
        "driver/src/vl53l5cx_api.c"
    INCLUDE_DIRS
        "include"
        "driver/inc"
    REQUIRES
        esp_driver_i2c
        freertos
        heap
        i2c_bus
        log
)

target_compile_definitions(${COMPONENT_LIB} PRIVATE
    VL53L5CX_DISABLE_AMBIENT_PER_SPAD
    VL53L5CX_DISABLE_NB_SPADS_ENABLED
    VL53L5CX_DISABLE_SIGNAL_PER_SPAD
    VL53L5CX_DISABLE_RANGE_SIGMA_MM
    VL53L5CX_DISABLE_REFLECTANCE_PERCENT
    VL53L5CX_DISABLE_MOTION_INDICATOR
)
