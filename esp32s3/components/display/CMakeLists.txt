idf_component_register(
    SRCS "display.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_i2c esp_hw_support i2c_bus
)
