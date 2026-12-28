idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES display touch i2c_bus imu audio_input voice_recognition tof
        obstacle_detection spatial_analysis r2_dashboard esp_timer nvs_flash
)
