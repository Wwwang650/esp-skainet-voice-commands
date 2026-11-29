
idf_component_register(
    SRCS "voice.recognition_pca9685_buzzer.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_i2s esp_driver_gpio partition_table esp_timer esp_driver_uart esp_driver_ledc esp_driver_i2c esp-sr
)
