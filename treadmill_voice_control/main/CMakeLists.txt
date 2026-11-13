
idf_component_register(
    SRCS "voice.recognition.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_i2s esp_driver_gpio partition_table esp-sr
)
