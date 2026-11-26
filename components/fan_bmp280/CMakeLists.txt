idf_component_register(
    SRCS "fan_bmp280.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_i2c esp_driver_mcpwm freertos esp_common log
    PRIV_REQUIRES esp_driver_gpio
)
