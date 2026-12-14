idf_component_register(
    SRCS
        "main.cpp"
        "esp32_serial_transport.c"

    INCLUDE_DIRS
        "."

    REQUIRES
        esp_driver_uart
        esp_driver_gpio
        esp_driver_ledc
        esp_timer
        esp_wifi
)
