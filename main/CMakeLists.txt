idf_component_register(
    SRCS "main.c" "phy.c" "frame.c" "tx_task.c" "rx_task.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_gpio esp_timer esp_hw_support esp_rom esp_system freertos
)
