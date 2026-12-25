idf_component_register(
    SRCS "main.c" "link.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_gpio esp_timer esp_hw_support esp_rom esp_system freertos
)
