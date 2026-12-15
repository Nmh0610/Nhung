# Support both ESP-IDF v5.x (esp_driver_gpio split in v5.2+) and v6.x cleanly
set(LINK_PRIV_REQS esp_driver_gpio esp_timer esp_hw_support esp_rom esp_system freertos)

idf_component_register(
    SRCS
        "main.c"
        "phy_fast_io.c"
        "phy_layer.c"
        "framing.c"
        "link_layer.c"
        "app_tests.c"
    INCLUDE_DIRS
        "."
    PRIV_REQUIRES
        ${LINK_PRIV_REQS}
)
