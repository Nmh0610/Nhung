#include "esp_log.h"
#include "esp_chip_info.h"
#include "protocol_config.h"
#include "app_tests.h"

static const char *TAG = "MAIN";

void app_main(void)
{
    esp_chip_info_t chip;
    esp_chip_info(&chip);

    ESP_LOGI(TAG, "==================================================================");
    ESP_LOGI(TAG, "  ESP32-WROOM-32 Adaptive 2-Wire GPIO Link (Simplified Pure-C)");
    ESP_LOGI(TAG, "  Cores: %d | CPU: %u MHz | Profiles: %u (10 Mbps -> 25 kbps)",
             chip.cores, LINK_CPU_FREQ_MHZ, LINK_NUM_PROFILES);
    ESP_LOGI(TAG, "  Wiring (2 external signal wires only, shared board GND):");
    ESP_LOGI(TAG, "    Wire 0: GPIO %2d (Tx Core %d) <---> GPIO %2d (Rx Core %d)",
             LINK_TX_W0_GPIO, LINK_TX_TASK_CORE, LINK_RX_W0_GPIO, LINK_RX_TASK_CORE);
    ESP_LOGI(TAG, "    Wire 1: GPIO %2d (Tx Core %d) <---> GPIO %2d (Rx Core %d)",
             LINK_TX_W1_GPIO, LINK_TX_TASK_CORE, LINK_RX_W1_GPIO, LINK_RX_TASK_CORE);
    ESP_LOGI(TAG, "==================================================================");

    app_tests_start();
}
