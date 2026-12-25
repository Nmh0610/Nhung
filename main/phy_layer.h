#pragma once

#include "protocol_config.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    gpio_num_t       pin_w0;
    gpio_num_t       pin_w1;
    bool             is_tx_pins;   /* true: GPIO 32/33 (Bank 1), false: GPIO 25/26 (Bank 0) */
    gpio_drive_cap_t cur_drive;
    portMUX_TYPE     mux;
} phy_port_t;

typedef enum {
    PHY_OK          = 0,
    PHY_ERR_TIMEOUT = -1,
    PHY_ERR_PREAMBLE= -2,
    PHY_ERR_HDR_CRC = -3,
} phy_status_t;

typedef bool (*phy_hdr_validator_fn)(const uint8_t *hdr10,
                                     uint16_t *out_payload_len,
                                     uint16_t max_payload_len);

esp_err_t phy_port_init(phy_port_t *port, gpio_num_t pin_w0, gpio_num_t pin_w1,
                        gpio_drive_cap_t init_drive);
void      phy_port_set_drive(phy_port_t *port, gpio_drive_cap_t drive);
void      phy_port_release_bus(phy_port_t *port);
uint32_t  phy_calc_frame_time_us(const phy_profile_t *prof, uint16_t payload_len);

void phy_send_frame(phy_port_t *port, const phy_profile_t *prof,
                    const uint8_t *hdr10, const uint8_t *payload_and_crc,
                    uint16_t payload_and_crc_len);

phy_status_t phy_recv_frame(phy_port_t *port, const phy_profile_t *prof,
                            uint32_t timeout_us, uint8_t *out_hdr10,
                            uint8_t *out_payload_and_crc, uint16_t max_payload_len,
                            phy_hdr_validator_fn validator, uint16_t *out_payload_len);

#ifdef __cplusplus
}
#endif
