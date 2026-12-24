#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "protocol_config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    PHY_OK           = 0,
    PHY_ERR_TIMEOUT  = -1,
    PHY_ERR_PREAMBLE = -2,
    PHY_ERR_HDR_CRC  = -3,
} phy_status_t;

/* Cau truc cong GPIO doc lap cho tung nhan CPU (KHONG chia se giua Core 0 & Core 1) */
typedef struct {
    gpio_num_t       pin_w0;
    gpio_num_t       pin_w1;
    bool             fast_tx_out1;    /* True neu pin_w0==32 va pin_w1==33 */
    bool             fast_rx_adj0;    /* True neu pin_w0<31 va pin_w1==pin_w0+1 */
    uint8_t          rx_shift0;
    uint32_t         mask_bank0;
    uint32_t         mask_bank1;
    uint32_t         w1ts0_lut[4];
    uint32_t         w1tc0_lut[4];
    uint32_t         w1ts1_lut[4];
    uint32_t         w1tc1_lut[4];
    gpio_drive_cap_t cur_drive;
    uint8_t          sample_phase_pct; /* Pha lay mau toi uu (%) trong chu ky symbol (mac dinh 50) */
    portMUX_TYPE     mux;              /* Khoa ngat cuc bo khi phat/thu khung */
} phy_port_t;

/* Ham callback kiem tra Header 10 byte ngay trong khoang hdr_gap */
typedef bool (*phy_hdr_validator_fn)(const uint8_t *hdr_bytes,
                                     uint16_t *out_payload_len,
                                     uint16_t max_payload_len);

/* Khoi tao & dieu khien cong 2 day (dinh nghia trong phy_fast_io.c) */
esp_err_t phy_port_init(phy_port_t *port, gpio_num_t pin_w0, gpio_num_t pin_w1,
                        gpio_drive_cap_t init_drive);
void phy_port_set_drive(phy_port_t *port, gpio_drive_cap_t drive);
void phy_port_release_bus(phy_port_t *port);

/* Uoc tinh thoi gian truyen 1 khung tren day (micro-giay) */
uint32_t phy_calc_frame_time_us(const phy_profile_t *prof, uint16_t payload_len);

/* Phat 1 khung hoan chinh: Preamble + SFD + Header(10B) + [HdrGap + Payload + CRC32] + Postamble */
void phy_send_frame(phy_port_t *port,
                    const phy_profile_t *prof,
                    const uint8_t *hdr10,
                    const uint8_t *payload_and_crc,
                    uint16_t payload_and_crc_len);

/* Thu 1 khung hoan chinh (luon lay mau tai tam 50% cua moi symbol) */
phy_status_t phy_recv_frame(phy_port_t *port,
                            const phy_profile_t *prof,
                            uint32_t timeout_us,
                            uint8_t *out_hdr10,
                            uint8_t *out_payload_and_crc,
                            uint16_t max_payload_len,
                            phy_hdr_validator_fn validator,
                            uint16_t *out_payload_len);

#ifdef __cplusplus
}
#endif
