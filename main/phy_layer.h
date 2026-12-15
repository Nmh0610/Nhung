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
    PHY_OK              = 0,
    PHY_ERR_TIMEOUT     = -1,
    PHY_ERR_PREAMBLE    = -2,
    PHY_ERR_HDR_SYNC    = -3,
    PHY_ERR_HDR_CRC     = -4,
    PHY_ERR_LEN_RANGE   = -5,
} phy_status_t;

/* Per-core independent GPIO port handle (NEVER shared between Tx Task and Rx Task) */
typedef struct {
    gpio_num_t       pin_w0;
    gpio_num_t       pin_w1;
    bool             fast_tx_out1;    /* True when pin_w0==32 && pin_w1==33 (GPIO_OUT1 direct) */
    bool             fast_rx_adj0;    /* True when pin_w0<31 && pin_w1==pin_w0+1 (single shift) */
    uint8_t          rx_shift0;       /* Shift for fast_rx_adj0 */
    uint32_t         mask_bank0;      /* Bitmask in GPIO 0..31 */
    uint32_t         mask_bank1;      /* Bitmask in GPIO 32..39 */
    uint32_t         w1ts0_lut[4];    /* Precomputed set mask (bank 0) for 2-bit symbols 0..3 */
    uint32_t         w1tc0_lut[4];    /* Precomputed clear mask (bank 0) for 2-bit symbols 0..3 */
    uint32_t         w1ts1_lut[4];    /* Precomputed set mask (bank 1) for 2-bit symbols 0..3 */
    uint32_t         w1tc1_lut[4];    /* Precomputed clear mask (bank 1) for 2-bit symbols 0..3 */
    gpio_drive_cap_t cur_drive;
    portMUX_TYPE     mux;             /* Local-core critical section spinlock */
} phy_port_t;

/* Callback used by PHY RX during hdr_gap to validate 10-byte header on the fly */
typedef bool (*phy_hdr_validator_fn)(const uint8_t *hdr_bytes,
                                     uint16_t *out_payload_len,
                                     uint16_t max_payload_len);

/* Measure exact hardware APB GPIO_IN_REG back-to-back read latency (CPU cycles x 10) */
uint32_t phy_measure_apb_read_cycles_x10(void);

/* Initialize a 2-wire PHY port (starts safely in Hi-Z Input with internal Pull-Down) */
esp_err_t phy_port_init(phy_port_t *port, gpio_num_t pin_w0, gpio_num_t pin_w1,
                        gpio_drive_cap_t init_drive);

/* Dynamically adjust GPIO output drive strength (5mA / 10mA / 20mA / 40mA) */
void phy_port_set_drive(phy_port_t *port, gpio_drive_cap_t drive);

/* Ensure port is in safe Hi-Z input mode */
void phy_port_release_bus(phy_port_t *port);

/* Estimate wire duration of a frame in microseconds */
uint32_t phy_calc_frame_time_us(const phy_profile_t *prof, uint16_t payload_len);

/* Estimate wire duration of a raw probe sub-burst in microseconds */
uint32_t phy_calc_raw_burst_time_us(const phy_profile_t *prof, uint16_t num_bytes);

/* Transmit a framed packet: Preamble + SFD + Header(10B) + [HdrGap + Payload + CRC32(4B)] + Postamble */
void phy_send_frame(phy_port_t *port,
                    const phy_profile_t *prof,
                    const uint8_t *hdr10,
                    const uint8_t *payload_and_crc,
                    uint16_t payload_and_crc_len);

/* Receive a framed packet using on-the-fly header validation during hdr_gap */
phy_status_t phy_recv_frame(phy_port_t *port,
                            const phy_profile_t *prof,
                            uint8_t phase_pct,
                            uint32_t timeout_us,
                            uint8_t *out_hdr10,
                            uint8_t *out_payload_and_crc,
                            uint16_t max_payload_len,
                            phy_hdr_validator_fn validator,
                            uint16_t *out_payload_len,
                            uint32_t *out_diff_ambig);

/* Raw burst TX/RX used for 5-point Eye-Margin Channel Probing */
void phy_send_raw_burst(phy_port_t *port,
                        const phy_profile_t *prof,
                        const uint8_t *data,
                        uint16_t len);

phy_status_t phy_recv_raw_burst(phy_port_t *port,
                                const phy_profile_t *prof,
                                uint8_t phase_pct,
                                uint32_t timeout_us,
                                uint8_t *out_data,
                                uint16_t len,
                                uint32_t *out_diff_ambig);

#ifdef __cplusplus
}
#endif
