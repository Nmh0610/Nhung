#include "phy_fast_io.h"

#include <string.h>

/* ============================================================================
 * Bang 6 Profile toc do tu 12.3 Mbps xuong 25 kbps (tai CPU 240 MHz)
 *   - P0..P2: 2 bit song song (nhanh, danh cho day ngan va day vua)
 *   - P3    : 2 bit song song + loc da so 3 mau (day dai)
 *   - P4..P5: 1 bit gia vi sai + loc da so 5 mau (day rat dai / sieu dai)
 *   - Moi khung co thoi gian truyen <= 26 ms (rat nho so voi Watchdog 300 ms).
 * ============================================================================ */
const phy_profile_t g_phy_profiles[LINK_NUM_PROFILES] = {
    /* id  name            mod                sym   pre_h  gap   max_pl  raw_bps   def_drv          ack_p */
    {  0, "P0_10M_PAR",   PHY_MOD_2BIT_PAR,    48,   240,  480,   8192, 10000000, GPIO_DRIVE_CAP_2,  2 },
    {  1, "P1_6M_PAR",    PHY_MOD_2BIT_PAR,    80,   240,  480,   8192,  6000000, GPIO_DRIVE_CAP_2,  3 },
    {  2, "P2_3M_PAR",    PHY_MOD_2BIT_PAR,   160,   240,  480,   4096,  3000000, GPIO_DRIVE_CAP_2,  3 },
    {  3, "P3_1M_MAJ3",   PHY_MOD_2BIT_MAJ3,  480,   480,  960,   1024,  1000000, GPIO_DRIVE_CAP_2,  4 },
    {  4, "P4_200K_DIFF", PHY_MOD_DIFF_MAJ5, 1200,  1200, 2400,    256,   200000, GPIO_DRIVE_CAP_1,  5 },
    {  5, "P5_25K_BASE",  PHY_MOD_DIFF_MAJ5, 9600,  4800, 4800,     64,    25000, GPIO_DRIVE_CAP_2,  5 },
};

/* ============================================================================
 * Khoi tao & dieu khien cong 2 day GPIO
 * ============================================================================ */
esp_err_t phy_port_init(phy_port_t *port, gpio_num_t pin_w0, gpio_num_t pin_w1,
                        gpio_drive_cap_t init_drive)
{
    memset(port, 0, sizeof(*port));
    port->pin_w0    = pin_w0;
    port->pin_w1    = pin_w1;
    port->cur_drive = init_drive;
    portMUX_INITIALIZE(&port->mux);

    /* Nhan dien nhanh cac cap chan toi uu tren ESP32-WROOM-32 */
    port->fast_tx_out1 = (pin_w0 == GPIO_NUM_32 && pin_w1 == GPIO_NUM_33);
    port->fast_rx_adj0 = (pin_w0 < 31 && pin_w1 == (gpio_num_t)(pin_w0 + 1));
    port->rx_shift0    = (uint8_t)pin_w0;

    if (pin_w0 < 32) port->mask_bank0 |= (1UL << pin_w0);
    else             port->mask_bank1 |= (1UL << (pin_w0 - 32));

    if (pin_w1 < 32) port->mask_bank0 |= (1UL << pin_w1);
    else             port->mask_bank1 |= (1UL << (pin_w1 - 32));

    /* Tinh san bang mat na bat/tat (LUT) cho 4 trang thai 2-bit: 00, 01, 10, 11 */
    for (uint32_t sym = 0; sym < 4; sym++) {
        uint32_t s0 = 0, c0 = 0, s1 = 0, c1 = 0;
        if (pin_w0 < 32) {
            if (sym & 1U) s0 |= (1UL << pin_w0); else c0 |= (1UL << pin_w0);
        } else {
            if (sym & 1U) s1 |= (1UL << (pin_w0 - 32)); else c1 |= (1UL << (pin_w0 - 32));
        }
        if (pin_w1 < 32) {
            if (sym & 2U) s0 |= (1UL << pin_w1); else c0 |= (1UL << pin_w1);
        } else {
            if (sym & 2U) s1 |= (1UL << (pin_w1 - 32)); else c1 |= (1UL << (pin_w1 - 32));
        }
        port->w1ts0_lut[sym] = s0;
        port->w1tc0_lut[sym] = c0;
        port->w1ts1_lut[sym] = s1;
        port->w1tc1_lut[sym] = c1;
    }

    /* Cau hinh INPUT_OUTPUT + Pull-Down noi de day o muc 00 on dinh khi nghi */
    gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << pin_w0) | (1ULL << pin_w1),
        .mode         = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&cfg);
    if (err != ESP_OK) {
        return err;
    }

    gpio_set_drive_capability(pin_w0, init_drive);
    gpio_set_drive_capability(pin_w1, init_drive);

    /* Luon bat dau o trang thai Hi-Z an toan (khong tranh chap bus) */
    port_disable_output(port);
    return ESP_OK;
}

void phy_port_set_drive(phy_port_t *port, gpio_drive_cap_t drive)
{
    if (port->cur_drive != drive) {
        gpio_set_drive_capability(port->pin_w0, drive);
        gpio_set_drive_capability(port->pin_w1, drive);
        port->cur_drive = drive;
    }
}

void phy_port_release_bus(phy_port_t *port)
{
    port_disable_output(port);
}

/* ============================================================================
 * Phat mang byte toc do cao: 2 bit/symbol (4 lan phat = 1 byte, 100% C thuan)
 * ============================================================================ */
uint32_t IRAM_ATTR __attribute__((optimize("O3")))
phy_tx_emit_bytes_2bit(const phy_port_t *p, const uint8_t *buf, uint16_t len,
                       uint32_t sym_cycles, uint32_t next_t)
{
    if (p->fast_tx_out1) {
        volatile uint32_t *reg_out1 = (volatile uint32_t *)GPIO_OUT1_REG;
        for (uint16_t i = 0; i < len; i++) {
            uint32_t b = buf[i];

            wait_until_cycle(next_t);
            *reg_out1 = b & 3U;
            next_t += sym_cycles;

            wait_until_cycle(next_t);
            *reg_out1 = (b >> 2) & 3U;
            next_t += sym_cycles;

            wait_until_cycle(next_t);
            *reg_out1 = (b >> 4) & 3U;
            next_t += sym_cycles;

            wait_until_cycle(next_t);
            *reg_out1 = (b >> 6) & 3U;
            next_t += sym_cycles;
        }
    } else {
        for (uint16_t i = 0; i < len; i++) {
            uint32_t b = buf[i];

            wait_until_cycle(next_t);
            port_write_2bit(p, b & 3U);
            next_t += sym_cycles;

            wait_until_cycle(next_t);
            port_write_2bit(p, (b >> 2) & 3U);
            next_t += sym_cycles;

            wait_until_cycle(next_t);
            port_write_2bit(p, (b >> 4) & 3U);
            next_t += sym_cycles;

            wait_until_cycle(next_t);
            port_write_2bit(p, (b >> 6) & 3U);
            next_t += sym_cycles;
        }
    }
    return next_t;
}

/* ============================================================================
 * Thu mang byte toc do cao: 2 bit/symbol (4 lan doc = 1 byte, 100% C thuan)
 * ============================================================================ */
uint32_t IRAM_ATTR __attribute__((optimize("O3")))
phy_rx_recv_bytes_2bit_par(const phy_port_t *p, uint8_t *dst, uint16_t len,
                           uint32_t sym_cycles, uint32_t next_t)
{
    if (p->fast_rx_adj0) {
        volatile uint32_t *reg_in = (volatile uint32_t *)GPIO_IN_REG;
        const uint8_t sh = p->rx_shift0;
        for (uint16_t i = 0; i < len; i++) {
            wait_until_cycle(next_t);
            uint32_t b = (*reg_in >> sh) & 3U;
            next_t += sym_cycles;

            wait_until_cycle(next_t);
            b |= ((*reg_in >> sh) & 3U) << 2;
            next_t += sym_cycles;

            wait_until_cycle(next_t);
            b |= ((*reg_in >> sh) & 3U) << 4;
            next_t += sym_cycles;

            wait_until_cycle(next_t);
            b |= ((*reg_in >> sh) & 3U) << 6;
            dst[i] = (uint8_t)b;
            next_t += sym_cycles;
        }
    } else if (p->fast_tx_out1) {
        volatile uint32_t *reg_in1 = (volatile uint32_t *)GPIO_IN1_REG;
        for (uint16_t i = 0; i < len; i++) {
            wait_until_cycle(next_t);
            uint32_t b = (*reg_in1) & 3U;
            next_t += sym_cycles;

            wait_until_cycle(next_t);
            b |= ((*reg_in1) & 3U) << 2;
            next_t += sym_cycles;

            wait_until_cycle(next_t);
            b |= ((*reg_in1) & 3U) << 4;
            next_t += sym_cycles;

            wait_until_cycle(next_t);
            b |= ((*reg_in1) & 3U) << 6;
            dst[i] = (uint8_t)b;
            next_t += sym_cycles;
        }
    } else {
        for (uint16_t i = 0; i < len; i++) {
            wait_until_cycle(next_t);
            uint32_t b = port_read_2bit(p);
            next_t += sym_cycles;

            wait_until_cycle(next_t);
            b |= port_read_2bit(p) << 2;
            next_t += sym_cycles;

            wait_until_cycle(next_t);
            b |= port_read_2bit(p) << 4;
            next_t += sym_cycles;

            wait_until_cycle(next_t);
            b |= port_read_2bit(p) << 6;
            dst[i] = (uint8_t)b;
            next_t += sym_cycles;
        }
    }
    return next_t;
}
