#include "phy_fast_io.h"

#include <string.h>

/* ============================================================================
 * Bang 8 Profile toc do tu 14.55 Mbps xuong 25 kbps (tai CPU 240 MHz)
 *   - Cac bac nhanh dung boi so cua 3 chu ky CPU (= dung chu ky bus APB 80 MHz)
 *     de triet tieu sai so luong tu giua CPU va APB; pre_h = 243 chong aliasing.
 *   - P0..P4: 2 bit song song (day rat ngan, day ngan va day vua)
 *   - P5    : 2 bit song song + loc da so 3 mau (day dai)
 *   - P6..P7: 1 bit gia vi sai + loc da so 5 mau (day rat dai / sieu dai)
 *   - Moi khung co thoi gian truyen <= 21 ms (rat nho so voi Watchdog 300 ms).
 * ============================================================================ */
const phy_profile_t g_phy_profiles[LINK_NUM_PROFILES] = {
    /* id  name            mod                sym   pre_h  gap   max_pl   raw_bps   def_drv          ack_p */
    {  0, "P0_15M_PAR",   PHY_MOD_2BIT_PAR,    33,   243,  360,  16384,  14545455, GPIO_DRIVE_CAP_2,  3 },
    {  1, "P1_13M_PAR",   PHY_MOD_2BIT_PAR,    36,   243,  360,  16384,  13333333, GPIO_DRIVE_CAP_2,  3 },
    {  2, "P2_10M_PAR",   PHY_MOD_2BIT_PAR,    48,   243,  360,  16384,  10000000, GPIO_DRIVE_CAP_2,  4 },
    {  3, "P3_6M_PAR",    PHY_MOD_2BIT_PAR,    81,   243,  360,   8192,   5925926, GPIO_DRIVE_CAP_2,  4 },
    {  4, "P4_3M_PAR",    PHY_MOD_2BIT_PAR,   162,   243,  360,   4096,   2962963, GPIO_DRIVE_CAP_2,  5 },
    {  5, "P5_1M_MAJ3",   PHY_MOD_2BIT_MAJ3,  480,   480,  960,   1024,   1000000, GPIO_DRIVE_CAP_2,  6 },
    {  6, "P6_200K_DIFF", PHY_MOD_DIFF_MAJ5, 1200,  1200, 2400,    256,    200000, GPIO_DRIVE_CAP_1,  7 },
    {  7, "P7_25K_BASE",  PHY_MOD_DIFF_MAJ5, 9600,  4800, 4800,     64,     25000, GPIO_DRIVE_CAP_2,  7 },
};

/* ============================================================================
 * Khoi tao & dieu khien cong 2 day GPIO
 * ============================================================================ */
esp_err_t phy_port_init(phy_port_t *port, gpio_num_t pin_w0, gpio_num_t pin_w1,
                        gpio_drive_cap_t init_drive)
{
    memset(port, 0, sizeof(*port));
    port->pin_w0           = pin_w0;
    port->pin_w1           = pin_w1;
    port->cur_drive        = init_drive;
    port->sample_phase_pct = 50U;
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
 * Phat mang byte toc do cao: 2 bit/symbol (4 lan phat = 1 byte)
 * ============================================================================ */
uint32_t IRAM_ATTR __attribute__((optimize("O3")))
phy_tx_emit_bytes_2bit(const phy_port_t *p, const uint8_t *buf, uint16_t len,
                       uint32_t sym_cycles, uint32_t next_t)
{
    if (len == 0U) {
        return next_t;
    }

    if (p->fast_tx_out1) {
        const uint32_t reg_out1 = GPIO_OUT1_REG;
        uint32_t b  = buf[0];
        uint32_t s0 = b & 3U;
        for (uint16_t i = 0; i < len; i++) {
            wait_until_cycle(next_t);
            fast_write_reg(reg_out1, s0);
            next_t += sym_cycles;
            uint32_t s1 = (b >> 2) & 3U;

            wait_until_cycle(next_t);
            fast_write_reg(reg_out1, s1);
            next_t += sym_cycles;
            uint32_t s2 = (b >> 4) & 3U;

            wait_until_cycle(next_t);
            fast_write_reg(reg_out1, s2);
            next_t += sym_cycles;
            uint32_t s3 = (b >> 6) & 3U;
            if ((uint32_t)(i + 1U) < (uint32_t)len) {
                b = buf[i + 1U];
            }

            wait_until_cycle(next_t);
            fast_write_reg(reg_out1, s3);
            next_t += sym_cycles;
            s0 = b & 3U;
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
 * Thu mang byte toc do cao: 2 bit/symbol (can bang tai deu giua 4 symbol)
 * ============================================================================ */
uint32_t IRAM_ATTR __attribute__((optimize("O3")))
phy_rx_recv_bytes_2bit_par(const phy_port_t *p, uint8_t *dst, uint16_t len,
                           uint32_t sym_cycles, uint32_t next_t)
{
    if (len == 0U) {
        return next_t;
    }

#if (CONFIG_LINK_RX_GPIO_W0 < 31) && (CONFIG_LINK_RX_GPIO_W1 == (CONFIG_LINK_RX_GPIO_W0 + 1))
    if (p->fast_rx_adj0 && p->rx_shift0 == (uint8_t)CONFIG_LINK_RX_GPIO_W0) {
        const uint32_t reg_in = GPIO_IN_REG;
        uint8_t       *ptr    = dst;
        uint8_t       *end    = dst + len - 1U;
        uint32_t       t, v, b, r3;

        /* Vong lap thu 2 bit can bang chu ky: doi s8i sang Sym 1, addi sang Sym 2
         * de moi symbol khong vuot qua ~18-20 chu ky CPU (ho tro toi 17.78 Mbps) */
        __asm__ __volatile__(
            "10:\n"
            "  rsr.ccount %[t]\n"
            "  sub        %[t], %[t], %[nt]\n"
            "  bltz       %[t], 10b\n"
            "  l32i       %[v], %[reg], 0\n"
            "  add        %[nt], %[nt], %[sym]\n"
            "  extui      %[b], %[v], %[sh], 2\n"

            "11:\n"
            "  rsr.ccount %[t]\n"
            "  sub        %[t], %[t], %[nt]\n"
            "  bltz       %[t], 11b\n"
            "  l32i       %[v], %[reg], 0\n"
            "  add        %[nt], %[nt], %[sym]\n"
            "  extui      %[v], %[v], %[sh], 2\n"
            "  slli       %[v], %[v], 2\n"
            "  or         %[b], %[b], %[v]\n"

            "12:\n"
            "  rsr.ccount %[t]\n"
            "  sub        %[t], %[t], %[nt]\n"
            "  bltz       %[t], 12b\n"
            "  l32i       %[v], %[reg], 0\n"
            "  add        %[nt], %[nt], %[sym]\n"
            "  extui      %[v], %[v], %[sh], 2\n"
            "  slli       %[v], %[v], 4\n"
            "  or         %[b], %[b], %[v]\n"

            "13:\n"
            "  rsr.ccount %[t]\n"
            "  sub        %[t], %[t], %[nt]\n"
            "  bltz       %[t], 13b\n"
            "  l32i       %[r3], %[reg], 0\n"
            "  add        %[nt], %[nt], %[sym]\n"
            "  beq        %[ptr], %[end], 9f\n"

            "1:\n"
            "  rsr.ccount %[t]\n"
            "  sub        %[t], %[t], %[nt]\n"
            "  bltz       %[t], 1b\n"
            "  l32i       %[v], %[reg], 0\n"
            "  add        %[nt], %[nt], %[sym]\n"
            "  extui      %[r3], %[r3], %[sh], 2\n"
            "  slli       %[r3], %[r3], 6\n"
            "  or         %[r3], %[b], %[r3]\n"
            "  extui      %[b], %[v], %[sh], 2\n"

            "2:\n"
            "  rsr.ccount %[t]\n"
            "  sub        %[t], %[t], %[nt]\n"
            "  bltz       %[t], 2b\n"
            "  l32i       %[v], %[reg], 0\n"
            "  add        %[nt], %[nt], %[sym]\n"
            "  s8i        %[r3], %[ptr], 0\n"
            "  extui      %[v], %[v], %[sh], 2\n"
            "  slli       %[v], %[v], 2\n"
            "  or         %[b], %[b], %[v]\n"

            "3:\n"
            "  rsr.ccount %[t]\n"
            "  sub        %[t], %[t], %[nt]\n"
            "  bltz       %[t], 3b\n"
            "  l32i       %[v], %[reg], 0\n"
            "  add        %[nt], %[nt], %[sym]\n"
            "  addi       %[ptr], %[ptr], 1\n"
            "  extui      %[v], %[v], %[sh], 2\n"
            "  slli       %[v], %[v], 4\n"
            "  or         %[b], %[b], %[v]\n"

            "4:\n"
            "  rsr.ccount %[t]\n"
            "  sub        %[t], %[t], %[nt]\n"
            "  bltz       %[t], 4b\n"
            "  l32i       %[r3], %[reg], 0\n"
            "  add        %[nt], %[nt], %[sym]\n"
            "  bne        %[ptr], %[end], 1b\n"

            "9:\n"
            "  extui      %[r3], %[r3], %[sh], 2\n"
            "  slli       %[r3], %[r3], 6\n"
            "  or         %[b], %[b], %[r3]\n"
            "  s8i        %[b], %[ptr], 0\n"
            : [ptr] "+r"(ptr),
              [nt]  "+r"(next_t),
              [t]   "=&r"(t),
              [v]   "=&r"(v),
              [b]   "=&r"(b),
              [r3]  "=&r"(r3)
            : [reg] "r"(reg_in),
              [sym] "r"(sym_cycles),
              [end] "r"(end),
              [sh]  "i"(CONFIG_LINK_RX_GPIO_W0)
            : "memory"
        );
        return next_t;
    }
#endif

    if (p->fast_rx_adj0) {
        const uint32_t reg_in = GPIO_IN_REG;
        const uint8_t sh = p->rx_shift0;
        for (uint16_t i = 0; i < len; i++) {
            wait_until_cycle(next_t);
            uint32_t b = (fast_read_reg(reg_in) >> sh) & 3U;
            next_t += sym_cycles;

            wait_until_cycle(next_t);
            b |= ((fast_read_reg(reg_in) >> sh) & 3U) << 2;
            next_t += sym_cycles;

            wait_until_cycle(next_t);
            b |= ((fast_read_reg(reg_in) >> sh) & 3U) << 4;
            next_t += sym_cycles;

            wait_until_cycle(next_t);
            b |= ((fast_read_reg(reg_in) >> sh) & 3U) << 6;
            dst[i] = (uint8_t)b;
            next_t += sym_cycles;
        }
    } else if (p->fast_tx_out1) {
        const uint32_t reg_in1 = GPIO_IN1_REG;
        for (uint16_t i = 0; i < len; i++) {
            wait_until_cycle(next_t);
            uint32_t b = fast_read_reg(reg_in1) & 3U;
            next_t += sym_cycles;

            wait_until_cycle(next_t);
            b |= (fast_read_reg(reg_in1) & 3U) << 2;
            next_t += sym_cycles;

            wait_until_cycle(next_t);
            b |= (fast_read_reg(reg_in1) & 3U) << 4;
            next_t += sym_cycles;

            wait_until_cycle(next_t);
            b |= (fast_read_reg(reg_in1) & 3U) << 6;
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
