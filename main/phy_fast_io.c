#include "phy_fast_io.h"

#include <string.h>

/* ============================================================================
 * Adaptive Rate Profile Ladder (22.86 Mbps down to 40.0 kbps @ 240 MHz CPU)
 * Every profile satisfies frame_time <= 16 ms to stay well below IWDT (300 ms).
 * ============================================================================ */
const phy_profile_t g_phy_profiles[LINK_NUM_PROFILES] = {
    /* id  name            mod                sym   pre_h  gap   max_pl   raw_bps    def_drv          ack_p */
    /* Fast profiles are exact multiples of 3 CPU cycles (= exact 80 MHz APB clock cycles)
     * to eliminate APB quantization jitter; pre_h = 243 breaks coherent polling aliasing. */
    {  0, "P0_23M_PAR",   PHY_MOD_2BIT_PAR,    21,   243,  360,  16384,  22857143, GPIO_DRIVE_CAP_2,  5 },
    {  1, "P1_20M_PAR",   PHY_MOD_2BIT_PAR,    24,   243,  360,  16384,  20000000, GPIO_DRIVE_CAP_2,  5 },
    {  2, "P2_18M_PAR",   PHY_MOD_2BIT_PAR,    27,   243,  360,  16384,  17777778, GPIO_DRIVE_CAP_2,  5 },
    {  3, "P3_16M_PAR",   PHY_MOD_2BIT_PAR,    30,   243,  360,  16384,  16000000, GPIO_DRIVE_CAP_2,  5 },
    {  4, "P4_13M_PAR",   PHY_MOD_2BIT_PAR,    36,   243,  360,  16384,  13333333, GPIO_DRIVE_CAP_2,  5 },
    {  5, "P5_10M_PAR",   PHY_MOD_2BIT_PAR,    48,   243,  360,   8192,  10000000, GPIO_DRIVE_CAP_2,  6 },
    {  6, "P6_8M_PAR",    PHY_MOD_2BIT_PAR,    60,   243,  360,   8192,   8000000, GPIO_DRIVE_CAP_2,  7 },
    {  7, "P7_4M_PAR",    PHY_MOD_2BIT_PAR,   120,   243,  360,   4096,   4000000, GPIO_DRIVE_CAP_2,  8 },
    {  8, "P8_1M6_MAJ3",  PHY_MOD_2BIT_MAJ3,  300,   300,  600,   1024,   1600000, GPIO_DRIVE_CAP_2,  9 },
    {  9, "P9_500K_MAJ3", PHY_MOD_2BIT_MAJ3,  960,   960, 1800,    512,    500000, GPIO_DRIVE_CAP_1, 10 },
    { 10, "P10_160K_DIFF",PHY_MOD_DIFF_MAJ5, 1500,  1500, 2800,    128,    160000, GPIO_DRIVE_CAP_1, 11 },
    { 11, "P11_40K_BASE", PHY_MOD_DIFF_MAJ5, 6000,  3000, 4800,     64,     40000, GPIO_DRIVE_CAP_1, 11 },
};

/* 5 sampling phase points across symbol period for Eye-Margin estimation */
const uint8_t g_probe_phase_pct[LINK_PROBE_PHASES] = { 20, 35, 50, 65, 80 };

/* ============================================================================
 * Silicon APB Latency Diagnostic (measures back-to-back l32i GPIO_IN_REG)
 * ============================================================================ */
uint32_t IRAM_ATTR phy_measure_apb_read_cycles_x10(void)
{
    portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    const uint32_t reg_in = GPIO_IN_REG;
    uint32_t acc = 0;

    portENTER_CRITICAL(&mux);
    uint32_t t0 = esp_cpu_get_cycle_count();
    for (int i = 0; i < 100; i++) {
        acc ^= fast_read_reg(reg_in);
    }
    uint32_t dt = esp_cpu_get_cycle_count() - t0;
    portEXIT_CRITICAL(&mux);

    (void)acc;
    return (dt + 5U) / 10U; /* cycles * 10 per read */
}

/* ============================================================================
 * Port Initialization & Hardware Control
 * ============================================================================ */
esp_err_t phy_port_init(phy_port_t *port, gpio_num_t pin_w0, gpio_num_t pin_w1,
                        gpio_drive_cap_t init_drive)
{
    memset(port, 0, sizeof(*port));
    port->pin_w0 = pin_w0;
    port->pin_w1 = pin_w1;
    port->cur_drive = init_drive;
    portMUX_INITIALIZE(&port->mux);

    port->fast_tx_out1 = (pin_w0 == GPIO_NUM_32 && pin_w1 == GPIO_NUM_33);
    port->fast_rx_adj0 = (pin_w0 < 31 && pin_w1 == (gpio_num_t)(pin_w0 + 1));
    port->rx_shift0    = (uint8_t)pin_w0;

    if (pin_w0 < 32) port->mask_bank0 |= (1UL << pin_w0);
    else             port->mask_bank1 |= (1UL << (pin_w0 - 32));

    if (pin_w1 < 32) port->mask_bank0 |= (1UL << pin_w1);
    else             port->mask_bank1 |= (1UL << (pin_w1 - 32));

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

    /* Configure as INPUT_OUTPUT once so GPIO output matrix & input buffer are both wired,
     * then immediately disable output drivers so port rests in Hi-Z + Pull-Down. */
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
 * High-Speed 2-Bit Parallel TX Emitter (IRAM, atomic GPIO_OUT1_REG fast path)
 * ============================================================================ */
uint32_t IRAM_ATTR __attribute__((optimize("O3")))
phy_tx_emit_bytes_2bit(const phy_port_t *p, const uint8_t *buf, uint16_t len,
                       uint32_t sym_cycles, uint32_t next_t)
{
    if (p->fast_tx_out1) {
        const uint32_t reg_out1 = GPIO_OUT1_REG;
        for (uint16_t i = 0; i < len; i++) {
            uint32_t b = buf[i];

            wait_until_cycle(next_t);
            fast_write_reg(reg_out1, b & 3U);
            next_t += sym_cycles;

            wait_until_cycle(next_t);
            fast_write_reg(reg_out1, (b >> 2) & 3U);
            next_t += sym_cycles;

            wait_until_cycle(next_t);
            fast_write_reg(reg_out1, (b >> 4) & 3U);
            next_t += sym_cycles;

            wait_until_cycle(next_t);
            fast_write_reg(reg_out1, (b >> 6) & 3U);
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
 * High-Speed 2-Bit Parallel RX Sampler (IRAM, Xtensa LX6 Inline Assembly)
 * ============================================================================ */
uint32_t IRAM_ATTR __attribute__((optimize("O3")))
phy_rx_recv_bytes_2bit_par(const phy_port_t *p, uint8_t *dst, uint16_t len,
                           uint32_t sym_cycles, uint32_t next_t)
{
#if (CONFIG_LINK_RX_GPIO_W0 < 31) && (CONFIG_LINK_RX_GPIO_W1 == (CONFIG_LINK_RX_GPIO_W0 + 1))
    if (p->fast_rx_adj0 && p->rx_shift0 == (uint8_t)CONFIG_LINK_RX_GPIO_W0) {
        if (len == 0U) {
            return next_t;
        }
        const uint32_t reg_in = GPIO_IN_REG;
        uint8_t       *ptr    = dst;
        uint8_t       *end    = dst + len - 1U;
        uint32_t       t, v, b, r3;

        if (sym_cycles <= 22U) {
            /* Ultra-fast byte-synced Xtensa LX6 sampler (1 CCOUNT sync per 4 symbols):
             * Only 5 ALU ops between consecutive APB reads (~20-21 cycles/sym -> 22.86 Mbps raw!),
             * re-syncing cleanly to CCOUNT on every single byte for zero cumulative drift. */
            uint32_t sym4 = sym_cycles << 2;
            __asm__ __volatile__(
                /* Byte 0, Sym 0..3 */
                "10:\n"
                "  rsr.ccount %[t]\n"
                "  sub        %[t], %[t], %[nt]\n"
                "  bltz       %[t], 10b\n"
                "  l32i       %[v], %[reg], 0\n"
                "  extui      %[b], %[v], %[sh], 2\n"
                "  add        %[nt], %[nt], %[s4]\n"
                "  nop\n"
                "  nop\n"
                "  nop\n"

                "  l32i       %[v], %[reg], 0\n"
                "  extui      %[v], %[v], %[sh], 2\n"
                "  slli       %[v], %[v], 2\n"
                "  or         %[b], %[b], %[v]\n"
                "  nop\n"
                "  nop\n"

                "  l32i       %[v], %[reg], 0\n"
                "  extui      %[v], %[v], %[sh], 2\n"
                "  slli       %[v], %[v], 4\n"
                "  or         %[b], %[b], %[v]\n"
                "  nop\n"
                "  nop\n"

                "  l32i       %[r3], %[reg], 0\n"
                "  beq        %[ptr], %[end], 9f\n"

                /* Software-pipelined byte-synced loop (Bytes 1 .. len-1) */
                "1:\n"
                "  rsr.ccount %[t]\n"
                "  sub        %[t], %[t], %[nt]\n"
                "  bltz       %[t], 1b\n"
                "  l32i       %[v], %[reg], 0\n"
                "  extui      %[r3], %[r3], %[sh], 2\n"
                "  slli       %[r3], %[r3], 6\n"
                "  or         %[b], %[b], %[r3]\n"
                "  s8i        %[b], %[ptr], 0\n"
                "  extui      %[b], %[v], %[sh], 2\n"

                "  l32i       %[v], %[reg], 0\n"
                "  addi       %[ptr], %[ptr], 1\n"
                "  extui      %[v], %[v], %[sh], 2\n"
                "  slli       %[v], %[v], 2\n"
                "  or         %[b], %[b], %[v]\n"
                "  add        %[nt], %[nt], %[s4]\n"

                "  l32i       %[v], %[reg], 0\n"
                "  extui      %[v], %[v], %[sh], 2\n"
                "  slli       %[v], %[v], 4\n"
                "  or         %[b], %[b], %[v]\n"
                "  nop\n"
                "  nop\n"

                "  l32i       %[r3], %[reg], 0\n"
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
                  [s4]  "r"(sym4),
                  [end] "r"(end),
                  [sh]  "i"(CONFIG_LINK_RX_GPIO_W0)
                : "memory"
            );
            return next_t;
        }

        /* Rebalanced per-symbol CCOUNT-synced Xtensa LX6 sampler (sym_cycles >= 24):
         * s8i deferred to Sym 1 and addi to Sym 2 so EVERY symbol has <= 8 ALU ops
         * (~23 cycles/sym -> unlocks 20.0 Mbps raw with full per-symbol CCOUNT sync!). */
        __asm__ __volatile__(
            /* Byte 0, Sym 0..3 */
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

            /* Main balanced loop for Bytes 1 .. len-1 */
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

            /* Epilogue: store final byte (len - 1) */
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
        const uint8_t  sh     = p->rx_shift0;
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
