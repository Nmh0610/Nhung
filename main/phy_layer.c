#include "phy_layer.h"

#include <string.h>
#include "soc/gpio_struct.h"
#include "soc/gpio_reg.h"
#include "esp_cpu.h"
#include "esp_timer.h"
#include "esp_attr.h"

/* ============================================================================
 * Adaptive Rate Profile Ladder (20.0 Mbps down to 40.0 kbps @ 240 MHz CPU)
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

/* Number of normal training pulses before the 3H-wide SFD pulse */
#define PREAMBLE_TRAIN_PULSES   (5U)

/* ============================================================================
 * Ultra-Fast Inline GPIO Primitives (IRAM, memw-free uncached APB accesses)
 * ============================================================================ */
static inline IRAM_ATTR uint32_t fast_read_reg(uint32_t addr)
{
    uint32_t val;
    __asm__ __volatile__("l32i %0, %1, 0" : "=r"(val) : "r"(addr));
    return val;
}

static inline IRAM_ATTR void fast_write_reg(uint32_t addr, uint32_t val)
{
    __asm__ __volatile__("s32i %0, %1, 0" :: "r"(val), "r"(addr));
}

static inline IRAM_ATTR void wait_until_cycle(uint32_t target)
{
    while ((int32_t)(esp_cpu_get_cycle_count() - target) < 0) {
        /* Tight 3-cycle CCOUNT spin */
    }
}

static inline IRAM_ATTR void port_write_2bit(const phy_port_t *p, uint32_t sym)
{
    if (p->fast_tx_out1) {
        /* Single atomic APB write to GPIO_OUT1_REG (no memw stall): bit0=GPIO32, bit1=GPIO33 */
        fast_write_reg(GPIO_OUT1_REG, sym);
        return;
    }
    uint32_t s0 = p->w1ts0_lut[sym];
    uint32_t c0 = p->w1tc0_lut[sym];
    if (s0) GPIO.out_w1ts = s0;
    if (c0) GPIO.out_w1tc = c0;

    if (p->mask_bank1) {
        uint32_t s1 = p->w1ts1_lut[sym];
        uint32_t c1 = p->w1tc1_lut[sym];
        if (s1) GPIO.out1_w1ts.val = s1;
        if (c1) GPIO.out1_w1tc.val = c1;
    }
}

static inline IRAM_ATTR uint32_t port_read_2bit(const phy_port_t *p)
{
#if (CONFIG_LINK_RX_GPIO_W0 < 31) && (CONFIG_LINK_RX_GPIO_W1 == (CONFIG_LINK_RX_GPIO_W0 + 1))
    if (p->fast_rx_adj0 && p->rx_shift0 == (uint8_t)CONFIG_LINK_RX_GPIO_W0) {
        return (fast_read_reg(GPIO_IN_REG) >> CONFIG_LINK_RX_GPIO_W0) & 0x3U;
    }
#endif
    if (p->fast_rx_adj0) {
        return (fast_read_reg(GPIO_IN_REG) >> p->rx_shift0) & 0x3U;
    }
    if (p->fast_tx_out1) {
        return fast_read_reg(GPIO_IN1_REG) & 0x3U;
    }
    uint32_t b0 = (p->pin_w0 < 32)
                    ? ((fast_read_reg(GPIO_IN_REG) >> p->pin_w0) & 1U)
                    : ((fast_read_reg(GPIO_IN1_REG) >> (p->pin_w0 - 32)) & 1U);
    uint32_t b1 = (p->pin_w1 < 32)
                    ? ((fast_read_reg(GPIO_IN_REG) >> p->pin_w1) & 1U)
                    : ((fast_read_reg(GPIO_IN1_REG) >> (p->pin_w1 - 32)) & 1U);
    return b0 | (b1 << 1);
}

static inline IRAM_ATTR void port_enable_output(const phy_port_t *p)
{
    /* Always pre-clear output latches to 00 before turning on drivers */
    port_write_2bit(p, 0);
    __asm__ __volatile__("memw" ::: "memory");
    if (p->mask_bank0) {
        GPIO.enable_w1ts = p->mask_bank0;
    }
    if (p->mask_bank1) {
        GPIO.enable1_w1ts.val = p->mask_bank1;
    }
}

static inline IRAM_ATTR void port_disable_output(const phy_port_t *p)
{
    port_write_2bit(p, 0);
    __asm__ __volatile__("memw" ::: "memory");
    if (p->mask_bank0) {
        GPIO.enable_w1tc = p->mask_bank0;
    }
    if (p->mask_bank1) {
        GPIO.enable1_w1tc.val = p->mask_bank1;
    }
}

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
 * Port Initialization & Control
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
 * Wire Time Estimators
 * ============================================================================ */
static inline uint32_t calc_post_cycles(const phy_profile_t *prof)
{
    uint32_t c = prof->sym_cycles;
    if (c < 140U) c = 140U;
    if (c > 360U) c = 360U; /* Cap at 1.5 us so slow profiles release bus promptly */
    return c;
}

uint32_t phy_calc_raw_burst_time_us(const phy_profile_t *prof, uint16_t num_bytes)
{
    uint32_t syms_per_byte = (prof->mod == PHY_MOD_DIFF_MAJ5) ? 8U : 4U;
    uint64_t pre_cycles    = (uint64_t)(2U * PREAMBLE_TRAIN_PULSES + 5U) * prof->pre_half_cycles;
    uint64_t data_cycles   = (uint64_t)num_bytes * syms_per_byte * prof->sym_cycles;
    uint64_t post_cycles   = calc_post_cycles(prof);
    return (uint32_t)((pre_cycles + data_cycles + post_cycles + LINK_CPU_FREQ_MHZ - 1U) / LINK_CPU_FREQ_MHZ);
}

uint32_t phy_calc_frame_time_us(const phy_profile_t *prof, uint16_t payload_len)
{
    uint32_t total_bytes = LINK_FRAME_HDR_SIZE;
    uint64_t extra_gap   = 0;
    if (payload_len > 0) {
        total_bytes += payload_len + LINK_FRAME_CRC32_SIZE;
        extra_gap    = prof->hdr_gap_cycles;
    }
    return phy_calc_raw_burst_time_us(prof, (uint16_t)total_bytes)
         + (uint32_t)((extra_gap + LINK_CPU_FREQ_MHZ - 1U) / LINK_CPU_FREQ_MHZ);
}

/* ============================================================================
 * TX Byte Emitters (IRAM, CCOUNT absolute grid, zero cumulative drift)
 * ============================================================================ */
static IRAM_ATTR __attribute__((optimize("O3")))
uint32_t tx_emit_preamble(const phy_port_t *p, uint32_t pre_h)
{
    /* Hold clean IDLE 00 for 1*pre_h before rising edge 0 */
    port_write_2bit(p, 0);
    uint32_t t = esp_cpu_get_cycle_count() + pre_h;

    /* 5 normal training pulses: 1*H HIGH (11), 1*H LOW (00) */
    for (uint32_t i = 0; i < PREAMBLE_TRAIN_PULSES; i++) {
        wait_until_cycle(t);
        port_write_2bit(p, 3);
        t += pre_h;

        wait_until_cycle(t);
        port_write_2bit(p, 0);
        t += pre_h;
    }

    /* Unique SFD pulse: 3*H HIGH (11), 1*H LOW (00) */
    wait_until_cycle(t);
    port_write_2bit(p, 3);
    t += 3U * pre_h;

    wait_until_cycle(t);
    port_write_2bit(p, 0);
    t += pre_h;

    /* Return exact start cycle of Data Symbol 0 */
    return t;
}

static IRAM_ATTR __attribute__((optimize("O3")))
uint32_t tx_emit_bytes_2bit(const phy_port_t *p, const uint8_t *buf, uint16_t len,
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

static IRAM_ATTR __attribute__((optimize("O3")))
uint32_t tx_emit_bytes_diff(const phy_port_t *p, const uint8_t *buf, uint16_t len,
                            uint32_t sym_cycles, uint32_t next_t)
{
    /* Pseudo-differential: bit 1 -> 0b01 (W0=1, W1=0), bit 0 -> 0b10 (W0=0, W1=1) */
    for (uint16_t i = 0; i < len; i++) {
        uint32_t b = buf[i];
        for (uint32_t bit = 0; bit < 8U; bit++) {
            uint32_t sym = (b & 1U) ? 1U : 2U;
            b >>= 1;
            wait_until_cycle(next_t);
            port_write_2bit(p, sym);
            next_t += sym_cycles;
        }
    }
    return next_t;
}

/* ============================================================================
 * RX Preamble + SFD Synchronization (ISR-safe, multi-edge averaged lock)
 * ============================================================================ */
static IRAM_ATTR __attribute__((optimize("O3")))
bool rx_lock_preamble_locked(const phy_port_t *p, uint32_t pre_h,
                             uint32_t first_rise_t, uint32_t *out_data0_t)
{
    uint32_t d_nom     = 2U * pre_h;
    uint32_t max_wait  = 6U * pre_h;
    uint32_t sfd_min_w = 2U * pre_h;            /* Distinguishes 3*H SFD from 1*H training pulse */
    uint32_t sfd_max_w = 4U * pre_h + pre_h/2U;
    uint32_t edge_tol  = (pre_h / 2U > 60U) ? (pre_h / 2U) : 60U;

    uint32_t rises[8];
    uint32_t rise_cnt = 0;

    uint32_t cur_rise = first_rise_t;
    bool     sfd_found = false;
    uint32_t sfd_rise  = 0;

    for (uint32_t pulse = 0; pulse < (PREAMBLE_TRAIN_PULSES + 3U); pulse++) {
        /* Wait for falling edge (both wires return to 00) */
        uint32_t dl = esp_cpu_get_cycle_count() + max_wait;
        while (port_read_2bit(p) != 0U) {
            if ((int32_t)(esp_cpu_get_cycle_count() - dl) >= 0) {
                return false;
            }
        }
        uint32_t cur_fall = esp_cpu_get_cycle_count();
        uint32_t width    = cur_fall - cur_rise;

        if (width >= sfd_min_w && width <= sfd_max_w) {
            sfd_found = true;
            sfd_rise  = cur_rise;
            break;
        }
        if (width > sfd_max_w) {
            return false;
        }

        /* Store normal training pulse rising edge */
        if (rise_cnt < 8U) {
            rises[rise_cnt++] = cur_rise;
        }

        /* Wait for next rising edge (both wires reach 11).
         * Capture t_prev (last non-3 read) and t_now (first 3 read) immediately
         * BEFORE port_read_2bit() so APB GPIO.in read latency cancels out identically
         * against wait_until_cycle() + GPIO.in in rx_recv_bytes_*()! */
        dl = cur_fall + max_wait;
        uint32_t t_prev = cur_fall;
        uint32_t t_now;
        while (true) {
            t_now = esp_cpu_get_cycle_count();
            if (port_read_2bit(p) == 3U) {
                break;
            }
            t_prev = t_now;
            if ((int32_t)(t_now - dl) >= 0) {
                return false;
            }
        }
        cur_rise = t_prev + ((t_now - t_prev) >> 1);
    }

    if (!sfd_found) {
        return false;
    }

    /* Multi-edge rising-edge averaging (uses up to 3 preceding normal pulses + SFD rising edge).
     * Rejects lone glitches and reduces polling quantization jitter by ~2x-4x. */
    int32_t  err_sum    = 0;
    uint32_t valid_edges = 1U; /* SFD itself */

    uint32_t check_max = (rise_cnt < 3U) ? rise_cnt : 3U;
    for (uint32_t k = 1U; k <= check_max; k++) {
        uint32_t r_prev = rises[rise_cnt - k];
        uint32_t expected_prev = sfd_rise - k * d_nom;
        int32_t  delta = (int32_t)(r_prev - expected_prev);
        if (delta >= -(int32_t)edge_tol && delta <= (int32_t)edge_tol) {
            err_sum += delta;
            valid_edges++;
        }
    }

    /* Require at least 1 matching training pulse before SFD to reject noise bursts */
    if (valid_edges < 2U) {
        return false;
    }

    uint32_t sfd_refined = sfd_rise + (uint32_t)(err_sum / (int32_t)valid_edges);

    /* Data Symbol 0 begins 4*H after SFD rising edge (3*H HIGH + 1*H LOW) */
    *out_data0_t = sfd_refined + 4U * pre_h;
    return true;
}

/* ============================================================================
 * RX Byte Samplers (3 Adaptive Modes in IRAM)
 * ============================================================================ */
static IRAM_ATTR __attribute__((optimize("O3")))
uint32_t rx_recv_bytes_2bit_par(const phy_port_t *p, uint8_t *dst, uint16_t len,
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

static IRAM_ATTR __attribute__((optimize("O3")))
uint32_t rx_recv_bytes_2bit_maj3(const phy_port_t *p, uint8_t *dst, uint16_t len,
                                 uint32_t sym_cycles, uint32_t next_t)
{
    uint32_t step = sym_cycles / 5U;
    if (step < 28U) step = 28U;

    for (uint16_t i = 0; i < len; i++) {
        uint32_t b = 0;
        for (uint32_t s = 0; s < 4U; s++) {
            wait_until_cycle(next_t - step);
            uint32_t v0 = port_read_2bit(p);

            wait_until_cycle(next_t);
            uint32_t v1 = port_read_2bit(p);

            wait_until_cycle(next_t + step);
            uint32_t v2 = port_read_2bit(p);

            /* Parallel bitwise 3-sample majority vote on both wires simultaneously */
            uint32_t maj = (v0 & v1) | (v1 & v2) | (v0 & v2);
            b |= (maj << (s * 2U));
            next_t += sym_cycles;
        }
        dst[i] = (uint8_t)b;
    }
    return next_t;
}

static IRAM_ATTR __attribute__((optimize("O3")))
uint32_t rx_recv_bytes_diff_maj5(const phy_port_t *p, uint8_t *dst, uint16_t len,
                                 uint32_t sym_cycles, uint32_t next_t,
                                 uint32_t *out_ambig)
{
    uint32_t step = sym_cycles / 8U;
    if (step < 32U) step = 32U;
    uint32_t ambig = 0;

    for (uint16_t i = 0; i < len; i++) {
        uint32_t b = 0;
        for (uint32_t bit = 0; bit < 8U; bit++) {
            int32_t score = 0;
            uint32_t ts = next_t - 2U * step;
            for (uint32_t k = 0; k < 5U; k++) {
                wait_until_cycle(ts);
                uint32_t v = port_read_2bit(p);
                if (v == 1U) {
                    score++;
                } else if (v == 2U) {
                    score--;
                } else {
                    ambig++;
                }
                ts += step;
            }
            if (score > 0) {
                b |= (1U << bit);
            }
            next_t += sym_cycles;
        }
        dst[i] = (uint8_t)b;
    }

    if (out_ambig) {
        *out_ambig += ambig;
    }
    return next_t;
}

static inline IRAM_ATTR uint32_t rx_recv_bytes_dispatch(const phy_port_t *p,
                                                        const phy_profile_t *prof,
                                                        uint8_t *dst,
                                                        uint16_t len,
                                                        uint32_t next_t,
                                                        uint32_t *out_ambig)
{
    switch (prof->mod) {
        case PHY_MOD_2BIT_PAR:
            return rx_recv_bytes_2bit_par(p, dst, len, prof->sym_cycles, next_t);
        case PHY_MOD_2BIT_MAJ3:
            return rx_recv_bytes_2bit_maj3(p, dst, len, prof->sym_cycles, next_t);
        case PHY_MOD_DIFF_MAJ5:
        default:
            return rx_recv_bytes_diff_maj5(p, dst, len, prof->sym_cycles, next_t, out_ambig);
    }
}

static inline IRAM_ATTR uint32_t tx_emit_bytes_dispatch(const phy_port_t *p,
                                                        const phy_profile_t *prof,
                                                        const uint8_t *src,
                                                        uint16_t len,
                                                        uint32_t next_t)
{
    if (prof->mod == PHY_MOD_DIFF_MAJ5) {
        return tx_emit_bytes_diff(p, src, len, prof->sym_cycles, next_t);
    }
    return tx_emit_bytes_2bit(p, src, len, prof->sym_cycles, next_t);
}

/* ============================================================================
 * Public Framed TX / RX API
 * ============================================================================ */
void IRAM_ATTR phy_send_frame(phy_port_t *port,
                              const phy_profile_t *prof,
                              const uint8_t *hdr10,
                              const uint8_t *payload_and_crc,
                              uint16_t payload_and_crc_len)
{
    uint32_t post_cycles = calc_post_cycles(prof);

    portENTER_CRITICAL(&port->mux);

    port_enable_output(port);
    uint32_t next_t = tx_emit_preamble(port, prof->pre_half_cycles);
    next_t = tx_emit_bytes_dispatch(port, prof, hdr10, LINK_FRAME_HDR_SIZE, next_t);

    if (payload_and_crc_len > 0 && payload_and_crc != NULL) {
        /* Hold IDLE 00 during hdr_gap so RX validates header CRC8 on-the-fly */
        wait_until_cycle(next_t);
        port_write_2bit(port, 0);
        next_t += prof->hdr_gap_cycles;

        next_t = tx_emit_bytes_dispatch(port, prof, payload_and_crc,
                                        payload_and_crc_len, next_t);
    }

    /* Postamble: clean return to 00 before Hi-Z */
    wait_until_cycle(next_t);
    port_write_2bit(port, 0);
    wait_until_cycle(next_t + post_cycles);
    port_disable_output(port);

    portEXIT_CRITICAL(&port->mux);
}

phy_status_t IRAM_ATTR phy_recv_frame(phy_port_t *port,
                                      const phy_profile_t *prof,
                                      uint8_t phase_pct,
                                      uint32_t timeout_us,
                                      uint8_t *out_hdr10,
                                      uint8_t *out_payload_and_crc,
                                      uint16_t max_payload_len,
                                      phy_hdr_validator_fn validator,
                                      uint16_t *out_payload_len,
                                      uint32_t *out_diff_ambig)
{
    int64_t deadline_us = esp_timer_get_time() + (int64_t)timeout_us;
    uint32_t phase_cycles = (prof->sym_cycles * phase_pct) / 100U;
    /* Keep voting windows safely inside symbol boundaries */
    if (prof->mod == PHY_MOD_2BIT_MAJ3) {
        uint32_t min_p = prof->sym_cycles / 5U + 20U;
        uint32_t max_p = prof->sym_cycles - min_p;
        if (phase_cycles < min_p) phase_cycles = min_p;
        if (phase_cycles > max_p) phase_cycles = max_p;
    } else if (prof->mod == PHY_MOD_DIFF_MAJ5) {
        uint32_t min_p = (prof->sym_cycles / 8U) * 2U + 24U;
        uint32_t max_p = prof->sym_cycles - min_p;
        if (phase_cycles < min_p) phase_cycles = min_p;
        if (phase_cycles > max_p) phase_cycles = max_p;
    }

    if (out_diff_ambig) {
        *out_diff_ambig = 0;
    }
    if (out_payload_len) {
        *out_payload_len = 0;
    }

    port_disable_output(port);

    while (true) {
        /* Wait with interrupts ENABLED for bus IDLE (00) then first rising edge (11) */
        uint32_t poll_iter = 0;
        while (port_read_2bit(port) != 0U) {
            if ((++poll_iter & 0x3FU) == 0U && esp_timer_get_time() >= deadline_us) {
                return PHY_ERR_TIMEOUT;
            }
        }
        uint32_t t_prev = esp_cpu_get_cycle_count();
        uint32_t t_now;
        while (true) {
            t_now = esp_cpu_get_cycle_count();
            if (port_read_2bit(port) == 3U) {
                break;
            }
            t_prev = t_now;
            if ((++poll_iter & 0x3FU) == 0U && esp_timer_get_time() >= deadline_us) {
                return PHY_ERR_TIMEOUT;
            }
        }
        uint32_t dt = t_now - t_prev;
        uint32_t first_rise = (dt < 120U) ? (t_prev + (dt >> 1)) : t_now;

        /* Enter local-core critical section for jitter-free preamble lock & sampling */
        portENTER_CRITICAL(&port->mux);

        uint32_t data0_t = 0;
        if (!rx_lock_preamble_locked(port, prof->pre_half_cycles, first_rise, &data0_t)) {
            portEXIT_CRITICAL(&port->mux);
            if (esp_timer_get_time() >= deadline_us) {
                return PHY_ERR_PREAMBLE;
            }
            continue; /* Spurious edge/noise — keep listening until timeout */
        }

        uint32_t next_t = data0_t + phase_cycles;
        next_t = rx_recv_bytes_dispatch(port, prof, out_hdr10, LINK_FRAME_HDR_SIZE,
                                        next_t, out_diff_ambig);

        /* Validate header during hdr_gap (fast IRAM check) */
        uint16_t payload_len = 0;
        bool hdr_ok = validator ? validator(out_hdr10, &payload_len, max_payload_len) : true;
        if (!hdr_ok) {
            portEXIT_CRITICAL(&port->mux);
            return PHY_ERR_HDR_CRC;
        }

        if (payload_len > 0 && out_payload_and_crc != NULL) {
            next_t += prof->hdr_gap_cycles;
            rx_recv_bytes_dispatch(port, prof, out_payload_and_crc,
                                   (uint16_t)(payload_len + LINK_FRAME_CRC32_SIZE),
                                   next_t, out_diff_ambig);
        }

        portEXIT_CRITICAL(&port->mux);

        if (out_payload_len) {
            *out_payload_len = payload_len;
        }
        return PHY_OK;
    }
}

/* ============================================================================
 * Public Raw Burst TX / RX API (for 5-Point Eye-Margin Channel Probing)
 * ============================================================================ */
void IRAM_ATTR phy_send_raw_burst(phy_port_t *port,
                                  const phy_profile_t *prof,
                                  const uint8_t *data,
                                  uint16_t len)
{
    uint32_t post_cycles = calc_post_cycles(prof);

    portENTER_CRITICAL(&port->mux);
    port_enable_output(port);

    uint32_t next_t = tx_emit_preamble(port, prof->pre_half_cycles);
    next_t = tx_emit_bytes_dispatch(port, prof, data, len, next_t);

    wait_until_cycle(next_t);
    port_write_2bit(port, 0);
    wait_until_cycle(next_t + post_cycles);
    port_disable_output(port);

    portEXIT_CRITICAL(&port->mux);
}

phy_status_t IRAM_ATTR phy_recv_raw_burst(phy_port_t *port,
                                          const phy_profile_t *prof,
                                          uint8_t phase_pct,
                                          uint32_t timeout_us,
                                          uint8_t *out_data,
                                          uint16_t len,
                                          uint32_t *out_diff_ambig)
{
    int64_t deadline_us = esp_timer_get_time() + (int64_t)timeout_us;
    uint32_t phase_cycles = (prof->sym_cycles * phase_pct) / 100U;
    if (prof->mod == PHY_MOD_2BIT_MAJ3) {
        uint32_t min_p = prof->sym_cycles / 5U + 20U;
        uint32_t max_p = prof->sym_cycles - min_p;
        if (phase_cycles < min_p) phase_cycles = min_p;
        if (phase_cycles > max_p) phase_cycles = max_p;
    } else if (prof->mod == PHY_MOD_DIFF_MAJ5) {
        uint32_t min_p = (prof->sym_cycles / 8U) * 2U + 24U;
        uint32_t max_p = prof->sym_cycles - min_p;
        if (phase_cycles < min_p) phase_cycles = min_p;
        if (phase_cycles > max_p) phase_cycles = max_p;
    }

    if (out_diff_ambig) {
        *out_diff_ambig = 0;
    }

    port_disable_output(port);

    while (true) {
        uint32_t poll_iter = 0;
        while (port_read_2bit(port) != 0U) {
            if ((++poll_iter & 0x3FU) == 0U && esp_timer_get_time() >= deadline_us) {
                return PHY_ERR_TIMEOUT;
            }
        }
        uint32_t t_prev = esp_cpu_get_cycle_count();
        uint32_t t_now;
        while (true) {
            t_now = esp_cpu_get_cycle_count();
            if (port_read_2bit(port) == 3U) {
                break;
            }
            t_prev = t_now;
            if ((++poll_iter & 0x3FU) == 0U && esp_timer_get_time() >= deadline_us) {
                return PHY_ERR_TIMEOUT;
            }
        }
        uint32_t dt = t_now - t_prev;
        uint32_t first_rise = (dt < 120U) ? (t_prev + (dt >> 1)) : t_now;

        portENTER_CRITICAL(&port->mux);

        uint32_t data0_t = 0;
        if (!rx_lock_preamble_locked(port, prof->pre_half_cycles, first_rise, &data0_t)) {
            portEXIT_CRITICAL(&port->mux);
            if (esp_timer_get_time() >= deadline_us) {
                return PHY_ERR_PREAMBLE;
            }
            continue;
        }

        uint32_t next_t = data0_t + phase_cycles;
        rx_recv_bytes_dispatch(port, prof, out_data, len, next_t, out_diff_ambig);

        portEXIT_CRITICAL(&port->mux);
        return PHY_OK;
    }
}
