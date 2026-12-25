#include "phy_layer.h"

#include <string.h>
#include "soc/soc.h"
#include "soc/gpio_reg.h"
#include "soc/gpio_struct.h"
#include "esp_cpu.h"
#include "esp_timer.h"
#include "esp_attr.h"

#define PREAMBLE_TRAIN_PULSES  (5U)
#define RX_MASK_BANK0          ((1UL << LINK_RX_W0_GPIO) | (1UL << LINK_RX_W1_GPIO))
#define TX_MASK_BANK1          (0x3UL) /* GPIO 32 (bit 0) & GPIO 33 (bit 1) */

/* Bang 5 Profile toc do tu 5.93 Mbps xuong 25 kbps */
const phy_profile_t g_phy_profiles[LINK_NUM_PROFILES] = {
    /* id  name            mod                sym   pre_h  gap   max_pl  raw_bps  drive             ack_p */
    {  0, "P0_6M_PAR",    PHY_MOD_2BIT_PAR,    81,   243,  480,  8192,  5925926, GPIO_DRIVE_CAP_2,  1 },
    {  1, "P1_3M_PAR",    PHY_MOD_2BIT_PAR,   162,   243,  480,  4096,  2962963, GPIO_DRIVE_CAP_2,  2 },
    {  2, "P2_1M_PAR",    PHY_MOD_2BIT_PAR,   480,   480,  960,  1024,  1000000, GPIO_DRIVE_CAP_2,  3 },
    {  3, "P3_200K_DIFF", PHY_MOD_DIFF_MAJ5, 1200,  1200, 2400,   256,   200000, GPIO_DRIVE_CAP_1,  4 },
    {  4, "P4_25K_BASE",  PHY_MOD_DIFF_MAJ5, 9600,  4800, 4800,    64,    25000, GPIO_DRIVE_CAP_2,  4 },
};

/* ============================================================================
 * Doc/ghi truc tiep thanh ghi GPIO (co dinh 32/33 <-> 25/26) & dinh thoi CCOUNT
 * ============================================================================ */
static inline IRAM_ATTR void wait_until_cycle(uint32_t target)
{
    while ((int32_t)(esp_cpu_get_cycle_count() - target) < 0) {}
}

static inline IRAM_ATTR void port_write_2bit(const phy_port_t *p, uint32_t sym)
{
    if (p->is_tx_pins) {
        REG_WRITE(GPIO_OUT1_REG, sym & 0x3U);
    } else {
        uint32_t set = ((sym & 1U) << LINK_RX_W0_GPIO) | (((sym >> 1) & 1U) << LINK_RX_W1_GPIO);
        uint32_t clr = RX_MASK_BANK0 & ~set;
        if (set) GPIO.out_w1ts = set;
        if (clr) GPIO.out_w1tc = clr;
    }
}

static inline IRAM_ATTR uint32_t port_read_2bit(const phy_port_t *p)
{
    if (p->is_tx_pins) {
        return REG_READ(GPIO_IN1_REG) & 0x3U;
    }
    return (REG_READ(GPIO_IN_REG) >> LINK_RX_W0_GPIO) & 0x3U;
}

static inline IRAM_ATTR void port_enable_output(const phy_port_t *p)
{
    port_write_2bit(p, 0);
    if (p->is_tx_pins) GPIO.enable1_w1ts.val = TX_MASK_BANK1;
    else               GPIO.enable_w1ts      = RX_MASK_BANK0;
}

static inline IRAM_ATTR void port_disable_output(const phy_port_t *p)
{
    port_write_2bit(p, 0);
    if (p->is_tx_pins) GPIO.enable1_w1tc.val = TX_MASK_BANK1;
    else               GPIO.enable_w1tc      = RX_MASK_BANK0;
}

/* Loc gai nhieu 3 lan doc lien tiep cho day rat dai (P3, P4) */
static inline IRAM_ATTR uint32_t port_read_debounced(const phy_port_t *p, uint32_t pre_h)
{
    uint32_t v = port_read_2bit(p);
    if (pre_h < 1200U) {
        return v;
    }
    uint32_t v2 = port_read_2bit(p);
    uint32_t v3 = port_read_2bit(p);
    return (v == v2 && v2 == v3) ? v : 0xFFU;
}

esp_err_t phy_port_init(phy_port_t *port, gpio_num_t pin_w0, gpio_num_t pin_w1,
                        gpio_drive_cap_t init_drive)
{
    memset(port, 0, sizeof(*port));
    port->pin_w0     = pin_w0;
    port->pin_w1     = pin_w1;
    port->is_tx_pins = (pin_w0 == LINK_TX_W0_GPIO && pin_w1 == LINK_TX_W1_GPIO);
    port->cur_drive  = init_drive;
    portMUX_INITIALIZE(&port->mux);

    gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << pin_w0) | (1ULL << pin_w1),
        .mode         = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&cfg);
    if (err != ESP_OK) return err;

    gpio_set_drive_capability(pin_w0, init_drive);
    gpio_set_drive_capability(pin_w1, init_drive);
    port_disable_output(port); /* Bat dau o trang thai Hi-Z an toan */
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

static inline uint32_t calc_post_cycles(const phy_profile_t *prof)
{
    uint32_t c = (prof->sym_cycles < 140U) ? 140U : prof->sym_cycles;
    uint32_t max_c = (prof->mod == PHY_MOD_2BIT_PAR) ? 360U : prof->pre_half_cycles;
    if (max_c > 4800U) max_c = 4800U;
    return (c > max_c) ? max_c : c;
}

uint32_t phy_calc_frame_time_us(const phy_profile_t *prof, uint16_t payload_len)
{
    uint32_t spb         = (prof->mod == PHY_MOD_DIFF_MAJ5) ? 8U : 4U;
    uint32_t total_bytes = LINK_FRAME_HDR_SIZE + ((payload_len > 0) ? (payload_len + LINK_FRAME_CRC32_SIZE) : 0U);
    uint64_t total_cyc   = (uint64_t)(2U * PREAMBLE_TRAIN_PULSES + 5U) * prof->pre_half_cycles
                         + (uint64_t)total_bytes * spb * prof->sym_cycles
                         + ((payload_len > 0) ? prof->hdr_gap_cycles : 0U)
                         + calc_post_cycles(prof);
    return (uint32_t)((total_cyc + LINK_CPU_FREQ_MHZ - 1U) / LINK_CPU_FREQ_MHZ);
}

/* ============================================================================
 * Phat / Thu Preamble + SFD & du lieu 2 che do (2BIT_PAR va DIFF_MAJ5)
 * ============================================================================ */
static IRAM_ATTR uint32_t tx_emit_preamble(const phy_port_t *p, uint32_t pre_h)
{
    port_write_2bit(p, 0);
    uint32_t t = esp_cpu_get_cycle_count() + pre_h;

    for (uint32_t i = 0; i < PREAMBLE_TRAIN_PULSES; i++) {
        wait_until_cycle(t); port_write_2bit(p, 3); t += pre_h;
        wait_until_cycle(t); port_write_2bit(p, 0); t += pre_h;
    }
    wait_until_cycle(t); port_write_2bit(p, 3); t += 3U * pre_h; /* Xung SFD 3H */
    wait_until_cycle(t); port_write_2bit(p, 0); t += pre_h;
    return t;
}

static IRAM_ATTR __attribute__((optimize("O3")))
uint32_t tx_emit_bytes(const phy_port_t *p, const phy_profile_t *prof,
                       const uint8_t *buf, uint16_t len, uint32_t next_t)
{
    uint32_t sym_cyc = prof->sym_cycles;
    if (prof->mod == PHY_MOD_DIFF_MAJ5) {
        for (uint16_t i = 0; i < len; i++) {
            uint32_t b = buf[i];
            for (uint32_t bit = 0; bit < 8U; bit++) {
                wait_until_cycle(next_t);
                port_write_2bit(p, (b & 1U) ? 1U : 2U); /* 1->01, 0->10 */
                b >>= 1;
                next_t += sym_cyc;
            }
        }
    } else {
        for (uint16_t i = 0; i < len; i++) {
            uint32_t b = buf[i];
            for (uint32_t s = 0; s < 4U; s++) {
                wait_until_cycle(next_t);
                port_write_2bit(p, b & 3U);
                b >>= 2;
                next_t += sym_cyc;
            }
        }
    }
    return next_t;
}

static IRAM_ATTR bool rx_lock_preamble(const phy_port_t *p, uint32_t pre_h,
                                       uint32_t first_rise_t, uint32_t *out_data0_t)
{
    uint32_t d_nom     = 2U * pre_h;
    uint32_t max_wait  = 6U * pre_h;
    uint32_t sfd_min_w = 2U * pre_h;
    uint32_t sfd_max_w = 4U * pre_h + pre_h / 2U;
    uint32_t edge_tol  = (pre_h / 2U > 60U) ? (pre_h / 2U) : 60U;

    uint32_t rises[8];
    uint32_t rise_cnt = 0;
    uint32_t cur_rise = first_rise_t;
    bool     sfd_ok   = false;
    uint32_t sfd_rise = 0;

    for (uint32_t pulse = 0; pulse < (PREAMBLE_TRAIN_PULSES + 3U); pulse++) {
        uint32_t dl = esp_cpu_get_cycle_count() + max_wait;
        while (port_read_debounced(p, pre_h) != 0U) {
            if ((int32_t)(esp_cpu_get_cycle_count() - dl) >= 0) return false;
        }
        uint32_t cur_fall = esp_cpu_get_cycle_count();
        uint32_t width    = cur_fall - cur_rise;

        if (width >= sfd_min_w && width <= sfd_max_w) {
            sfd_ok   = true;
            sfd_rise = cur_rise;
            break;
        }
        if (width > sfd_max_w) return false;
        if (rise_cnt < 8U) rises[rise_cnt++] = cur_rise;

        dl = cur_fall + max_wait;
        uint32_t t_prev = cur_fall, t_now;
        while (true) {
            t_now = esp_cpu_get_cycle_count();
            if (port_read_debounced(p, pre_h) == 3U) break;
            t_prev = t_now;
            if ((int32_t)(t_now - dl) >= 0) return false;
        }
        cur_rise = t_prev + ((t_now - t_prev) >> 1);
    }
    if (!sfd_ok) return false;

    /* Trung binh toi da 4 canh len hop le de giam jitter */
    int32_t  err_sum = 0;
    uint32_t valid   = 1U;
    uint32_t nchk    = (rise_cnt < 3U) ? rise_cnt : 3U;
    for (uint32_t k = 1U; k <= nchk; k++) {
        int32_t delta = (int32_t)(rises[rise_cnt - k] - (sfd_rise - k * d_nom));
        if (delta >= -(int32_t)edge_tol && delta <= (int32_t)edge_tol) {
            err_sum += delta;
            valid++;
        }
    }
    if (valid < 2U) return false;

    *out_data0_t = (sfd_rise + (uint32_t)(err_sum / (int32_t)valid)) + 4U * pre_h;
    return true;
}

static IRAM_ATTR __attribute__((optimize("O3")))
uint32_t rx_recv_bytes(const phy_port_t *p, const phy_profile_t *prof,
                       uint8_t *dst, uint16_t len, uint32_t next_t)
{
    uint32_t sym_cyc = prof->sym_cycles;
    if (prof->mod == PHY_MOD_DIFF_MAJ5) {
        uint32_t step = (sym_cyc / 8U < 32U) ? 32U : (sym_cyc / 8U);
        for (uint16_t i = 0; i < len; i++) {
            uint32_t b = 0;
            for (uint32_t bit = 0; bit < 8U; bit++) {
                int32_t  score = 0;
                uint32_t ts    = next_t - 2U * step;
                for (uint32_t k = 0; k < 5U; k++) {
                    wait_until_cycle(ts);
                    uint32_t v = port_read_2bit(p);
                    if (v == 1U) score++;
                    else if (v == 2U) score--;
                    ts += step;
                }
                if (score > 0) b |= (1U << bit);
                next_t += sym_cyc;
            }
            dst[i] = (uint8_t)b;
        }
    } else {
        for (uint16_t i = 0; i < len; i++) {
            wait_until_cycle(next_t); uint32_t b  = port_read_2bit(p);       next_t += sym_cyc;
            wait_until_cycle(next_t);          b |= port_read_2bit(p) << 2;  next_t += sym_cyc;
            wait_until_cycle(next_t);          b |= port_read_2bit(p) << 4;  next_t += sym_cyc;
            wait_until_cycle(next_t);          b |= port_read_2bit(p) << 6;  next_t += sym_cyc;
            dst[i] = (uint8_t)b;
        }
    }
    return next_t;
}

/* ============================================================================
 * API Phat / Thu khung hoan chinh
 * ============================================================================ */
void IRAM_ATTR phy_send_frame(phy_port_t *port, const phy_profile_t *prof,
                              const uint8_t *hdr10, const uint8_t *payload_and_crc,
                              uint16_t payload_and_crc_len)
{
    uint32_t post_cycles = calc_post_cycles(prof);
    portENTER_CRITICAL(&port->mux);

    port_enable_output(port);
    uint32_t next_t = tx_emit_preamble(port, prof->pre_half_cycles);
    next_t = tx_emit_bytes(port, prof, hdr10, LINK_FRAME_HDR_SIZE, next_t);

    if (payload_and_crc_len > 0 && payload_and_crc != NULL) {
        wait_until_cycle(next_t);
        port_write_2bit(port, 0);
        next_t += prof->hdr_gap_cycles;
        next_t = tx_emit_bytes(port, prof, payload_and_crc, payload_and_crc_len, next_t);
    }

    wait_until_cycle(next_t);
    port_write_2bit(port, 0);
    wait_until_cycle(next_t + post_cycles);
    port_disable_output(port);

    portEXIT_CRITICAL(&port->mux);
}

phy_status_t IRAM_ATTR phy_recv_frame(phy_port_t *port, const phy_profile_t *prof,
                                      uint32_t timeout_us, uint8_t *out_hdr10,
                                      uint8_t *out_payload_and_crc, uint16_t max_payload_len,
                                      phy_hdr_validator_fn validator, uint16_t *out_payload_len)
{
    int64_t deadline_us = esp_timer_get_time() + (int64_t)timeout_us;
    if (out_payload_len) *out_payload_len = 0;

    port_disable_output(port);

    while (true) {
        uint32_t poll = 0;
        while (port_read_debounced(port, prof->pre_half_cycles) != 0U) {
            if ((++poll & 0x3FU) == 0U && esp_timer_get_time() >= deadline_us) return PHY_ERR_TIMEOUT;
        }

        uint32_t t_prev = esp_cpu_get_cycle_count(), t_now;
        while (true) {
            t_now = esp_cpu_get_cycle_count();
            if (port_read_debounced(port, prof->pre_half_cycles) == 3U) break;
            t_prev = t_now;
            if ((++poll & 0x3FU) == 0U && esp_timer_get_time() >= deadline_us) return PHY_ERR_TIMEOUT;
        }
        uint32_t dt         = t_now - t_prev;
        uint32_t first_rise = (dt < 120U) ? (t_prev + (dt >> 1)) : t_now;

        portENTER_CRITICAL(&port->mux);

        uint32_t data0_t = 0;
        if (!rx_lock_preamble(port, prof->pre_half_cycles, first_rise, &data0_t)) {
            portEXIT_CRITICAL(&port->mux);
            if (esp_timer_get_time() >= deadline_us) return PHY_ERR_PREAMBLE;
            continue;
        }

        uint32_t next_t = data0_t + (prof->sym_cycles / 2U); /* Lay mau chinh giua 50% */
        next_t = rx_recv_bytes(port, prof, out_hdr10, LINK_FRAME_HDR_SIZE, next_t);

        uint16_t plen = 0;
        if (validator && !validator(out_hdr10, &plen, max_payload_len)) {
            portEXIT_CRITICAL(&port->mux);
            return PHY_ERR_HDR_CRC;
        }

        if (plen > 0 && out_payload_and_crc != NULL) {
            next_t += prof->hdr_gap_cycles;
            rx_recv_bytes(port, prof, out_payload_and_crc, (uint16_t)(plen + LINK_FRAME_CRC32_SIZE), next_t);
        }

        portEXIT_CRITICAL(&port->mux);
        if (out_payload_len) *out_payload_len = plen;
        return PHY_OK;
    }
}
