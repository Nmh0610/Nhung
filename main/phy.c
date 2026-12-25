/* Mo-dun 1: Tang vat ly (PHY) — thanh ghi GPIO, 5 bac toc do, Preamble/SFD & lay mau */
#include "link.h"
#include "soc/gpio_reg.h"
#include "soc/gpio_struct.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "esp_cpu.h"

/* 5 bac toc do thich nghi: 5.93 Mbps -> 25 kbps (sym_cyc la boi so 3 = bus APB 80 MHz) */
const phy_prof_t g_profs[NUM_PROFS] = {
    { "P0_6M_PAR",    PHY_2BIT_PAR,  8192,   81,  243 },
    { "P1_3M_PAR",    PHY_2BIT_PAR,  4096,  162,  243 },
    { "P2_1M_PAR",    PHY_2BIT_PAR,  1024,  480,  480 },
    { "P3_200K_DIFF", PHY_DIFF_MAJ5,  256, 1200, 1200 },
    { "P4_25K_BASE",  PHY_DIFF_MAJ5,   64, 9600, 4800 },
};

static portMUX_TYPE s_mux[2]; /* 2 spinlock rieng: [1] cho Core 0 (TX), [0] cho Core 1 (RX) */

static inline IRAM_ATTR void wait_cyc(uint32_t t) { while ((int32_t)(esp_cpu_get_cycle_count() - t) < 0) {} }

static inline IRAM_ATTR uint32_t fast_rd(uint32_t addr) {
    uint32_t v; __asm__ __volatile__("l32i %0, %1, 0" : "=r"(v) : "r"(addr)); return v;
}
static inline IRAM_ATTR void fast_wr(uint32_t addr, uint32_t v) {
    __asm__ __volatile__("s32i %0, %1, 0" :: "r"(v), "r"(addr));
}

static inline IRAM_ATTR void wr_2bit(bool tx, uint32_t s) {
    if (tx) { fast_wr(GPIO_OUT1_REG, s & 3U); return; }
    uint32_t set = (s & 3U) << RX_W0, clr = RX_MASK0 & ~set;
    if (set) GPIO.out_w1ts = set;
    if (clr) GPIO.out_w1tc = clr;
}

static inline IRAM_ATTR uint32_t rd_2bit(bool tx) {
    return tx ? (fast_rd(GPIO_IN1_REG) & 3U) : ((fast_rd(GPIO_IN_REG) >> RX_W0) & 3U);
}

static inline IRAM_ATTR uint32_t rd_clean(bool tx, uint32_t ph) {
    uint32_t v = rd_2bit(tx);
    if (ph < 1200U) return v;
    uint32_t v2 = rd_2bit(tx), v3 = rd_2bit(tx); /* Loc gai nhieu 3 lan doc cho day dai */
    return (v == v2 && v2 == v3) ? v : 0xFFU;
}

static inline IRAM_ATTR void set_oe(bool tx, bool en) {
    wr_2bit(tx, 0);
    __asm__ __volatile__("memw" ::: "memory");
    if (tx) { if (en) GPIO.enable1_w1ts.val = 3UL;      else GPIO.enable1_w1tc.val = 3UL; }
    else    { if (en) GPIO.enable_w1ts      = RX_MASK0; else GPIO.enable_w1tc      = RX_MASK0; }
    __asm__ __volatile__("memw" ::: "memory");
}

esp_err_t phy_init_pins(gpio_num_t w0, gpio_num_t w1, bool tx) {
    portMUX_INITIALIZE(&s_mux[tx]);
    gpio_config_t c = { .pin_bit_mask = (1ULL << w0) | (1ULL << w1),
                        .mode = GPIO_MODE_INPUT_OUTPUT, .pull_down_en = GPIO_PULLDOWN_ENABLE };
    esp_err_t e = gpio_config(&c); if (e != ESP_OK) return e;
    gpio_set_drive_capability(w0, GPIO_DRIVE_CAP_2);
    gpio_set_drive_capability(w1, GPIO_DRIVE_CAP_2);
    set_oe(tx, false);
    return ESP_OK;
}

void phy_idle(bool tx) { set_oe(tx, false); }

uint32_t phy_frame_us(uint8_t pid, uint16_t plen) {
    const phy_prof_t *pr = &g_profs[pid];
    uint32_t spb = (pr->mod == PHY_DIFF_MAJ5) ? 8U : 4U, tb = HDR_SZ + (plen ? (plen + CRC_SZ) : 0U);
    uint64_t cyc = (uint64_t)(2U * PRE_PULSES + 6U + (plen ? 2U : 0U)) * pr->pre_h + (uint64_t)tb * spb * pr->sym_cyc;
    return (uint32_t)((cyc + CPU_MHZ - 1U) / CPU_MHZ);
}

static IRAM_ATTR __attribute__((optimize("O3")))
uint32_t tx_bytes(bool tx, const phy_prof_t *pr, const uint8_t *b, uint16_t len, uint32_t nt) {
    uint32_t sc = pr->sym_cyc;
    if (pr->mod == PHY_DIFF_MAJ5) {
        for (uint16_t i = 0; i < len; i++) {
            uint32_t v = b[i];
            for (int k = 0; k < 8; k++, v >>= 1, nt += sc) { wait_cyc(nt); wr_2bit(tx, (v & 1U) ? 1U : 2U); }
        }
        return nt;
    }
    if (tx) {
        for (uint16_t i = 0; i < len; i++) {
            uint32_t v = b[i];
            wait_cyc(nt); fast_wr(GPIO_OUT1_REG, v & 3U);        nt += sc;
            wait_cyc(nt); fast_wr(GPIO_OUT1_REG, (v >> 2) & 3U); nt += sc;
            wait_cyc(nt); fast_wr(GPIO_OUT1_REG, (v >> 4) & 3U); nt += sc;
            wait_cyc(nt); fast_wr(GPIO_OUT1_REG, (v >> 6) & 3U); nt += sc;
        }
        return nt;
    }
    for (uint16_t i = 0; i < len; i++) {
        uint32_t v = b[i];
        wait_cyc(nt); wr_2bit(false, v & 3U);        nt += sc;
        wait_cyc(nt); wr_2bit(false, (v >> 2) & 3U); nt += sc;
        wait_cyc(nt); wr_2bit(false, (v >> 4) & 3U); nt += sc;
        wait_cyc(nt); wr_2bit(false, (v >> 6) & 3U); nt += sc;
    }
    return nt;
}

static IRAM_ATTR __attribute__((optimize("O3")))
uint32_t rx_bytes(bool tx, const phy_prof_t *pr, uint8_t *d, uint16_t len, uint32_t nt) {
    uint32_t sc = pr->sym_cyc;
    if (pr->mod == PHY_DIFF_MAJ5) {
        uint32_t st = (sc / 8U < 32U) ? 32U : (sc / 8U);
        for (uint16_t i = 0; i < len; i++) {
            uint32_t b = 0;
            for (int bit = 0; bit < 8; bit++, nt += sc) {
                int32_t sum = 0;
                for (int k = -2; k <= 2; k++) {
                    wait_cyc(nt + (uint32_t)(k * (int32_t)st));
                    uint32_t v = rd_2bit(tx); sum += (v == 1U) ? 1 : (v == 2U ? -1 : 0);
                }
                if (sum > 0) b |= (1U << bit);
            }
            d[i] = (uint8_t)b;
        }
        return nt;
    }
    if (!tx) {
        for (uint16_t i = 0; i < len; i++) {
            wait_cyc(nt); uint32_t b = (fast_rd(GPIO_IN_REG) >> RX_W0) & 3U;        nt += sc;
            wait_cyc(nt);          b |= ((fast_rd(GPIO_IN_REG) >> RX_W0) & 3U) << 2; nt += sc;
            wait_cyc(nt);          b |= ((fast_rd(GPIO_IN_REG) >> RX_W0) & 3U) << 4; nt += sc;
            wait_cyc(nt);          b |= ((fast_rd(GPIO_IN_REG) >> RX_W0) & 3U) << 6; nt += sc;
            d[i] = (uint8_t)b;
        }
        return nt;
    }
    for (uint16_t i = 0; i < len; i++) {
        wait_cyc(nt); uint32_t b = fast_rd(GPIO_IN1_REG) & 3U;        nt += sc;
        wait_cyc(nt);          b |= (fast_rd(GPIO_IN1_REG) & 3U) << 2; nt += sc;
        wait_cyc(nt);          b |= (fast_rd(GPIO_IN1_REG) & 3U) << 4; nt += sc;
        wait_cyc(nt);          b |= (fast_rd(GPIO_IN1_REG) & 3U) << 6; nt += sc;
        d[i] = (uint8_t)b;
    }
    return nt;
}

/* Dong bo Preamble (5 xung 1H) + SFD (1 xung 3H) -> trung binh toi da 4 canh len giam jitter */
static IRAM_ATTR __attribute__((optimize("O3")))
bool rx_lock_sfd(bool tx, uint32_t ph, uint32_t cur, uint32_t *d0) {
    uint32_t rises[8], rcnt = 0, mw = 6U * ph, sfd = 0, tol = (ph / 2U > 60U) ? (ph / 2U) : 60U;
    bool found = false;
    for (uint32_t i = 0; i < PRE_PULSES + 3U; i++) {
        uint32_t dl = esp_cpu_get_cycle_count() + mw;
        while (rd_clean(tx, ph) != 0U) if ((int32_t)(esp_cpu_get_cycle_count() - dl) >= 0) return false;
        uint32_t fall = esp_cpu_get_cycle_count(), w = fall - cur;
        if (w >= 2U * ph && w <= 4U * ph + ph / 2U) { found = true; sfd = cur; break; }
        if (w > 4U * ph + ph / 2U) return false;
        if (rcnt < 8U) rises[rcnt++] = cur;
        dl = fall + mw; uint32_t tp = fall, tn;
        while ((tn = esp_cpu_get_cycle_count()), rd_clean(tx, ph) != 3U) {
            tp = tn; if ((int32_t)(tn - dl) >= 0) return false;
        }
        cur = tp + ((tn - tp) >> 1);
    }
    if (!found) return false;
    int32_t esum = 0; uint32_t valid = 1U, n = (rcnt < 3U) ? rcnt : 3U;
    for (uint32_t k = 1U; k <= n; k++) {
        int32_t d = (int32_t)(rises[rcnt - k] - (sfd - k * 2U * ph));
        if (d >= -(int32_t)tol && d <= (int32_t)tol) { esum += d; valid++; }
    }
    if (valid < 2U) return false;
    *d0 = (sfd + (uint32_t)(esum / (int32_t)valid)) + 4U * ph;
    return true;
}

void IRAM_ATTR phy_send(bool tx, uint8_t pid, const uint8_t *h10, const uint8_t *pl, uint16_t len) {
    const phy_prof_t *pr = &g_profs[pid];
    portENTER_CRITICAL(&s_mux[tx]);
    set_oe(tx, true);
    uint32_t t = esp_cpu_get_cycle_count() + pr->pre_h;
    for (uint32_t i = 0; i < PRE_PULSES; i++) {
        wait_cyc(t); wr_2bit(tx, 3); t += pr->pre_h; wait_cyc(t); wr_2bit(tx, 0); t += pr->pre_h;
    }
    wait_cyc(t); wr_2bit(tx, 3); t += 3U * pr->pre_h; wait_cyc(t); wr_2bit(tx, 0); t += pr->pre_h;
    t = tx_bytes(tx, pr, h10, HDR_SZ, t);
    if (len && pl) { wait_cyc(t); wr_2bit(tx, 0); t += 2U * pr->pre_h; t = tx_bytes(tx, pr, pl, len, t); }
    wait_cyc(t); wr_2bit(tx, 0); wait_cyc(t + pr->pre_h);
    set_oe(tx, false);
    portEXIT_CRITICAL(&s_mux[tx]);
}

int IRAM_ATTR phy_recv(bool tx, uint8_t pid, uint32_t to_us, uint8_t *h10, uint8_t *pl, uint16_t max_pl, uint16_t *out_len) {
    const phy_prof_t *pr = &g_profs[pid];
    int64_t dl = esp_timer_get_time() + (int64_t)to_us;
    if (out_len) *out_len = 0;
    set_oe(tx, false);
    while (true) {
        uint32_t n = 0, tp, tn;
        while (rd_clean(tx, pr->pre_h) != 0U) if ((++n & 63U) == 0 && esp_timer_get_time() >= dl) return -1;
        tp = esp_cpu_get_cycle_count();
        while ((tn = esp_cpu_get_cycle_count()), rd_clean(tx, pr->pre_h) != 3U) {
            tp = tn; if ((++n & 63U) == 0 && esp_timer_get_time() >= dl) return -1;
        }
        portENTER_CRITICAL(&s_mux[tx]);
        uint32_t d0 = 0, r0 = (tn - tp < 120U) ? (tp + ((tn - tp) >> 1)) : tn;
        if (!rx_lock_sfd(tx, pr->pre_h, r0, &d0)) {
            portEXIT_CRITICAL(&s_mux[tx]); if (esp_timer_get_time() >= dl) return -2; continue;
        }
        uint32_t nt = rx_bytes(tx, pr, h10, HDR_SZ, d0 + pr->sym_cyc / 2U);
        uint16_t plen = 0;
        if (!frame_chk_hdr(h10, &plen, max_pl)) { portEXIT_CRITICAL(&s_mux[tx]); return -3; }
        if (plen && pl) rx_bytes(tx, pr, pl, (uint16_t)(plen + CRC_SZ), nt + 2U * pr->pre_h);
        portEXIT_CRITICAL(&s_mux[tx]);
        if (out_len) *out_len = plen;
        return 0;
    }
}
