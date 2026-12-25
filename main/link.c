#include "link.h"
#include <string.h>
#include "driver/gpio.h"
#include "soc/gpio_reg.h"
#include "soc/gpio_struct.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_cpu.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_random.h"
#include "esp_rom_sys.h"
#include "esp_rom_crc.h"

static const char *TAG = "LINK";

/* 2 day GPIO vat ly: W0 (32<->25), W1 (33<->26) & cac hang so giao thuc */
#define TX_W0    GPIO_NUM_32
#define TX_W1    GPIO_NUM_33
#define RX_W0    GPIO_NUM_25
#define RX_W1    GPIO_NUM_26
#define RX_MASK0 ((1UL << RX_W0) | (1UL << RX_W1))

enum { CPU_MHZ = 240, PRE_PULSES = 5, NUM_PROFS = 5, PROF_BASE = 4, MAX_PL = 8192, HDR_SZ = 10, CRC_SZ = 4, PRB_LEN = 128 };
enum { PHY_2BIT_PAR = 0, PHY_DIFF_MAJ5 = 1 };
enum { F_HELLO = 1, F_HACK = 2, F_PROBE = 3, F_CFG = 4, F_DATA = 5, F_ACK = 6, F_NACK = 7 };
enum { FL_START = 1, FL_END = 2, FL_YIELD = 4 };

typedef struct { const char *name; uint8_t mod; uint16_t max_pl; uint32_t sym_cyc, pre_h; } phy_prof_t;
static const phy_prof_t s_profs[NUM_PROFS] = {
    { "P0_6M_PAR",    PHY_2BIT_PAR,  8192,   81,  243 },
    { "P1_3M_PAR",    PHY_2BIT_PAR,  4096,  162,  243 },
    { "P2_1M_PAR",    PHY_2BIT_PAR,  1024,  480,  480 },
    { "P3_200K_DIFF", PHY_DIFF_MAJ5,  256, 1200, 1200 },
    { "P4_25K_BASE",  PHY_DIFF_MAJ5,   64, 9600, 4800 },
};

/* Khung dieu khien: 10B Header (CRC-8); khung DATA: 10B Header + Payload XOR + CRC-32 */
typedef struct __attribute__((packed)) {
    uint8_t s0, s1, type, flags; uint16_t seq, plen; uint8_t sid, crc8;
} hdr_t;
_Static_assert(sizeof(hdr_t) == HDR_SZ, "10B");

/* 2 vung RAM doc lap hoan toan: s_tx (Core 0) & s_rx (Core 1), chi giao tiep qua 2 day GPIO */
static portMUX_TYPE s_mux[2];
static struct {
    link_state_t st; uint8_t sid, prof; uint16_t seq;
    uint32_t to_cnt, retry, drop, recov, down, up;
    int64_t last_yield, last_up;
    uint8_t wbuf[MAX_PL + CRC_SZ], pbuf[PRB_LEN];
} s_tx;
static struct {
    link_state_t st; bool has_sid; uint8_t sid, prof; uint16_t exp_seq;
    uint32_t crc_err; int64_t last_rx, last_yield;
    uint8_t rbuf[MAX_PL + CRC_SZ], pexp[PRB_LEN];
    rx_cb_t cb;
} s_rx;
static const DRAM_ATTR uint8_t s_key[16] = {
    0x9B,0x4E,0xD2,0x75,0x1C,0xE8,0x63,0xA9,0x3D,0xF1,0x54,0x8A,0x26,0xC7,0x0F,0xB3
};

static inline int64_t  ms_now(void) { return esp_timer_get_time() / 1000LL; }
static inline uint8_t  ack_of(uint8_t p) { return (p < PROF_BASE) ? (uint8_t)(p + 1U) : PROF_BASE; }
static inline uint32_t grd_us(uint8_t p, uint32_t b) { return b + (s_profs[p].sym_cyc + CPU_MHZ - 1U) / CPU_MHZ; }
static inline IRAM_ATTR void wait_cyc(uint32_t t) { while ((int32_t)(esp_cpu_get_cycle_count() - t) < 0) {} }

/* ==================== 1. TANG VAT LY (PHY — GPIO & DONG BO) ==================== */
static inline IRAM_ATTR void wr_2bit(bool tx, uint32_t s) {
    if (tx) { REG_WRITE(GPIO_OUT1_REG, s & 3U); return; }
    uint32_t set = (s & 3U) << RX_W0; GPIO.out_w1ts = set; GPIO.out_w1tc = RX_MASK0 & ~set;
}
static inline IRAM_ATTR uint32_t rd_2bit(bool tx) {
    return tx ? (REG_READ(GPIO_IN1_REG) & 3U) : ((REG_READ(GPIO_IN_REG) >> RX_W0) & 3U);
}
static inline IRAM_ATTR uint32_t rd_clean(bool tx, uint32_t ph) {
    uint32_t v = rd_2bit(tx);
    if (ph < 1200U) return v;
    uint32_t v2 = rd_2bit(tx), v3 = rd_2bit(tx); /* Loc gai nhieu 3 lan doc cho day dai */
    return (v == v2 && v2 == v3) ? v : 0xFFU;
}
static inline IRAM_ATTR void set_oe(bool tx, bool en) {
    wr_2bit(tx, 0);
    if (tx) { if (en) GPIO.enable1_w1ts.val = 3UL;      else GPIO.enable1_w1tc.val = 3UL; }
    else    { if (en) GPIO.enable_w1ts      = RX_MASK0; else GPIO.enable_w1tc      = RX_MASK0; }
}

static uint32_t frame_us(uint8_t pid, uint16_t plen) {
    const phy_prof_t *pr = &s_profs[pid];
    uint32_t spb = (pr->mod == PHY_DIFF_MAJ5) ? 8U : 4U, tb = HDR_SZ + (plen ? (plen + CRC_SZ) : 0U);
    uint64_t cyc = (uint64_t)(2U * PRE_PULSES + 6U + (plen ? 2U : 0U)) * pr->pre_h + (uint64_t)tb * spb * pr->sym_cyc;
    return (uint32_t)((cyc + CPU_MHZ - 1U) / CPU_MHZ);
}

static IRAM_ATTR __attribute__((optimize("O3")))
uint32_t tx_bytes(bool tx, const phy_prof_t *pr, const uint8_t *b, uint16_t len, uint32_t nt) {
    uint32_t sc = pr->sym_cyc;
    for (uint16_t i = 0; i < len; i++) {
        uint32_t v = b[i];
        if (pr->mod == PHY_DIFF_MAJ5)
            for (int k = 0; k < 8; k++, v >>= 1, nt += sc) { wait_cyc(nt); wr_2bit(tx, (v & 1U) ? 1U : 2U); }
        else
            for (int k = 0; k < 4; k++, v >>= 2, nt += sc) { wait_cyc(nt); wr_2bit(tx, v & 3U); }
    }
    return nt;
}

static IRAM_ATTR __attribute__((optimize("O3")))
uint32_t rx_bytes(bool tx, const phy_prof_t *pr, uint8_t *d, uint16_t len, uint32_t nt) {
    uint32_t sc = pr->sym_cyc, st = (sc / 8U < 32U) ? 32U : (sc / 8U);
    for (uint16_t i = 0; i < len; i++) {
        uint32_t b = 0;
        if (pr->mod == PHY_DIFF_MAJ5) {
            for (int bit = 0; bit < 8; bit++, nt += sc) {
                int32_t sum = 0;
                for (int k = -2; k <= 2; k++) {
                    wait_cyc(nt + (uint32_t)(k * (int32_t)st));
                    uint32_t v = rd_2bit(tx); sum += (v == 1U) ? 1 : (v == 2U ? -1 : 0);
                }
                if (sum > 0) b |= (1U << bit);
            }
        } else for (int k = 0; k < 8; k += 2, nt += sc) { wait_cyc(nt); b |= rd_2bit(tx) << k; }
        d[i] = (uint8_t)b;
    }
    return nt;
}

/* Dong bo Preamble (5 xung 1H) + SFD (1 xung 3H) -> canh trung diem canh len/xuong */
static IRAM_ATTR bool rx_lock_sfd(bool tx, uint32_t ph, uint32_t cur, uint32_t *d0) {
    uint32_t mw = 6U * ph, pre_ok = 0;
    for (uint32_t i = 0; i < PRE_PULSES + 3U; i++) {
        uint32_t dl = esp_cpu_get_cycle_count() + mw;
        while (rd_clean(tx, ph) != 0U) if ((int32_t)(esp_cpu_get_cycle_count() - dl) >= 0) return false;
        uint32_t fall = esp_cpu_get_cycle_count(), w = fall - cur;
        if (w >= 2U * ph && w <= 4U * ph + ph / 2U) {
            if (pre_ok < 2U) return false;
            *d0 = cur + 4U * ph + (uint32_t)((int32_t)(w - 3U * ph) / 2);
            return true;
        }
        if (w > 4U * ph + ph / 2U) return false;
        if (w >= ph / 2U) pre_ok++;
        dl = fall + mw; uint32_t tp = fall, tn;
        while ((tn = esp_cpu_get_cycle_count()), rd_clean(tx, ph) != 3U) { tp = tn; if ((int32_t)(tn - dl) >= 0) return false; }
        cur = tp + ((tn - tp) >> 1);
    }
    return false;
}

static bool IRAM_ATTR chk_hdr(const uint8_t *h, uint16_t *plen, uint16_t max_pl) {
    if (h[0] != 0xA5 || h[1] != 0x5A || esp_rom_crc8_be(0, h, HDR_SZ - 1U) != h[HDR_SZ - 1U]) return false;
    uint16_t l = (uint16_t)h[6] | ((uint16_t)h[7] << 8);
    if (l > max_pl) return false;
    *plen = l; return true;
}

static void IRAM_ATTR phy_send(bool tx, uint8_t pid, const uint8_t *h10, const uint8_t *pl, uint16_t len) {
    const phy_prof_t *pr = &s_profs[pid];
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

static int IRAM_ATTR phy_recv(bool tx, uint8_t pid, uint32_t to_us, uint8_t *h10, uint8_t *pl, uint16_t max_pl, uint16_t *out_len) {
    const phy_prof_t *pr = &s_profs[pid];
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
        if (!rx_lock_sfd(tx, pr->pre_h, r0, &d0)) { portEXIT_CRITICAL(&s_mux[tx]); if (esp_timer_get_time() >= dl) return -2; continue; }
        uint32_t nt = rx_bytes(tx, pr, h10, HDR_SZ, d0 + pr->sym_cyc / 2U);
        uint16_t plen = 0;
        if (!chk_hdr(h10, &plen, max_pl)) { portEXIT_CRITICAL(&s_mux[tx]); return -3; }
        if (plen && pl) rx_bytes(tx, pr, pl, (uint16_t)(plen + CRC_SZ), nt + 2U * pr->pre_h);
        portEXIT_CRITICAL(&s_mux[tx]);
        if (out_len) *out_len = plen;
        return 0;
    }
}

/* ==================== 2. DONG KHUNG, XAO TRON XOR & ROM CRC ==================== */
static void xor_buf(uint8_t *d, const uint8_t *s, size_t n, uint16_t seq) {
    uint32_t off = ((uint32_t)seq * 5U) & 15U;
    for (size_t i = 0; i < n; i++) d[i] = s[i] ^ s_key[(off + i) & 15U];
}
static void mk_hdr(hdr_t *h, uint8_t type, uint8_t fl, uint16_t seq, uint16_t plen, uint8_t sid) {
    *h = (hdr_t){ 0xA5, 0x5A, type, fl, seq, plen, sid, 0 };
    h->crc8 = esp_rom_crc8_be(0, (const uint8_t *)h, HDR_SZ - 1U);
}
static bool unpack_pl(uint8_t *buf, uint16_t plen, uint16_t seq) {
    if (!plen) return true;
    uint32_t rx = 0; memcpy(&rx, buf + plen, CRC_SZ);
    if (rx != esp_rom_crc32_le(0, buf, plen)) return false;
    xor_buf(buf, buf, plen, seq); return true;
}

/* ==================== 3. PHIA PHAT (Core 0 — Tx Task) ==================== */
static bool tx_xchg(uint8_t tp, uint8_t ap, uint8_t type, uint8_t fl, uint16_t seq,
                    const uint8_t *pl, uint16_t plen, hdr_t *rh, uint32_t ex) {
    hdr_t h; mk_hdr(&h, type, fl, seq, plen, s_tx.sid);
    if (plen && pl) {
        xor_buf(s_tx.wbuf, pl, plen, seq);
        uint32_t c = esp_rom_crc32_le(0, s_tx.wbuf, plen); memcpy(s_tx.wbuf + plen, &c, CRC_SZ);
    }
    phy_send(true, tp, (const uint8_t *)&h, plen ? s_tx.wbuf : NULL, plen ? (uint16_t)(plen + CRC_SZ) : 0U);
    uint32_t w = frame_us(ap, 0) + grd_us(tp, 25U) + 4000U + ex;
    if (phy_recv(true, ap, w, (uint8_t *)rh, NULL, 0, NULL) != 0) return false;
    esp_rom_delay_us(grd_us(ap, 20U));
    return true;
}

static bool tx_probe(uint8_t c) {
    hdr_t rh;
    if (!tx_xchg(s_tx.prof, ack_of(s_tx.prof), F_PROBE, c, s_tx.seq, NULL, 0, &rh, 2000U) || rh.type != F_ACK) return false;
    esp_rom_delay_us(200);
    int ok = 0;
    for (uint16_t k = 1; k <= 2; k++) {
        if (tx_xchg(c, ack_of(c), F_DATA, 0, k, s_tx.pbuf, PRB_LEN, &rh, 0) && rh.type == F_ACK && rh.seq == k) ok++;
        else break;
    }
    set_oe(true, false);
    esp_rom_delay_us((ok == 2) ? 250U : (frame_us(c, PRB_LEN) + 8000U));
    ESP_LOGI(TAG, "  Probe %-12s -> %s (%d/2)", s_profs[c].name, ok == 2 ? "PASS" : "FAIL", ok);
    return ok == 2;
}

static bool tx_set_cfg(uint8_t np) {
    hdr_t rh;
    for (int i = 0; i < 2; i++) {
        if (tx_xchg(s_tx.prof, ack_of(s_tx.prof), F_CFG, np, s_tx.seq, NULL, 0, &rh, 2000U) && rh.type == F_ACK)
            { s_tx.prof = np; esp_rom_delay_us(200); return true; }
        esp_rom_delay_us(400);
    }
    return false;
}

static void tx_drop(const char *why) {
    if (s_tx.st != LINK_SEARCH) { s_tx.drop++; ESP_LOGW(TAG, "LINK DOWN (%s) -> SEARCH", why); }
    s_tx.st = LINK_SEARCH; s_tx.prof = PROF_BASE; s_tx.to_cnt = 0; set_oe(true, false);
}

static bool tx_connect(void) {
    hdr_t rh;
    if (!tx_xchg(PROF_BASE, PROF_BASE, F_HELLO, 0, s_tx.seq, NULL, 0, &rh, 8000U) || rh.type != F_HACK) return false;
    if (rh.flags & 1U) { s_tx.seq = rh.seq; s_tx.recov++; ESP_LOGI(TAG, "LINK RECOVERED (seq=%u)", s_tx.seq); }
    else               { ESP_LOGI(TAG, "LINK DISCOVERED (seq=%u)", s_tx.seq); }
    s_tx.st = LINK_TRAIN; s_tx.prof = PROF_BASE; s_tx.to_cnt = 0;
    int64_t t0 = esp_timer_get_time();
    uint8_t best = PROF_BASE;
    for (uint8_t c = 0; c < PROF_BASE; c++) if (tx_probe(c)) { best = c; break; }
    if (!tx_set_cfg(best)) { tx_drop("CFG fail"); return false; }
    ESP_LOGI(TAG, "Training %lld ms -> %s", (long long)((esp_timer_get_time() - t0) / 1000LL), s_profs[best].name);
    s_tx.st = LINK_CONN; s_tx.last_up = ms_now();
    return true;
}

void link_wait(void) { while (s_tx.st != LINK_CONN) if (!tx_connect()) vTaskDelay(pdMS_TO_TICKS(50)); }

esp_err_t link_send(const uint8_t *data, size_t total, uint32_t to_ms) {
    int64_t dl = ms_now() + (int64_t)to_ms;
    size_t off = 0; bool first = true, pend = false; uint16_t pseq = 0, pchk = 0;
    do {
        if (ms_now() >= dl) return ESP_ERR_TIMEOUT;
        while (s_tx.st != LINK_CONN) { if (ms_now() >= dl) return ESP_ERR_TIMEOUT; if (!tx_connect()) vTaskDelay(pdMS_TO_TICKS(40)); }
        if (pend && s_tx.seq == (uint16_t)(pseq + 1U)) { off += pchk; first = false; pend = false; continue; }

        size_t rem = total - off;
        uint16_t chk = (rem > s_profs[s_tx.prof].max_pl) ? s_profs[s_tx.prof].max_pl : (uint16_t)rem;
        uint8_t fl = (first ? FL_START : 0U) | ((off + chk >= total) ? FL_END : 0U);
        uint16_t seq = s_tx.seq; pend = true; pseq = seq; pchk = chk;

        bool acked = false; uint32_t tries = 0;
        while (!acked && s_tx.st == LINK_CONN) {
            if (ms_now() >= dl) return ESP_ERR_TIMEOUT;
            if (tries) s_tx.retry++;
            hdr_t rh;
            bool got = tx_xchg(s_tx.prof, ack_of(s_tx.prof), F_DATA, fl, seq, chk ? data + off : NULL, chk, &rh, 1500U);
            if (got) s_tx.to_cnt = 0;
            if (got && rh.type == F_ACK && rh.seq == seq) {
                acked = true; s_tx.seq = (uint16_t)(seq + 1U);
                if (rh.flags & FL_YIELD) { vTaskDelay(pdMS_TO_TICKS(3)); s_tx.last_yield = ms_now(); }
            } else if (!got && ++s_tx.to_cnt >= 5U) { tx_drop("5 ACK timeouts"); vTaskDelay(pdMS_TO_TICKS(40)); break; }
            else if (++tries >= 2U && s_tx.prof < PROF_BASE) {
                s_tx.last_up = ms_now();
                if (chk <= s_profs[s_tx.prof + 1].max_pl && tx_set_cfg((uint8_t)(s_tx.prof + 1U))) { s_tx.down++; tries = 0; }
                else { tx_drop("step-down"); break; }
            } else if (tries >= 6U) { tx_drop("max retries"); break; }
            else esp_rom_delay_us(300);
        }
        if (acked) { off += chk; first = false; pend = false; }
        if (ms_now() - s_tx.last_yield >= 2000LL) { vTaskDelay(pdMS_TO_TICKS(2)); s_tx.last_yield = ms_now(); }
    } while (off < total);

    if (s_tx.st == LINK_CONN && s_tx.prof > 0 && ms_now() - s_tx.last_up >= 15000LL) {
        s_tx.last_up = ms_now();
        uint8_t up = (uint8_t)(s_tx.prof - 1U);
        if (tx_probe(up)) { if (tx_set_cfg(up)) s_tx.up++; else tx_drop("step-up CFG"); }
    }
    return ESP_OK;
}

/* ==================== 4. PHIA THU (Core 1 — Rx Task) ==================== */
static void rx_reply(uint8_t rp, uint8_t ap, uint8_t type, uint8_t fl, uint16_t seq, uint8_t sid, bool allow_y) {
    bool y = allow_y && (ms_now() - s_rx.last_yield >= 1500LL);
    hdr_t h; mk_hdr(&h, type, fl | (y ? FL_YIELD : 0U), seq, 0, sid);
    esp_rom_delay_us(grd_us(rp, 25U));
    phy_send(false, ap, (const uint8_t *)&h, NULL, 0);
    if (y) { vTaskDelay(pdMS_TO_TICKS(2)); s_rx.last_yield = ms_now(); }
}

static void rx_task(void *arg) {
    (void)arg;
    while (true) {
        uint8_t rp = s_rx.prof, ap = ack_of(rp);
        hdr_t h; uint16_t plen = 0;
        if (phy_recv(false, rp, 30000U, (uint8_t *)&h, s_rx.rbuf, MAX_PL, &plen) != 0) {
            if (s_rx.st != LINK_SEARCH) {
                if (ms_now() - s_rx.last_rx >= 400LL) {
                    ESP_LOGW(TAG, "RX TIMEOUT -> SEARCH");
                    s_rx.st = LINK_SEARCH; s_rx.prof = PROF_BASE; set_oe(false, false);
                }
                if (ms_now() - s_rx.last_yield >= 1500LL) { vTaskDelay(pdMS_TO_TICKS(2)); s_rx.last_yield = ms_now(); }
            } else { vTaskDelay(1); s_rx.last_yield = ms_now(); }
            continue;
        }
        s_rx.last_rx = ms_now();

        if (h.type == F_HELLO && plen == 0) {
            bool res = (s_rx.has_sid && s_rx.sid == h.sid);
            if (!res) { s_rx.has_sid = true; s_rx.sid = h.sid; s_rx.exp_seq = h.seq; }
            s_rx.st = LINK_TRAIN; s_rx.prof = PROF_BASE;
            rx_reply(rp, PROF_BASE, F_HACK, res ? 1U : 0U, s_rx.exp_seq, h.sid, false);
        } else if (h.type == F_PROBE && plen == 0 && h.flags < PROF_BASE) {
            uint8_t c = h.flags; rx_reply(rp, ap, F_ACK, 0, h.seq, h.sid, false);
            uint32_t wu = frame_us(c, PRB_LEN) + 6000U;
            for (uint16_t k = 1; k <= 2; k++) {
                hdr_t ph; uint16_t rl = 0;
                if (phy_recv(false, c, wu, (uint8_t *)&ph, s_rx.rbuf, PRB_LEN, &rl) == 0 && ph.type == F_DATA
                    && ph.seq == k && rl == PRB_LEN && unpack_pl(s_rx.rbuf, rl, k) && memcmp(s_rx.rbuf, s_rx.pexp, PRB_LEN) == 0)
                    rx_reply(c, ack_of(c), F_ACK, 0, k, ph.sid, false);
                else break;
            }
            s_rx.last_rx = ms_now();
        } else if (h.type == F_CFG && plen == 0 && h.flags < NUM_PROFS) {
            uint8_t np = h.flags; rx_reply(rp, ap, F_ACK, 0, h.seq, h.sid, false);
            s_rx.prof = np; s_rx.st = LINK_CONN; s_rx.last_rx = ms_now();
        } else if (h.type == F_DATA) {
            if (plen && !unpack_pl(s_rx.rbuf, plen, h.seq)) { s_rx.crc_err++; rx_reply(rp, ap, F_NACK, 0, h.seq, h.sid, false); }
            else if (h.seq == s_rx.exp_seq) {
                s_rx.exp_seq++;
                if (s_rx.cb) s_rx.cb(s_rx.rbuf, plen, (h.flags & FL_START) != 0, (h.flags & FL_END) != 0);
                rx_reply(rp, ap, F_ACK, 0, h.seq, h.sid, true);
            } else rx_reply(rp, ap, (h.seq == (uint16_t)(s_rx.exp_seq - 1U)) ? F_ACK : F_NACK, 0, h.seq, h.sid, true);
        }
    }
}

static esp_err_t init_pins(gpio_num_t w0, gpio_num_t w1, bool tx) {
    portMUX_INITIALIZE(&s_mux[tx]);
    gpio_config_t c = { .pin_bit_mask = (1ULL << w0) | (1ULL << w1), .mode = GPIO_MODE_INPUT_OUTPUT, .pull_down_en = GPIO_PULLDOWN_ENABLE };
    esp_err_t e = gpio_config(&c); if (e != ESP_OK) return e;
    gpio_set_drive_capability(w0, GPIO_DRIVE_CAP_2); gpio_set_drive_capability(w1, GPIO_DRIVE_CAP_2);
    set_oe(tx, false); return ESP_OK;
}

esp_err_t link_init(rx_cb_t cb) {
    memset(&s_tx, 0, sizeof(s_tx)); memset(&s_rx, 0, sizeof(s_rx));
    for (size_t i = 0; i < PRB_LEN; i++) s_tx.pbuf[i] = s_rx.pexp[i] = s_key[i & 15U] ^ (uint8_t)(i * 17U);
    esp_err_t e = init_pins(TX_W0, TX_W1, true); if (e != ESP_OK) return e;
    e = init_pins(RX_W0, RX_W1, false);          if (e != ESP_OK) return e;
    s_tx.prof = s_rx.prof = PROF_BASE; s_tx.sid = (uint8_t)((esp_random() & 0xFEU) | 1U); s_tx.seq = 1U;
    s_tx.last_yield = s_rx.last_yield = s_tx.last_up = ms_now(); s_rx.cb = cb;
    xTaskCreatePinnedToCore(rx_task, "rx_task", 8192, NULL, 5, NULL, 1);
    vTaskDelay(pdMS_TO_TICKS(20)); return ESP_OK;
}

void link_get_info(link_info_t *o) {
    const phy_prof_t *pr = &s_profs[s_tx.prof];
    uint32_t bps = (CPU_MHZ * 1000000U * (pr->mod == PHY_2BIT_PAR ? 2U : 1U)) / pr->sym_cyc;
    *o = (link_info_t){ s_tx.st, pr->name, bps, s_tx.retry, s_rx.crc_err, s_tx.drop, s_tx.recov, s_tx.down, s_tx.up };
}
