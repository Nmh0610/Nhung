/* Mo-dun 3: Phia phat (Core 0 — Tx Task): Training, SAR, ARQ, Step-Down & Step-Up */
#include "link.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_rom_sys.h"

static const char *TAG = "LINK_TX";

/* Vung RAM doc lap hoan toan cua Core 0 (Tx Task) */
static struct {
    link_state_t st; uint8_t sid, prof; uint16_t seq;
    uint32_t to_cnt, retry, drop, recov, down, up;
    int64_t last_yield, last_up;
    uint8_t wbuf[MAX_PL + CRC_SZ], pbuf[PRB_LEN];
} s_tx;

static bool tx_xchg(uint8_t tp, uint8_t ap, uint8_t type, uint8_t fl, uint16_t seq,
                    const uint8_t *pl, uint16_t plen, hdr_t *rh, uint32_t ex) {
    hdr_t h; frame_mk_hdr(&h, type, fl, seq, plen, s_tx.sid);
    if (plen && pl) frame_pack_pl(s_tx.wbuf, pl, plen, seq);
    phy_send(true, tp, (const uint8_t *)&h, plen ? s_tx.wbuf : NULL, plen ? (uint16_t)(plen + CRC_SZ) : 0U);
    uint32_t w = phy_frame_us(ap, 0) + link_grd_us(tp, 25U) + 4000U + ex;
    if (phy_recv(true, ap, w, (uint8_t *)rh, NULL, 0, NULL) != 0) return false;
    esp_rom_delay_us(link_grd_us(ap, 20U));
    return true;
}

static bool tx_probe(uint8_t c) {
    hdr_t rh;
    if (!tx_xchg(s_tx.prof, link_ack_prof(s_tx.prof), F_PROBE, c, s_tx.seq, NULL, 0, &rh, 2000U) || rh.type != F_ACK) return false;
    esp_rom_delay_us(200);
    int ok = 0;
    for (uint16_t k = 1; k <= 2; k++) {
        if (tx_xchg(c, link_ack_prof(c), F_DATA, 0, k, s_tx.pbuf, PRB_LEN, &rh, 0) && rh.type == F_ACK && rh.seq == k) ok++;
        else break;
    }
    phy_idle(true);
    esp_rom_delay_us((ok == 2) ? 250U : (phy_frame_us(c, PRB_LEN) + 8000U));
    ESP_LOGI(TAG, "  Probe %-12s -> %s (%d/2)", g_profs[c].name, ok == 2 ? "PASS" : "FAIL", ok);
    return ok == 2;
}

static bool tx_set_cfg(uint8_t np) {
    hdr_t rh;
    for (int i = 0; i < 2; i++) {
        if (tx_xchg(s_tx.prof, link_ack_prof(s_tx.prof), F_CFG, np, s_tx.seq, NULL, 0, &rh, 2000U) && rh.type == F_ACK)
            { s_tx.prof = np; esp_rom_delay_us(200); return true; }
        esp_rom_delay_us(400);
    }
    return false;
}

static void tx_drop(const char *why) {
    if (s_tx.st != LINK_SEARCH) { s_tx.drop++; ESP_LOGW(TAG, "LINK DOWN (%s) -> SEARCH", why); }
    s_tx.st = LINK_SEARCH; s_tx.prof = PROF_BASE; s_tx.to_cnt = 0; phy_idle(true);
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
    ESP_LOGI(TAG, "Training %lld ms -> %s", (long long)((esp_timer_get_time() - t0) / 1000LL), g_profs[best].name);
    s_tx.st = LINK_CONN; s_tx.last_up = link_ms();
    return true;
}

void tx_init_ctx(void) {
    memset(&s_tx, 0, sizeof(s_tx));
    frame_fill_probe(s_tx.pbuf, PRB_LEN);
    s_tx.prof = PROF_BASE;
    s_tx.sid = (uint8_t)((esp_random() & 0xFEU) | 1U);
    s_tx.seq = 1U;
    s_tx.last_yield = s_tx.last_up = link_ms();
}

void link_wait(void) { while (s_tx.st != LINK_CONN) if (!tx_connect()) vTaskDelay(pdMS_TO_TICKS(50)); }

esp_err_t link_send(const uint8_t *data, size_t total, uint32_t to_ms) {
    int64_t dl = link_ms() + (int64_t)to_ms;
    size_t off = 0; bool first = true, pend = false; uint16_t pseq = 0, pchk = 0;
    do {
        if (link_ms() >= dl) return ESP_ERR_TIMEOUT;
        while (s_tx.st != LINK_CONN) { if (link_ms() >= dl) return ESP_ERR_TIMEOUT; if (!tx_connect()) vTaskDelay(pdMS_TO_TICKS(40)); }
        if (pend && s_tx.seq == (uint16_t)(pseq + 1U)) { off += pchk; first = false; pend = false; continue; }

        size_t rem = total - off;
        uint16_t chk = (rem > g_profs[s_tx.prof].max_pl) ? g_profs[s_tx.prof].max_pl : (uint16_t)rem;
        uint8_t fl = (first ? FL_START : 0U) | ((off + chk >= total) ? FL_END : 0U);
        uint16_t seq = s_tx.seq; pend = true; pseq = seq; pchk = chk;

        bool acked = false; uint32_t tries = 0;
        while (!acked && s_tx.st == LINK_CONN) {
            if (link_ms() >= dl) return ESP_ERR_TIMEOUT;
            if (tries) s_tx.retry++;
            hdr_t rh;
            bool got = tx_xchg(s_tx.prof, link_ack_prof(s_tx.prof), F_DATA, fl, seq, chk ? data + off : NULL, chk, &rh, 1500U);
            if (got) s_tx.to_cnt = 0;
            if (got && rh.type == F_ACK && rh.seq == seq) {
                acked = true; s_tx.seq = (uint16_t)(seq + 1U);
                if (rh.flags & FL_YIELD) { vTaskDelay(pdMS_TO_TICKS(5)); s_tx.last_yield = link_ms(); }
            } else if (!got && ++s_tx.to_cnt >= 5U) { tx_drop("5 ACK timeouts"); vTaskDelay(pdMS_TO_TICKS(40)); break; }
            else if (++tries >= 2U && s_tx.prof < PROF_BASE) {
                s_tx.last_up = link_ms();
                if (chk <= g_profs[s_tx.prof + 1].max_pl && tx_set_cfg((uint8_t)(s_tx.prof + 1U))) { s_tx.down++; tries = 0; }
                else { tx_drop("step-down"); break; }
            } else if (tries >= 6U) { tx_drop("max retries"); break; }
            else esp_rom_delay_us(300);
        }
        if (acked) { off += chk; first = false; pend = false; }
        if (link_ms() - s_tx.last_yield >= 2000LL) { vTaskDelay(pdMS_TO_TICKS(2)); s_tx.last_yield = link_ms(); }
    } while (off < total);

    if (s_tx.st == LINK_CONN && s_tx.prof > 0 && link_ms() - s_tx.last_up >= 15000LL) {
        s_tx.last_up = link_ms();
        uint8_t up = (uint8_t)(s_tx.prof - 1U);
        if (tx_probe(up)) { if (tx_set_cfg(up)) s_tx.up++; else tx_drop("step-up CFG"); }
    }
    return ESP_OK;
}

void link_get_info(link_info_t *o) {
    const phy_prof_t *pr = &g_profs[s_tx.prof];
    uint32_t bps = (CPU_MHZ * 1000000U * (pr->mod == PHY_2BIT_PAR ? 2U : 1U)) / pr->sym_cyc;
    *o = (link_info_t){ s_tx.st, pr->name, bps, s_tx.retry, rx_get_crc_err(), s_tx.drop, s_tx.recov, s_tx.down, s_tx.up };
}
