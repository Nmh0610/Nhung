/* Mo-dun 4: Phia thu (Core 1 — Rx Task): dong bo, chong trung goi, Hot-Plug & khoi tao */
#include "link.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_rom_sys.h"

static const char *TAG = "LINK_RX";

/* Vung RAM doc lap hoan toan cua Core 1 (Rx Task) */
static struct {
    link_state_t st; bool has_sid; uint8_t sid, prof; uint16_t exp_seq;
    uint32_t crc_err; int64_t last_rx, last_yield;
    uint8_t rbuf[MAX_PL + CRC_SZ], pexp[PRB_LEN];
    rx_cb_t cb;
} s_rx;

static void rx_reply(uint8_t rp, uint8_t ap, uint8_t type, uint8_t fl, uint16_t seq, uint8_t sid, bool allow_y) {
    bool y = allow_y && (link_ms() - s_rx.last_yield >= 1500LL);
    hdr_t h; frame_mk_hdr(&h, type, fl | (y ? FL_YIELD : 0U), seq, 0, sid);
    esp_rom_delay_us(link_grd_us(rp, 25U));
    phy_send(false, ap, (const uint8_t *)&h, NULL, 0);
    if (y) { vTaskDelay(pdMS_TO_TICKS(2)); s_rx.last_yield = link_ms(); }
}

static void rx_task(void *arg) {
    (void)arg;
    while (true) {
        uint8_t rp = s_rx.prof, ap = link_ack_prof(rp);
        hdr_t h; uint16_t plen = 0;
        if (phy_recv(false, rp, 30000U, (uint8_t *)&h, s_rx.rbuf, MAX_PL, &plen) != 0) {
            if (s_rx.st != LINK_SEARCH) {
                if (link_ms() - s_rx.last_rx >= 400LL) {
                    ESP_LOGW(TAG, "RX TIMEOUT -> SEARCH");
                    s_rx.st = LINK_SEARCH; s_rx.prof = PROF_BASE; phy_idle(false);
                }
                if (link_ms() - s_rx.last_yield >= 1500LL) { vTaskDelay(pdMS_TO_TICKS(2)); s_rx.last_yield = link_ms(); }
            } else { vTaskDelay(1); s_rx.last_yield = link_ms(); }
            continue;
        }
        s_rx.last_rx = link_ms();

        if (h.type == F_HELLO && plen == 0) {
            bool res = (s_rx.has_sid && s_rx.sid == h.sid);
            if (!res) { s_rx.has_sid = true; s_rx.sid = h.sid; s_rx.exp_seq = h.seq; }
            s_rx.st = LINK_TRAIN; s_rx.prof = PROF_BASE;
            rx_reply(rp, PROF_BASE, F_HACK, res ? 1U : 0U, s_rx.exp_seq, h.sid, false);
        } else if (h.type == F_PROBE && plen == 0 && h.flags < PROF_BASE) {
            uint8_t c = h.flags; rx_reply(rp, ap, F_ACK, 0, h.seq, h.sid, false);
            uint32_t wu = phy_frame_us(c, PRB_LEN) + 6000U;
            for (uint16_t k = 1; k <= 2; k++) {
                hdr_t ph; uint16_t rl = 0;
                if (phy_recv(false, c, wu, (uint8_t *)&ph, s_rx.rbuf, PRB_LEN, &rl) == 0 && ph.type == F_DATA
                    && ph.seq == k && rl == PRB_LEN && frame_unpack_pl(s_rx.rbuf, rl, k)
                    && memcmp(s_rx.rbuf, s_rx.pexp, PRB_LEN) == 0)
                    rx_reply(c, link_ack_prof(c), F_ACK, 0, k, ph.sid, false);
                else break;
            }
            s_rx.last_rx = link_ms();
        } else if (h.type == F_CFG && plen == 0 && h.flags < NUM_PROFS) {
            uint8_t np = h.flags; rx_reply(rp, ap, F_ACK, 0, h.seq, h.sid, false);
            s_rx.prof = np; s_rx.st = LINK_CONN; s_rx.last_rx = link_ms();
        } else if (h.type == F_DATA) {
            if (plen && !frame_unpack_pl(s_rx.rbuf, plen, h.seq)) { s_rx.crc_err++; rx_reply(rp, ap, F_NACK, 0, h.seq, h.sid, false); }
            else if (h.seq == s_rx.exp_seq) {
                s_rx.exp_seq++;
                if (s_rx.cb) s_rx.cb(s_rx.rbuf, plen, (h.flags & FL_START) != 0, (h.flags & FL_END) != 0);
                rx_reply(rp, ap, F_ACK, 0, h.seq, h.sid, true);
            } else rx_reply(rp, ap, (h.seq == (uint16_t)(s_rx.exp_seq - 1U)) ? F_ACK : F_NACK, 0, h.seq, h.sid, true);
        }
    }
}

uint32_t rx_get_crc_err(void) { return s_rx.crc_err; }

esp_err_t link_init(rx_cb_t cb) {
    memset(&s_rx, 0, sizeof(s_rx));
    frame_fill_probe(s_rx.pexp, PRB_LEN);
    esp_err_t e = phy_init_pins(TX_W0, TX_W1, true); if (e != ESP_OK) return e;
    e = phy_init_pins(RX_W0, RX_W1, false);          if (e != ESP_OK) return e;
    tx_init_ctx();
    s_rx.prof = PROF_BASE; s_rx.last_yield = link_ms(); s_rx.cb = cb;
    xTaskCreatePinnedToCore(rx_task, "rx_task", 8192, NULL, 5, NULL, 1);
    vTaskDelay(pdMS_TO_TICKS(20));
    return ESP_OK;
}
