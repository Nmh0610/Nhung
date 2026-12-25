#include "link_layer.h"
#include "phy_layer.h"

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_random.h"
#include "esp_rom_sys.h"
#include "esp_attr.h"

static const char *TAG_TX = "LINK_TX";
static const char *TAG_RX = "LINK_RX";

/* ============================================================================
 * Dinh dang khung 10 byte, CRC-8 (0x07), CRC-32 IEEE 802.3 & xao tron XOR
 * ============================================================================ */
#define FRAME_SYNC0         (0xA5U)
#define FRAME_SYNC1         (0x5AU)
#define LINK_PROTO_VER      (0x02U)

typedef enum {
    FRAME_HELLO      = 0x01,
    FRAME_HELLO_ACK  = 0x02,
    FRAME_PROBE_REQ  = 0x03,
    FRAME_PROBE_DATA = 0x04,
    FRAME_CFG_SET    = 0x05,
    FRAME_DATA       = 0x10,
    FRAME_ACK        = 0x20,
    FRAME_NACK       = 0x21,
    FRAME_PING       = 0x22,
} frame_type_t;

#define FLAG_MSG_START      (1U << 0)
#define FLAG_MSG_END        (1U << 1)
#define ACK_FLAG_OK         (0x00U)
#define ACK_FLAG_DUP        (0x01U)
#define ACK_FLAG_YIELD      (0x02U)
#define NACK_FLAG_CRC       (0x01U)
#define NACK_FLAG_SEQ       (0x02U)

typedef struct __attribute__((packed)) {
    uint8_t  sync0, sync1;
    uint8_t  type, flags;
    uint16_t seq, payload_len;
    uint8_t  session_id, hdr_crc8;
} frame_hdr_t;
_Static_assert(sizeof(frame_hdr_t) == LINK_FRAME_HDR_SIZE, "Header must be 10 bytes");

typedef struct __attribute__((packed)) { uint8_t ver, rsv;     uint16_t tx_seq;          } pl_hello_t;
typedef struct __attribute__((packed)) { uint8_t ver, resumed; uint16_t rx_expected_seq; } pl_hello_ack_t;
typedef struct __attribute__((packed)) { uint8_t cand_profile, num_frames;               } pl_probe_req_t;
typedef struct __attribute__((packed)) { uint8_t new_profile, rsv;                       } pl_cfg_set_t;

static DRAM_ATTR uint8_t  s_crc8_tab[256];
static DRAM_ATTR uint32_t s_crc32_tab[256];

static const DRAM_ATTR uint8_t s_xor_key[64] = {
    0x9B,0x4E,0xD2,0x75,0x1C,0xE8,0x63,0xA9,0x3D,0xF1,0x54,0x8A,0x26,0xC7,0x0F,0xB3,
    0x7A,0xE2,0x19,0x84,0x5D,0x36,0xCB,0x90,0x47,0xAE,0xF5,0x28,0x61,0xD9,0x0C,0xB6,
    0xE4,0x39,0x8F,0x52,0xC1,0x17,0xAD,0x68,0xF3,0x2C,0x95,0x40,0x7E,0xBA,0x05,0xDF,
    0x23,0x9C,0x67,0xD0,0x4B,0xB8,0x1E,0x85,0x59,0xEA,0x31,0xC4,0x72,0x09,0xF6,0xAD,
};

static void crc_tables_init(void)
{
    for (uint32_t i = 0; i < 256U; i++) {
        uint8_t c8 = (uint8_t)i;
        uint32_t c32 = i;
        for (int b = 0; b < 8; b++) {
            c8  = (c8  & 0x80U) ? (uint8_t)((c8 << 1) ^ 0x07U) : (uint8_t)(c8 << 1);
            c32 = (c32 & 1UL)   ? ((c32 >> 1) ^ 0xEDB88320UL)  : (c32 >> 1);
        }
        s_crc8_tab[i]  = c8;
        s_crc32_tab[i] = c32;
    }
}

static inline IRAM_ATTR uint8_t calc_crc8(const uint8_t *d, size_t len)
{
    uint8_t c = 0;
    for (size_t i = 0; i < len; i++) c = s_crc8_tab[c ^ d[i]];
    return c;
}

static uint32_t IRAM_ATTR calc_crc32(const uint8_t *d, size_t len)
{
    uint32_t c = 0xFFFFFFFFUL;
    for (size_t i = 0; i < len; i++) c = s_crc32_tab[(c ^ d[i]) & 0xFFU] ^ (c >> 8);
    return ~c;
}

static void IRAM_ATTR scramble_xor(uint8_t *dst, const uint8_t *src, size_t len, uint16_t seq)
{
    uint32_t off = ((uint32_t)seq * 7U) & 63U;
    for (size_t i = 0; i < len; i++) dst[i] = src[i] ^ s_xor_key[(off + i) & 63U];
}

static void build_frame(frame_hdr_t *hdr, uint8_t *pl_crc, frame_type_t type, uint8_t flags,
                        uint16_t seq, uint8_t sid, const uint8_t *raw, uint16_t plen, bool scram)
{
    hdr->sync0 = FRAME_SYNC0; hdr->sync1 = FRAME_SYNC1;
    hdr->type  = (uint8_t)type; hdr->flags = flags;
    hdr->seq   = seq; hdr->payload_len = plen; hdr->session_id = sid;
    hdr->hdr_crc8 = calc_crc8((const uint8_t *)hdr, LINK_FRAME_HDR_SIZE - 1U);

    if (plen > 0 && raw && pl_crc) {
        if (scram) scramble_xor(pl_crc, raw, plen, seq);
        else       memcpy(pl_crc, raw, plen);
        uint32_t crc = calc_crc32(pl_crc, plen);
        memcpy(pl_crc + plen, &crc, LINK_FRAME_CRC32_SIZE);
    }
}

static bool verify_payload(uint8_t *pl_crc, uint16_t plen, uint16_t seq, bool scram)
{
    if (plen == 0) return true;
    uint32_t rx_crc = 0;
    memcpy(&rx_crc, pl_crc + plen, LINK_FRAME_CRC32_SIZE);
    if (rx_crc != calc_crc32(pl_crc, plen)) return false;
    if (scram) scramble_xor(pl_crc, pl_crc, plen, seq);
    return true;
}

static bool IRAM_ATTR validate_hdr_iram(const uint8_t *h, uint16_t *out_plen, uint16_t max_plen)
{
    if (h[0] != FRAME_SYNC0 || h[1] != FRAME_SYNC1) return false;
    if (calc_crc8(h, LINK_FRAME_HDR_SIZE - 1U) != h[LINK_FRAME_HDR_SIZE - 1U]) return false;
    uint16_t plen = (uint16_t)h[6] | ((uint16_t)h[7] << 8);
    if (plen > max_plen) return false;
    if (out_plen) *out_plen = plen;
    return true;
}

static void fill_probe_pattern(uint8_t *buf, size_t len)
{
    const uint8_t fix[16] = { 0x55,0xAA,0x33,0xCC,0x0F,0xF0,0x00,0xFF,0xA5,0x5A,0x01,0x80,0x7E,0x81,0xAA,0x55 };
    uint32_t st = 0x13579BDFUL;
    for (size_t i = 0; i < len; i++) {
        if (i < sizeof(fix)) buf[i] = fix[i];
        else { st ^= st << 13; st ^= st >> 17; st ^= st << 5; buf[i] = (uint8_t)st; }
    }
}

/* ============================================================================
 * 2 ngu canh doc lap hoan toan: s_tx (Core 0) & s_rx (Core 1)
 * ============================================================================ */
typedef struct {
    const uint8_t    *data;
    size_t            len;
    uint32_t          timeout_ms;
    SemaphoreHandle_t done_sem;
    esp_err_t         result;
} tx_req_t;

static struct {
    phy_port_t      port;
    link_state_t    state;
    uint8_t         session_id, active_profile, err_win_idx;
    uint16_t        tx_seq;
    uint8_t         err_win[LINK_ADAPT_WIN_SIZE];
    uint32_t        consec_timeouts;
    int64_t         last_act_ms, last_yield_ms;
    uint8_t         wire_buf[LINK_MAX_PAYLOAD_BYTES + LINK_FRAME_CRC32_SIZE];
    uint8_t         ack_buf[64 + LINK_FRAME_CRC32_SIZE];
    uint8_t         probe_buf[LINK_PROBE_PAYLOAD_BYTES];
    QueueHandle_t   app_queue;
    link_tx_stats_t stats;
} s_tx;

static struct {
    phy_port_t        port;
    link_state_t      state;
    bool              session_valid, just_switched_cfg;
    uint8_t           session_id, active_profile;
    uint16_t          expected_seq;
    int64_t           last_rx_ms, last_yield_ms;
    uint8_t           rx_buf[LINK_MAX_PAYLOAD_BYTES + LINK_FRAME_CRC32_SIZE];
    uint8_t           ctrl_buf[64 + LINK_FRAME_CRC32_SIZE];
    uint8_t           probe_exp[LINK_PROBE_PAYLOAD_BYTES];
    link_rx_frag_cb_t rx_cb;
    void             *rx_ctx;
    link_rx_stats_t   stats;
} s_rx;

static inline int64_t  now_ms(void) { return esp_timer_get_time() / 1000LL; }
static inline uint32_t guard_us(const phy_profile_t *p, uint32_t base)
{
    return base + (p->sym_cycles + LINK_CPU_FREQ_MHZ - 1U) / LINK_CPU_FREQ_MHZ;
}

const char *link_state_str(link_state_t st)
{
    if (st == LINK_STATE_SEARCH)    return "SEARCH";
    if (st == LINK_STATE_TRAINING)  return "TRAINING";
    if (st == LINK_STATE_CONNECTED) return "CONNECTED";
    return "UNKNOWN";
}

/* ============================================================================
 * Phia phat (TX Task — Core 0)
 * ============================================================================ */
static bool tx_transact(const phy_profile_t *tx_p, const phy_profile_t *ack_p,
                        frame_type_t type, uint8_t flags, uint16_t seq,
                        const uint8_t *pl, uint16_t plen, bool scram,
                        frame_hdr_t *rep_hdr, uint8_t *rep_pl, uint16_t max_rep, uint32_t extra_us)
{
    frame_hdr_t hdr;
    build_frame(&hdr, s_tx.wire_buf, type, flags, seq, s_tx.session_id, pl, plen, scram);
    uint16_t wlen = (plen > 0) ? (uint16_t)(plen + LINK_FRAME_CRC32_SIZE) : 0U;

    phy_port_set_drive(&s_tx.port, tx_p->drive);
    phy_send_frame(&s_tx.port, tx_p, (const uint8_t *)&hdr, wlen ? s_tx.wire_buf : NULL, wlen);

    uint32_t wait_us = phy_calc_frame_time_us(ack_p, max_rep) + guard_us(tx_p, LINK_TURNAROUND_GUARD_US)
                     + 4000U + extra_us;
    uint16_t rlen = 0;
    if (phy_recv_frame(&s_tx.port, ack_p, wait_us, (uint8_t *)rep_hdr, rep_pl,
                       max_rep, validate_hdr_iram, &rlen) != PHY_OK) {
        return false;
    }
    if (rlen > 0 && !verify_payload(rep_pl, rlen, rep_hdr->seq, false)) return false;

    esp_rom_delay_us(guard_us(ack_p, LINK_POST_ACK_GUARD_US));
    return true;
}

static bool tx_probe_profile(uint8_t cand_id)
{
    const phy_profile_t *cur_p  = link_get_profile(s_tx.active_profile);
    const phy_profile_t *cur_a  = link_get_profile(cur_p->ack_profile_id);
    const phy_profile_t *cand_p = link_get_profile(cand_id);
    const phy_profile_t *cand_a = link_get_profile(cand_p->ack_profile_id);

    pl_probe_req_t req = { .cand_profile = cand_id, .num_frames = LINK_PROBE_NUM_FRAMES };
    frame_hdr_t rep;
    bool req_ok = false;
    for (int i = 0; i < 2 && !req_ok; i++) {
        req_ok = tx_transact(cur_p, cur_a, FRAME_PROBE_REQ, 0, s_tx.tx_seq,
                             (const uint8_t *)&req, sizeof(req), false, &rep, s_tx.ack_buf, 0, 2000U)
              && (rep.type == FRAME_ACK);
        if (!req_ok) esp_rom_delay_us(500);
    }
    if (!req_ok) return false;

    esp_rom_delay_us(200);
    uint16_t plen    = (LINK_PROBE_PAYLOAD_BYTES <= cand_p->max_payload) ? LINK_PROBE_PAYLOAD_BYTES : cand_p->max_payload;
    uint32_t rx_wait = phy_calc_frame_time_us(cand_p, plen) + 6000U;
    uint8_t  ok_cnt  = 0;

    for (uint8_t k = 0; k < LINK_PROBE_NUM_FRAMES; k++) {
        if (tx_transact(cand_p, cand_a, FRAME_PROBE_DATA, 0, (uint16_t)(k + 1U),
                        s_tx.probe_buf, plen, true, &rep, s_tx.ack_buf, 0, 0) &&
            rep.type == FRAME_ACK && rep.seq == (uint16_t)(k + 1U)) {
            ok_cnt++;
        } else {
            break;
        }
    }

    phy_port_set_drive(&s_tx.port, cur_p->drive);
    phy_port_release_bus(&s_tx.port);
    esp_rom_delay_us((ok_cnt == LINK_PROBE_NUM_FRAMES) ? 250U : (rx_wait + 2000U));

    ESP_LOGI(TAG_TX, "  Probe %-12s -> %s (%u/%u OK)", cand_p->name,
             (ok_cnt == LINK_PROBE_NUM_FRAMES) ? "PASS" : "FAIL", ok_cnt, LINK_PROBE_NUM_FRAMES);
    return (ok_cnt == LINK_PROBE_NUM_FRAMES);
}

static bool tx_commit_profile(uint8_t new_id)
{
    const phy_profile_t *cur_p = link_get_profile(s_tx.active_profile);
    const phy_profile_t *cur_a = link_get_profile(cur_p->ack_profile_id);
    pl_cfg_set_t cfg = { .new_profile = new_id, .rsv = 0 };
    frame_hdr_t rep;

    bool ok = false;
    for (int i = 0; i < 2 && !ok; i++) {
        ok = tx_transact(cur_p, cur_a, FRAME_CFG_SET, 0, s_tx.tx_seq,
                         (const uint8_t *)&cfg, sizeof(cfg), false, &rep, s_tx.ack_buf, 0, 2000U)
          && (rep.type == FRAME_ACK);
        if (!ok) esp_rom_delay_us(400);
    }
    if (!ok) return false;

    s_tx.active_profile       = new_id;
    s_tx.stats.active_profile = new_id;
    memset(s_tx.err_win, 0, sizeof(s_tx.err_win));
    s_tx.err_win_idx = 0;

    const phy_profile_t *np = link_get_profile(new_id);
    const phy_profile_t *na = link_get_profile(np->ack_profile_id);
    phy_port_set_drive(&s_tx.port, np->drive);
    esp_rom_delay_us(150);

    for (int i = 0; i < 2; i++) {
        if (tx_transact(np, na, FRAME_PING, 0, s_tx.tx_seq, NULL, 0, false,
                        &rep, s_tx.ack_buf, 0, 1500U) && rep.type == FRAME_ACK) {
            return true;
        }
        esp_rom_delay_us(300);
    }
    return false;
}

static void tx_drop_to_search(const char *reason)
{
    if (s_tx.state != LINK_STATE_SEARCH) {
        s_tx.stats.link_drops++;
        ESP_LOGW(TAG_TX, "LINK DOWN (%s) -> SEARCH on %s", reason, link_get_profile(LINK_PROFILE_BASE)->name);
    }
    s_tx.state = s_tx.stats.state = LINK_STATE_SEARCH;
    s_tx.active_profile = s_tx.stats.active_profile = LINK_PROFILE_BASE;
    s_tx.consec_timeouts = 0;
    phy_port_set_drive(&s_tx.port, link_get_profile(LINK_PROFILE_BASE)->drive);
    phy_port_release_bus(&s_tx.port);
}

static bool tx_do_handshake_and_train(void)
{
    const phy_profile_t *base = link_get_profile(LINK_PROFILE_BASE);
    pl_hello_t hello = { .ver = LINK_PROTO_VER, .rsv = 0, .tx_seq = s_tx.tx_seq };
    frame_hdr_t rep;

    if (!tx_transact(base, base, FRAME_HELLO, 0, s_tx.tx_seq,
                     (const uint8_t *)&hello, sizeof(hello), false,
                     &rep, s_tx.ack_buf, sizeof(pl_hello_ack_t), 8000U) ||
        rep.type != FRAME_HELLO_ACK) {
        return false;
    }

    pl_hello_ack_t hack;
    memcpy(&hack, s_tx.ack_buf, sizeof(hack));
    if (hack.ver != LINK_PROTO_VER) return false;

    if (hack.resumed) {
        s_tx.tx_seq = hack.rx_expected_seq;
        s_tx.stats.link_recoveries++;
        ESP_LOGI(TAG_TX, "LINK RECOVERED on BASE (session=%u, resumed seq=%u)", s_tx.session_id, s_tx.tx_seq);
    } else {
        ESP_LOGI(TAG_TX, "LINK DISCOVERED on BASE (session=%u, start seq=%u)", s_tx.session_id, s_tx.tx_seq);
    }

    s_tx.state = s_tx.stats.state = LINK_STATE_TRAINING;
    s_tx.active_profile = LINK_PROFILE_BASE;
    s_tx.consec_timeouts = 0;
    s_tx.last_act_ms = now_ms();

    int64_t t0 = esp_timer_get_time();
    uint8_t best_p = LINK_PROFILE_BASE;
    for (uint8_t p = LINK_PROFILE_FASTEST; p < LINK_PROFILE_BASE; p++) {
        if (tx_probe_profile(p)) { best_p = p; break; }
    }
    if (!tx_commit_profile(best_p)) {
        tx_drop_to_search("training CFG_SET failed");
        return false;
    }

    const phy_profile_t *cp = link_get_profile(best_p);
    ESP_LOGI(TAG_TX, "Training done in %lld ms -> %s (raw %.2f Mbps, max_pl=%u B)",
             (long long)((esp_timer_get_time() - t0) / 1000LL), cp->name, (double)cp->raw_bps / 1e6, cp->max_payload);
    s_tx.state = s_tx.stats.state = LINK_STATE_CONNECTED;
    return true;
}

static void tx_try_step_down(void)
{
    if (s_tx.active_profile >= LINK_PROFILE_BASE) return;
    uint8_t next_p = (uint8_t)(s_tx.active_profile + 1U);
    ESP_LOGW(TAG_TX, "High error rate -> stepping down to %s", link_get_profile(next_p)->name);
    if (tx_commit_profile(next_p)) s_tx.stats.profile_stepdowns++;
    else                           tx_drop_to_search("step-down CFG_SET failed");
}

static esp_err_t tx_deliver_message(const uint8_t *data, size_t total_len, uint32_t timeout_ms)
{
    int64_t  deadline = now_ms() + (int64_t)timeout_ms;
    size_t   offset   = 0;
    bool     first    = true, pending = false;
    uint16_t pend_seq = 0, pend_chunk = 0;

    do {
        if (now_ms() >= deadline) return ESP_ERR_TIMEOUT;
        while (s_tx.state != LINK_STATE_CONNECTED) {
            if (now_ms() >= deadline) return ESP_ERR_TIMEOUT;
            if (!tx_do_handshake_and_train()) vTaskDelay(pdMS_TO_TICKS(LINK_HELLO_INTERVAL_MS));
        }
        /* Neu vua phuc hoi ket noi va Rx da nhan xong khung dang do -> bo qua dung so byte */
        if (pending && s_tx.tx_seq == (uint16_t)(pend_seq + 1U)) {
            offset += pend_chunk; first = false; pending = false; continue;
        }

        const phy_profile_t *cp = link_get_profile(s_tx.active_profile);
        size_t   rem   = total_len - offset;
        uint16_t chunk = (rem > cp->max_payload) ? cp->max_payload : (uint16_t)rem;
        uint8_t  flags = (first ? FLAG_MSG_START : 0U) | ((offset + chunk >= total_len) ? FLAG_MSG_END : 0U);
        uint16_t seq   = s_tx.tx_seq;
        pending = true; pend_seq = seq; pend_chunk = chunk;

        bool acked = false;
        uint32_t retries = 0;
        while (!acked && s_tx.state == LINK_STATE_CONNECTED) {
            if (now_ms() >= deadline) return ESP_ERR_TIMEOUT;
            cp = link_get_profile(s_tx.active_profile);
            if (chunk > cp->max_payload) { tx_drop_to_search("payload shrink resync"); break; }

            s_tx.stats.frames_sent++;
            if (retries > 0) s_tx.stats.frames_retried++;

            frame_hdr_t rep;
            bool got = tx_transact(cp, link_get_profile(cp->ack_profile_id), FRAME_DATA, flags, seq,
                                   chunk ? (data + offset) : NULL, chunk, true, &rep, s_tx.ack_buf, 0, 1500U);
            s_tx.last_act_ms = now_ms();

            if (got && rep.type == FRAME_ACK && rep.seq == seq) {
                acked = true;
                s_tx.consec_timeouts = 0;
                s_tx.stats.frames_acked++;
                s_tx.tx_seq = (uint16_t)(seq + 1U);
                if (rep.flags & ACK_FLAG_YIELD) { vTaskDelay(pdMS_TO_TICKS(3)); s_tx.last_yield_ms = now_ms(); }

                s_tx.err_win[s_tx.err_win_idx] = (retries > 0) ? 1U : 0U;
                s_tx.err_win_idx = (uint8_t)((s_tx.err_win_idx + 1U) % LINK_ADAPT_WIN_SIZE);
                uint32_t errs = 0;
                for (uint32_t i = 0; i < LINK_ADAPT_WIN_SIZE; i++) errs += s_tx.err_win[i];
                if (errs >= LINK_STEPDOWN_ERR_THRESH) tx_try_step_down();
            } else if (got && rep.type == FRAME_NACK) {
                s_tx.consec_timeouts = 0;
                s_tx.stats.nacks_received++;
                if (++retries >= 3U && s_tx.active_profile < LINK_PROFILE_BASE) {
                    const phy_profile_t *np = link_get_profile((uint8_t)(s_tx.active_profile + 1U));
                    if (chunk <= np->max_payload) { tx_try_step_down(); retries = 0; }
                    else                          { tx_drop_to_search("NACK shrink resync"); break; }
                } else if (retries >= LINK_TX_MAX_RETRIES_FRAME) {
                    tx_drop_to_search("excessive NACKs"); break;
                }
            } else {
                retries++;
                if (++s_tx.consec_timeouts >= LINK_TX_CONSEC_TO_DOWN) {
                    tx_drop_to_search("consecutive ACK timeouts");
                    vTaskDelay(pdMS_TO_TICKS(LINK_HELLO_INTERVAL_MS));
                    break;
                }
                if (retries >= 2U && s_tx.active_profile < LINK_PROFILE_BASE) {
                    const phy_profile_t *np = link_get_profile((uint8_t)(s_tx.active_profile + 1U));
                    if (chunk <= np->max_payload) tx_try_step_down();
                    else { tx_drop_to_search("timeout shrink resync"); break; }
                } else {
                    esp_rom_delay_us(300);
                }
            }
        }
        if (acked) { offset += chunk; first = false; pending = false; }
        if ((now_ms() - s_tx.last_yield_ms) >= 2000LL) { vTaskDelay(pdMS_TO_TICKS(2)); s_tx.last_yield_ms = now_ms(); }
    } while (offset < total_len);

    return ESP_OK;
}

static void link_tx_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG_TX, "Tx Task started on Core %d (W0=GPIO%d, W1=GPIO%d)", xPortGetCoreID(), LINK_TX_W0_GPIO, LINK_TX_W1_GPIO);
    while (true) {
        if (s_tx.state != LINK_STATE_CONNECTED) {
            if (!tx_do_handshake_and_train()) vTaskDelay(pdMS_TO_TICKS(LINK_HELLO_INTERVAL_MS));
            continue;
        }
        tx_req_t *req = NULL;
        if (xQueueReceive(s_tx.app_queue, &req, pdMS_TO_TICKS(80)) == pdTRUE && req) {
            req->result = tx_deliver_message(req->data, req->len, req->timeout_ms);
            xSemaphoreGive(req->done_sem);
        } else if ((now_ms() - s_tx.last_act_ms) >= 100LL) {
            const phy_profile_t *cp = link_get_profile(s_tx.active_profile);
            frame_hdr_t rep;
            bool ok = tx_transact(cp, link_get_profile(cp->ack_profile_id), FRAME_PING, 0,
                                  s_tx.tx_seq, NULL, 0, false, &rep, s_tx.ack_buf, 0, 1500U);
            s_tx.last_act_ms = now_ms();
            if (ok && rep.type == FRAME_ACK) {
                s_tx.consec_timeouts = 0;
                if (rep.flags & ACK_FLAG_YIELD) { vTaskDelay(pdMS_TO_TICKS(3)); s_tx.last_yield_ms = now_ms(); }
            } else if (++s_tx.consec_timeouts >= 3U) {
                tx_drop_to_search("keepalive PING timeout");
            }
        }
    }
}

/* ============================================================================
 * Phia thu (RX Task — Core 1)
 * ============================================================================ */
static void rx_reply(const phy_profile_t *rx_p, const phy_profile_t *ack_p,
                     frame_type_t type, uint8_t flags, uint16_t seq, uint8_t sid,
                     const uint8_t *pl, uint16_t plen)
{
    frame_hdr_t hdr;
    build_frame(&hdr, s_rx.ctrl_buf, type, flags, seq, sid, pl, plen, false);
    uint16_t wlen = (plen > 0) ? (uint16_t)(plen + LINK_FRAME_CRC32_SIZE) : 0U;
    phy_port_set_drive(&s_rx.port, ack_p->drive);
    esp_rom_delay_us(guard_us(rx_p, LINK_TURNAROUND_GUARD_US));
    phy_send_frame(&s_rx.port, ack_p, (const uint8_t *)&hdr, wlen ? s_rx.ctrl_buf : NULL, wlen);
}

static void rx_handle_probe(const frame_hdr_t *hdr, const pl_probe_req_t *req,
                            const phy_profile_t *cur_p, const phy_profile_t *cur_a)
{
    rx_reply(cur_p, cur_a, FRAME_ACK, ACK_FLAG_OK, hdr->seq, hdr->session_id, NULL, 0);
    const phy_profile_t *cp = link_get_profile(req->cand_profile);
    const phy_profile_t *ca = link_get_profile(cp->ack_profile_id);
    uint16_t plen    = (LINK_PROBE_PAYLOAD_BYTES <= cp->max_payload) ? LINK_PROBE_PAYLOAD_BYTES : cp->max_payload;
    uint32_t wait_us = phy_calc_frame_time_us(cp, plen) + 6000U;
    uint8_t  n       = (req->num_frames <= LINK_PROBE_NUM_FRAMES) ? req->num_frames : LINK_PROBE_NUM_FRAMES;

    for (uint8_t k = 0; k < n; k++) {
        frame_hdr_t phdr;
        uint16_t rlen = 0;
        if (phy_recv_frame(&s_rx.port, cp, wait_us, (uint8_t *)&phdr, s_rx.rx_buf, plen,
                           validate_hdr_iram, &rlen) == PHY_OK &&
            phdr.type == FRAME_PROBE_DATA && phdr.seq == (uint16_t)(k + 1U) && rlen == plen &&
            verify_payload(s_rx.rx_buf, rlen, phdr.seq, true) &&
            memcmp(s_rx.rx_buf, s_rx.probe_exp, plen) == 0) {
            rx_reply(cp, ca, FRAME_ACK, ACK_FLAG_OK, phdr.seq, phdr.session_id, NULL, 0);
        } else {
            break;
        }
    }
    s_rx.last_rx_ms = now_ms();
}

static void link_rx_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG_RX, "Rx Task started on Core %d (W0=GPIO%d, W1=GPIO%d)", xPortGetCoreID(), LINK_RX_W0_GPIO, LINK_RX_W1_GPIO);

    while (true) {
        const phy_profile_t *prof = link_get_profile(s_rx.active_profile);
        const phy_profile_t *ackp = link_get_profile(prof->ack_profile_id);
        frame_hdr_t hdr;
        uint16_t plen = 0;

        phy_status_t st = phy_recv_frame(&s_rx.port, prof, 30000U, (uint8_t *)&hdr,
                                         s_rx.rx_buf, LINK_MAX_PAYLOAD_BYTES, validate_hdr_iram, &plen);
        if (st != PHY_OK) {
            if (st == PHY_ERR_HDR_CRC) s_rx.stats.hdr_errors++;
            if (s_rx.state != LINK_STATE_SEARCH) {
                int64_t now = now_ms();
                if ((now - s_rx.last_rx_ms) >= (s_rx.just_switched_cfg ? 100LL : (int64_t)LINK_RX_IDLE_TIMEOUT_MS)) {
                    ESP_LOGW(TAG_RX, "RX LINK TIMEOUT -> SEARCH on %s", link_get_profile(LINK_PROFILE_BASE)->name);
                    s_rx.state = s_rx.stats.state = LINK_STATE_SEARCH;
                    s_rx.active_profile = s_rx.stats.active_profile = LINK_PROFILE_BASE;
                    s_rx.just_switched_cfg = false;
                    phy_port_release_bus(&s_rx.port);
                }
                if ((now - s_rx.last_yield_ms) >= 1500LL) { vTaskDelay(pdMS_TO_TICKS(2)); s_rx.last_yield_ms = now_ms(); }
            } else {
                vTaskDelay(1); s_rx.last_yield_ms = now_ms();
            }
            continue;
        }

        if (plen > 0 && !verify_payload(s_rx.rx_buf, plen, hdr.seq, hdr.type == FRAME_DATA)) {
            s_rx.stats.crc_errors++;
            if (hdr.type == FRAME_DATA) rx_reply(prof, ackp, FRAME_NACK, NACK_FLAG_CRC, hdr.seq, hdr.session_id, NULL, 0);
            continue;
        }

        s_rx.last_rx_ms = now_ms();
        s_rx.just_switched_cfg = false;
        bool need_yield = (s_rx.last_rx_ms - s_rx.last_yield_ms) >= 1500LL;
        uint8_t yflag   = need_yield ? ACK_FLAG_YIELD : 0U;

        switch ((frame_type_t)hdr.type) {
            case FRAME_HELLO:
                if (plen == sizeof(pl_hello_t)) {
                    pl_hello_t h; memcpy(&h, s_rx.rx_buf, sizeof(h));
                    if (h.ver == LINK_PROTO_VER) {
                        bool resumed = (s_rx.session_valid && s_rx.session_id == hdr.session_id);
                        if (!resumed) { s_rx.session_valid = true; s_rx.session_id = hdr.session_id; s_rx.expected_seq = h.tx_seq; }
                        s_rx.state = s_rx.stats.state = LINK_STATE_TRAINING;
                        s_rx.active_profile = s_rx.stats.active_profile = LINK_PROFILE_BASE;
                        pl_hello_ack_t ha = { .ver = LINK_PROTO_VER, .resumed = resumed ? 1U : 0U, .rx_expected_seq = s_rx.expected_seq };
                        rx_reply(prof, link_get_profile(LINK_PROFILE_BASE), FRAME_HELLO_ACK, 0,
                                 hdr.seq, hdr.session_id, (const uint8_t *)&ha, sizeof(ha));
                    }
                }
                break;

            case FRAME_PROBE_REQ:
                if (plen == sizeof(pl_probe_req_t)) {
                    pl_probe_req_t rq; memcpy(&rq, s_rx.rx_buf, sizeof(rq));
                    rx_handle_probe(&hdr, &rq, prof, ackp);
                }
                break;

            case FRAME_CFG_SET:
                if (plen == sizeof(pl_cfg_set_t)) {
                    pl_cfg_set_t cfg; memcpy(&cfg, s_rx.rx_buf, sizeof(cfg));
                    if (cfg.new_profile < LINK_NUM_PROFILES) {
                        rx_reply(prof, ackp, FRAME_ACK, ACK_FLAG_OK, hdr.seq, hdr.session_id, NULL, 0);
                        s_rx.active_profile = s_rx.stats.active_profile = cfg.new_profile;
                        s_rx.state = s_rx.stats.state = LINK_STATE_CONNECTED;
                        s_rx.just_switched_cfg = true;
                        s_rx.last_rx_ms = now_ms();
                    }
                }
                break;

            case FRAME_PING:
                rx_reply(prof, ackp, FRAME_ACK, (uint8_t)(ACK_FLAG_OK | yflag), hdr.seq, hdr.session_id, NULL, 0);
                if (need_yield) { vTaskDelay(pdMS_TO_TICKS(2)); s_rx.last_yield_ms = now_ms(); }
                break;

            case FRAME_DATA:
                if (hdr.seq == s_rx.expected_seq) {
                    s_rx.expected_seq = (uint16_t)(s_rx.expected_seq + 1U);
                    s_rx.stats.frames_received++;
                    if (s_rx.rx_cb) {
                        s_rx.rx_cb(s_rx.rx_buf, plen, (hdr.flags & FLAG_MSG_START) != 0,
                                   (hdr.flags & FLAG_MSG_END) != 0, s_rx.rx_ctx);
                    }
                    rx_reply(prof, ackp, FRAME_ACK, (uint8_t)(ACK_FLAG_OK | yflag), hdr.seq, hdr.session_id, NULL, 0);
                    if (need_yield) { vTaskDelay(pdMS_TO_TICKS(2)); s_rx.last_yield_ms = now_ms(); }
                } else if (hdr.seq == (uint16_t)(s_rx.expected_seq - 1U)) {
                    rx_reply(prof, ackp, FRAME_ACK, (uint8_t)(ACK_FLAG_DUP | yflag), hdr.seq, hdr.session_id, NULL, 0);
                    if (need_yield) { vTaskDelay(pdMS_TO_TICKS(2)); s_rx.last_yield_ms = now_ms(); }
                } else {
                    rx_reply(prof, ackp, FRAME_NACK, NACK_FLAG_SEQ, hdr.seq, hdr.session_id, NULL, 0);
                }
                break;

            default:
                break;
        }
    }
}

/* ============================================================================
 * API Cong khai cho main.c
 * ============================================================================ */
esp_err_t link_system_start(link_rx_frag_cb_t rx_cb, void *rx_user_ctx)
{
    memset(&s_tx, 0, sizeof(s_tx));
    memset(&s_rx, 0, sizeof(s_rx));
    crc_tables_init();

    const phy_profile_t *base = link_get_profile(LINK_PROFILE_BASE);
    esp_err_t err = phy_port_init(&s_tx.port, LINK_TX_W0_GPIO, LINK_TX_W1_GPIO, base->drive);
    if (err != ESP_OK) return err;
    err = phy_port_init(&s_rx.port, LINK_RX_W0_GPIO, LINK_RX_W1_GPIO, base->drive);
    if (err != ESP_OK) return err;

    s_tx.state = s_tx.stats.state = LINK_STATE_SEARCH;
    s_tx.active_profile = s_tx.stats.active_profile = LINK_PROFILE_BASE;
    s_tx.session_id = (uint8_t)((esp_random() & 0xFEU) | 1U);
    s_tx.tx_seq = 1U;
    s_tx.last_yield_ms = now_ms();
    fill_probe_pattern(s_tx.probe_buf, LINK_PROBE_PAYLOAD_BYTES);
    s_tx.app_queue = xQueueCreate(4, sizeof(tx_req_t *));
    if (!s_tx.app_queue) return ESP_ERR_NO_MEM;

    s_rx.state = s_rx.stats.state = LINK_STATE_SEARCH;
    s_rx.active_profile = s_rx.stats.active_profile = LINK_PROFILE_BASE;
    s_rx.last_yield_ms = now_ms();
    s_rx.rx_cb = rx_cb;
    s_rx.rx_ctx = rx_user_ctx;
    fill_probe_pattern(s_rx.probe_exp, LINK_PROBE_PAYLOAD_BYTES);

    if (xTaskCreatePinnedToCore(link_rx_task, "link_rx", LINK_TASK_STACK_SIZE, NULL, LINK_TASK_PRIO, NULL, LINK_RX_TASK_CORE) != pdPASS) return ESP_FAIL;
    vTaskDelay(pdMS_TO_TICKS(20));
    if (xTaskCreatePinnedToCore(link_tx_task, "link_tx", LINK_TASK_STACK_SIZE, NULL, LINK_TASK_PRIO, NULL, LINK_TX_TASK_CORE) != pdPASS) return ESP_FAIL;
    return ESP_OK;
}

bool link_tx_wait_connected(uint32_t timeout_ms)
{
    int64_t dl = now_ms() + (int64_t)timeout_ms;
    while (now_ms() < dl) {
        if (s_tx.state == LINK_STATE_CONNECTED) return true;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return (s_tx.state == LINK_STATE_CONNECTED);
}

esp_err_t link_tx_send_message(const uint8_t *data, size_t len, uint32_t timeout_ms)
{
    if (len > 0 && !data) return ESP_ERR_INVALID_ARG;
    StaticSemaphore_t sem_buf;
    tx_req_t req = { .data = data, .len = len, .timeout_ms = timeout_ms,
                     .done_sem = xSemaphoreCreateBinaryStatic(&sem_buf), .result = ESP_ERR_TIMEOUT };
    tx_req_t *p = &req;
    if (xQueueSend(s_tx.app_queue, &p, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) return ESP_ERR_TIMEOUT;
    xSemaphoreTake(req.done_sem, portMAX_DELAY);
    return req.result;
}

void link_tx_get_stats(link_tx_stats_t *out) { if (out) *out = s_tx.stats; }
void link_rx_get_stats(link_rx_stats_t *out) { if (out) *out = s_rx.stats; }
