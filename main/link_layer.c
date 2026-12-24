#include "link_layer.h"

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_random.h"
#include "esp_rom_sys.h"
#include "phy_layer.h"
#include "framing.h"

static const char *TAG_TX = "LINK_TX";
static const char *TAG_RX = "LINK_RX";

/* Yeu cau gui ban tin tu tang ung dung -> Tx Task (chi trong Core 0) */
typedef struct {
    const uint8_t    *data;
    size_t            len;
    uint32_t          timeout_ms;
    SemaphoreHandle_t done_sem;
    esp_err_t         result;
} tx_app_req_t;

/* ============================================================================
 * 2 ngu canh doc lap hoan toan: s_tx (Core 0) va s_rx (Core 1)
 *   - Moi lien lac giao thuc deu di qua 2 day GPIO vat ly ben ngoai!
 * ============================================================================ */
typedef struct {
    phy_port_t      port;
    link_state_t    state;
    uint8_t         session_id;
    uint16_t        tx_seq;
    uint8_t         active_profile;
    uint8_t         active_phase_pct;

    /* Theo doi tu thich nghi toc do */
    uint8_t         err_window[LINK_ADAPT_WIN_SIZE];
    uint8_t         err_win_idx;
    uint32_t        consec_clean_frames;
    uint32_t        consec_ack_timeouts;
    int64_t         last_probeup_ms;
    int64_t         last_upgrade_ms;
    uint32_t        probeup_interval_ms;
    int64_t         last_tx_activity_ms;
    int64_t         last_yield_ms;

    /* Bo dem cuc bo cua Core 0 (can le 4 byte de XOR + CRC-32 xu ly theo tu 32-bit) */
    uint8_t         wire_payload[LINK_MAX_PAYLOAD_BYTES + LINK_FRAME_CRC32_SIZE] __attribute__((aligned(4)));
    uint8_t         rx_ack_payload[64 + LINK_FRAME_CRC32_SIZE] __attribute__((aligned(4)));
    uint8_t         probe_buf[LINK_PROBE_PAYLOAD_BYTES] __attribute__((aligned(4)));

    QueueHandle_t   app_queue;
    link_tx_stats_t stats;
} link_tx_ctx_t;

typedef struct {
    phy_port_t        port;
    link_state_t      state;
    bool              session_valid;
    uint8_t           session_id;
    uint16_t          expected_seq;
    uint8_t           active_profile;
    int64_t           last_valid_rx_ms;
    int64_t           last_yield_ms;
    bool              just_switched_cfg;

    /* Bo dem cuc bo cua Core 1 (can le 4 byte cho xu ly 32-bit) */
    uint8_t           rx_payload[LINK_MAX_PAYLOAD_BYTES + LINK_FRAME_CRC32_SIZE] __attribute__((aligned(4)));
    uint8_t           tx_ctrl_payload[64 + LINK_FRAME_CRC32_SIZE] __attribute__((aligned(4)));
    uint8_t           probe_expected[LINK_PROBE_PAYLOAD_BYTES] __attribute__((aligned(4)));

    link_rx_frag_cb_t rx_cb;
    void             *rx_user_ctx;
    link_rx_stats_t   stats;
} link_rx_ctx_t;

static link_tx_ctx_t s_tx;
static link_rx_ctx_t s_rx;

/* ============================================================================
 * Cac ham tien ich chung
 * ============================================================================ */
const char *link_state_str(link_state_t st)
{
    switch (st) {
        case LINK_STATE_SEARCH:    return "SEARCH";
        case LINK_STATE_TRAINING:  return "TRAINING";
        case LINK_STATE_CONNECTED: return "CONNECTED";
        default:                   return "UNKNOWN";
    }
}

static inline int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000LL;
}

static inline void delay_us_exact(uint32_t us)
{
    esp_rom_delay_us(us);
}

static inline uint32_t turnaround_guard_us(const phy_profile_t *prev_prof, uint32_t base_us)
{
    uint32_t sym_us = (prev_prof->sym_cycles + LINK_CPU_FREQ_MHZ - 1U) / LINK_CPU_FREQ_MHZ;
    return base_us + sym_us;
}

static void tx_reset_adapt_window(void)
{
    memset(s_tx.err_window, 0, sizeof(s_tx.err_window));
    s_tx.err_win_idx         = 0;
    s_tx.consec_clean_frames = 0;
}

static uint32_t tx_record_frame_outcome(bool had_error)
{
    s_tx.err_window[s_tx.err_win_idx] = had_error ? 1U : 0U;
    s_tx.err_win_idx = (uint8_t)((s_tx.err_win_idx + 1U) % LINK_ADAPT_WIN_SIZE);
    if (had_error) {
        s_tx.consec_clean_frames = 0;
    } else {
        s_tx.consec_clean_frames++;
    }
    uint32_t sum = 0;
    for (uint32_t i = 0; i < LINK_ADAPT_WIN_SIZE; i++) {
        sum += s_tx.err_window[i];
    }
    return sum;
}

/* ============================================================================
 * TX Giao dich co ban: Gui 1 khung va cho goi phan hoi (ACK / NACK / HELLO_ACK)
 * ============================================================================ */
static bool tx_send_and_recv_reply(const phy_profile_t *tx_prof,
                                   const phy_profile_t *ack_prof,
                                   frame_type_t type,
                                   uint8_t flags,
                                   uint16_t seq,
                                   const uint8_t *payload,
                                   uint16_t payload_len,
                                   bool scramble,
                                   link_frame_hdr_t *out_reply_hdr,
                                   uint8_t *out_reply_payload,
                                   uint16_t max_reply_payload,
                                   uint32_t extra_timeout_us)
{
    link_frame_hdr_t hdr;
    framing_build_frame(&hdr, s_tx.wire_payload, type, flags, seq,
                        s_tx.session_id, payload, payload_len, scramble);

    uint16_t wire_len = (payload_len > 0) ? (uint16_t)(payload_len + LINK_FRAME_CRC32_SIZE) : 0U;
    phy_port_set_drive(&s_tx.port, tx_prof->default_drive);
    phy_send_frame(&s_tx.port, tx_prof, (const uint8_t *)&hdr,
                   (wire_len > 0) ? s_tx.wire_payload : NULL, wire_len);

    uint32_t reply_wire_us = phy_calc_frame_time_us(ack_prof, max_reply_payload);
    uint32_t guard_us      = turnaround_guard_us(tx_prof, LINK_TURNAROUND_GUARD_US);
    uint32_t wait_us       = reply_wire_us + guard_us + 4000U + extra_timeout_us;

    uint16_t rep_plen = 0;
    phy_status_t st = phy_recv_frame(&s_tx.port, ack_prof, wait_us,
                                     (uint8_t *)out_reply_hdr,
                                     out_reply_payload,
                                     max_reply_payload,
                                     framing_validate_hdr_iram,
                                     &rep_plen);
    if (st != PHY_OK) {
        return false;
    }
    if (rep_plen > 0) {
        if (!framing_verify_and_extract_payload(out_reply_payload, rep_plen,
                                                out_reply_hdr->seq, false)) {
            return false;
        }
    }

    delay_us_exact(turnaround_guard_us(ack_prof, LINK_POST_ACK_GUARD_US));
    return true;
}

/* 3 diem pha quet do mo mat khi Probe: 40%, 50%, 60% chu ky symbol */
static const uint8_t s_probe_phases[LINK_PROBE_NUM_FRAMES] = { 40U, 50U, 60U };

/* ============================================================================
 * TX Do thu 1 bac toc do: Gui 3 khung mau 256B quet 3 pha (35%, 50%, 65%)
 *   - Chon pha lay mau nam giua vung an toan (42%, 50% hoac 58%)
 *   - Yeu cau it nhat 2 diem pha lien tiep sach loi -> do mo mat >= 15%
 * ============================================================================ */
static bool tx_probe_profile(uint8_t cand_profile, uint8_t *out_best_phase)
{
    const phy_profile_t *cur_prof  = link_get_profile(s_tx.active_profile);
    const phy_profile_t *cur_ack   = link_get_profile(cur_prof->ack_profile_id);
    const phy_profile_t *cand_prof = link_get_profile(cand_profile);
    const phy_profile_t *cand_ack  = link_get_profile(cand_prof->ack_profile_id);

    if (out_best_phase) {
        *out_best_phase = 50U;
    }

    /* Buoc 1: Bao cho Rx chuan bi chuyen tam sang bac cand_profile */
    payload_probe_req_t req = {
        .cand_profile = cand_profile,
        .num_frames   = LINK_PROBE_NUM_FRAMES,
    };

    link_frame_hdr_t ack_hdr;
    bool req_ok = false;
    for (int attempt = 0; attempt < 2; attempt++) {
        if (tx_send_and_recv_reply(cur_prof, cur_ack, FRAME_TYPE_PROBE_REQ, 0,
                                   s_tx.tx_seq, (const uint8_t *)&req, sizeof(req),
                                   false, &ack_hdr, s_tx.rx_ack_payload, 0, 2000U)) {
            if (ack_hdr.type == FRAME_TYPE_ACK) {
                req_ok = true;
                break;
            }
        }
        delay_us_exact(500);
    }
    if (!req_ok) {
        return false;
    }

    /* Buoc 2: Cho 200 us de Rx san sang, roi gui du 3 khung thu tai 3 pha 35/50/65% */
    delay_us_exact(200);
    uint16_t plen = (LINK_PROBE_PAYLOAD_BYTES <= cand_prof->max_payload)
                        ? LINK_PROBE_PAYLOAD_BYTES
                        : cand_prof->max_payload;
    uint32_t rx_frame_wait_us = phy_calc_frame_time_us(cand_prof, plen) + 8500U;

    uint8_t pass_mask = 0;
    for (uint8_t k = 0; k < LINK_PROBE_NUM_FRAMES; k++) {
        bool ok = tx_send_and_recv_reply(cand_prof, cand_ack, FRAME_TYPE_PROBE_DATA, 0,
                                         (uint16_t)(k + 1U), s_tx.probe_buf, plen,
                                         true, &ack_hdr, s_tx.rx_ack_payload, 0, 0U);
        if (ok && ack_hdr.type == FRAME_TYPE_ACK && ack_hdr.seq == (uint16_t)(k + 1U)) {
            pass_mask |= (uint8_t)(1U << k);
        } else if (!ok) {
            /* Khung nay bi truot header/timeout -> doi ngan de Rx kip chuyen sang pha ke tiep */
            delay_us_exact(400);
        }
    }

    phy_port_set_drive(&s_tx.port, cur_prof->default_drive);
    phy_port_release_bus(&s_tx.port);

    uint8_t best_ph = 50U;
    bool passed = false;
    if (pass_mask == 0x07U) {
        passed  = true;
        best_ph = 50U; /* Ca 3 pha 40/50/60% deu sach -> tam 50% */
    } else if (pass_mask == 0x03U) {
        passed  = true;
        best_ph = 45U; /* Pha 40% va 50% sach -> tam 45% */
    } else if (pass_mask == 0x06U) {
        passed  = true;
        best_ph = 55U; /* Pha 50% va 60% sach -> tam 55% */
    }

    if (out_best_phase) {
        *out_best_phase = best_ph;
    }

    if (pass_mask == 0x07U) {
        delay_us_exact(250);
    } else {
        /* Doi vuot qua han timeout cua Rx (8500 us + du phong) de Rx chac chan ve cur_prof */
        delay_us_exact(rx_frame_wait_us + 2000U);
    }

#if CONFIG_LINK_ENABLE_VERBOSE_TRACE
    if (passed) {
        ESP_LOGI(TAG_TX, "  Probe %-12s -> PASS (mask=0x%02X, ph=%u%%)",
                 cand_prof->name, pass_mask, best_ph);
    } else {
        ESP_LOGI(TAG_TX, "  Probe %-12s -> FAIL (mask=0x%02X)", cand_prof->name, pass_mask);
    }
#endif
    return passed;
}

/* ============================================================================
 * TX Dong bo chuyen sang bac toc do moi (CFG_SET + PING xac nhan)
 * ============================================================================ */
static bool tx_commit_profile(uint8_t new_profile, uint8_t phase_pct)
{
    const phy_profile_t *cur_prof = link_get_profile(s_tx.active_profile);
    const phy_profile_t *cur_ack  = link_get_profile(cur_prof->ack_profile_id);

    payload_cfg_set_t cfg = {
        .new_profile      = new_profile,
        .sample_phase_pct = phase_pct,
    };

    link_frame_hdr_t ack_hdr;
    bool ok = false;
    for (int attempt = 0; attempt < 2; attempt++) {
        if (tx_send_and_recv_reply(cur_prof, cur_ack, FRAME_TYPE_CFG_SET, 0,
                                   s_tx.tx_seq, (const uint8_t *)&cfg, sizeof(cfg),
                                   false, &ack_hdr, s_tx.rx_ack_payload, 0, 2000U)) {
            if (ack_hdr.type == FRAME_TYPE_ACK) {
                ok = true;
                break;
            }
        }
        delay_us_exact(400);
    }
    if (!ok) {
        return false;
    }

    /* Chuyen sang bac moi va gui 1 goi PING xac nhan */
    s_tx.active_profile       = new_profile;
    s_tx.active_phase_pct     = phase_pct;
    s_tx.stats.active_profile = new_profile;
    tx_reset_adapt_window();

    const phy_profile_t *new_prof = link_get_profile(new_profile);
    const phy_profile_t *new_ack  = link_get_profile(new_prof->ack_profile_id);
    phy_port_set_drive(&s_tx.port, new_prof->default_drive);
    delay_us_exact(150);

    for (int attempt = 0; attempt < 2; attempt++) {
        if (tx_send_and_recv_reply(new_prof, new_ack, FRAME_TYPE_PING, 0,
                                   s_tx.tx_seq, NULL, 0, false,
                                   &ack_hdr, s_tx.rx_ack_payload, 0, 1500U)) {
            if (ack_hdr.type == FRAME_TYPE_ACK) {
                return true;
            }
        }
        delay_us_exact(300);
    }
    return false;
}

/* ============================================================================
 * TX Huan luyen tu dong (Training): Vong for don gian tu P0 nhanh -> P8 cham
 * ============================================================================ */
static bool tx_run_channel_training(void)
{
    s_tx.state       = LINK_STATE_TRAINING;
    s_tx.stats.state = LINK_STATE_TRAINING;

    int64_t t0 = esp_timer_get_time();
    ESP_LOGI(TAG_TX, "Starting channel training (testing P0..P%u, fallback %s)...",
             (unsigned)(LINK_PROFILE_BASE - 1U), link_get_profile(LINK_PROFILE_BASE)->name);

    uint8_t best_p  = LINK_PROFILE_BASE;
    uint8_t best_ph = 50U;
    for (uint8_t p = LINK_PROFILE_FASTEST; p < LINK_PROFILE_BASE; p++) {
        uint8_t ph = 50U;
        if (tx_probe_profile(p, &ph)) {
            best_p  = p;
            best_ph = ph;
            break; /* Chon bac nhanh nhat dat >= 2 diem pha lien tiep sach loi */
        }
    }

    if (!tx_commit_profile(best_p, best_ph)) {
        ESP_LOGW(TAG_TX, "CFG_SET commit failed on %s; reverting to BASE.",
                 link_get_profile(best_p)->name);
        return false;
    }

    int64_t elapsed_ms = (esp_timer_get_time() - t0) / 1000LL;
    const phy_profile_t *chosen = link_get_profile(best_p);
    ESP_LOGI(TAG_TX, "Training done in %lld ms -> %s (raw %.2f Mbps, max_pl=%u B, ph=%u%%)",
             (long long)elapsed_ms, chosen->name,
             (double)chosen->raw_bps / 1e6, chosen->max_payload, best_ph);

    s_tx.state               = LINK_STATE_CONNECTED;
    s_tx.stats.state         = LINK_STATE_CONNECTED;
    s_tx.last_probeup_ms     = now_ms();
    s_tx.last_upgrade_ms     = 0;
    s_tx.probeup_interval_ms = LINK_PROBEUP_MIN_INTERVAL_MS;
    return true;
}

static void tx_drop_to_search(const char *reason)
{
    if (s_tx.state != LINK_STATE_SEARCH) {
        s_tx.stats.link_drops++;
        ESP_LOGW(TAG_TX, "LINK DOWN (%s) -> dropping to SEARCH on %s",
                 reason, link_get_profile(LINK_PROFILE_BASE)->name);
    }
    s_tx.state                = LINK_STATE_SEARCH;
    s_tx.stats.state          = LINK_STATE_SEARCH;
    s_tx.active_profile       = LINK_PROFILE_BASE;
    s_tx.active_phase_pct     = 50U;
    s_tx.active_phase_pct     = 50U;
    s_tx.stats.active_profile = LINK_PROFILE_BASE;
    s_tx.consec_ack_timeouts  = 0;
    phy_port_set_drive(&s_tx.port, link_get_profile(LINK_PROFILE_BASE)->default_drive);
    phy_port_release_bus(&s_tx.port);
    tx_reset_adapt_window();
}

/* ============================================================================
 * TX Tu thich nghi khi dang truyen: Ha bac (Step-Down) & Len bac (Probe-Up)
 * ============================================================================ */
static void tx_try_step_down(void)
{
    if (s_tx.active_profile >= LINK_PROFILE_BASE) {
        return;
    }
    uint8_t next_p = (uint8_t)(s_tx.active_profile + 1U);
    ESP_LOGW(TAG_TX, "High error rate -> stepping down to %s", link_get_profile(next_p)->name);

    if (tx_commit_profile(next_p, 50U)) {
        s_tx.stats.profile_stepdowns++;
        int64_t t = now_ms();
        /* Gian thoi gian thu len lai (5s -> 10s -> 20s -> 30s) de tranh dao dong */
        if (s_tx.last_upgrade_ms != 0 && (t - s_tx.last_upgrade_ms) < 15000LL) {
            uint32_t next_iv = s_tx.probeup_interval_ms * 2U;
            if (next_iv > 30000U) next_iv = 30000U;
            s_tx.probeup_interval_ms = next_iv;
        } else {
            s_tx.probeup_interval_ms = LINK_PROBEUP_MIN_INTERVAL_MS;
        }
        s_tx.last_probeup_ms = t;
    } else {
        tx_drop_to_search("step-down CFG_SET failed");
    }
}

static void tx_maybe_probe_up(void)
{
    if (s_tx.active_profile == LINK_PROFILE_FASTEST) {
        return;
    }
    int64_t t = now_ms();
    if (s_tx.consec_clean_frames < LINK_PROBEUP_CLEAN_FRAMES ||
        (t - s_tx.last_probeup_ms) < (int64_t)s_tx.probeup_interval_ms) {
        return;
    }

    s_tx.last_probeup_ms = t;
    uint8_t faster_p = (uint8_t)(s_tx.active_profile - 1U);
    uint8_t best_ph  = 50U;
    if (tx_probe_profile(faster_p, &best_ph)) {
        ESP_LOGI(TAG_TX, "Channel improved -> upgrading to %s (ph=%u%%)",
                 link_get_profile(faster_p)->name, best_ph);
        if (tx_commit_profile(faster_p, best_ph)) {
            s_tx.stats.profile_upgrades++;
            s_tx.last_upgrade_ms = now_ms();
        } else {
            tx_drop_to_search("upgrade CFG_SET failed");
        }
    } else {
        s_tx.consec_clean_frames = 0;
        uint32_t next_iv = s_tx.probeup_interval_ms * 2U;
        if (next_iv > 30000U) next_iv = 30000U;
        s_tx.probeup_interval_ms = next_iv;
    }
}

/* ============================================================================
 * TX Bat tay tim ket noi tren P5_25K_BASE (HELLO / HELLO_ACK)
 * ============================================================================ */
static bool tx_do_handshake(void)
{
    const phy_profile_t *base = link_get_profile(LINK_PROFILE_BASE);
    payload_hello_t hello = {
        .proto_ver = LINK_PROTO_VERSION,
        .reserved  = 0,
        .tx_seq    = s_tx.tx_seq,
    };

    link_frame_hdr_t rep_hdr;
    if (!tx_send_and_recv_reply(base, base, FRAME_TYPE_HELLO, 0,
                                s_tx.tx_seq, (const uint8_t *)&hello, sizeof(hello),
                                false, &rep_hdr, s_tx.rx_ack_payload,
                                sizeof(payload_hello_ack_t), 8000U)) {
        return false;
    }
    if (rep_hdr.type != FRAME_TYPE_HELLO_ACK) {
        return false;
    }

    payload_hello_ack_t hack;
    memcpy(&hack, s_tx.rx_ack_payload, sizeof(hack));
    if (hack.proto_ver != LINK_PROTO_VERSION) {
        return false;
    }

    if (hack.resumed) {
        s_tx.tx_seq = hack.rx_expected_seq;
        s_tx.stats.link_recoveries++;
        ESP_LOGI(TAG_TX, "LINK RECOVERED on BASE (session=%u, resumed seq=%u)",
                 s_tx.session_id, s_tx.tx_seq);
    } else {
        ESP_LOGI(TAG_TX, "LINK DISCOVERED on BASE (session=%u, start seq=%u)",
                 s_tx.session_id, s_tx.tx_seq);
    }

    s_tx.active_profile      = LINK_PROFILE_BASE;
    s_tx.consec_ack_timeouts = 0;
    s_tx.last_tx_activity_ms = now_ms();

    if (!tx_run_channel_training()) {
        tx_drop_to_search("training failed");
        return false;
    }
    return true;
}

/* ============================================================================
 * TX Cat khung & Truyen ban tin tin cay (Stop-and-Wait ARQ)
 * ============================================================================ */
static esp_err_t tx_deliver_message(const uint8_t *data, size_t total_len, uint32_t timeout_ms)
{
    int64_t deadline_ms     = now_ms() + (int64_t)timeout_ms;
    size_t  offset          = 0;
    bool    first_frag      = true;
    bool    pending_unacked = false;
    uint16_t pending_seq    = 0;
    uint16_t pending_chunk  = 0;

    do {
        if (now_ms() >= deadline_ms) {
            return ESP_ERR_TIMEOUT;
        }

        while (s_tx.state != LINK_STATE_CONNECTED) {
            if (now_ms() >= deadline_ms) {
                return ESP_ERR_TIMEOUT;
            }
            if (!tx_do_handshake()) {
                vTaskDelay(pdMS_TO_TICKS(LINK_HELLO_INTERVAL_MS));
            }
        }

        /* Neu ket noi vua phuc hoi va Rx da nhan khung truoc do -> bo qua dung so byte da gui */
        if (pending_unacked && s_tx.tx_seq == (uint16_t)(pending_seq + 1U)) {
            offset          += pending_chunk;
            first_frag       = false;
            pending_unacked  = false;
            continue;
        }

        const phy_profile_t *cur_p = link_get_profile(s_tx.active_profile);
        size_t   remaining = total_len - offset;
        uint16_t chunk     = (remaining > cur_p->max_payload) ? cur_p->max_payload : (uint16_t)remaining;

        uint8_t flags = 0;
        if (first_frag)                 flags |= FRAME_FLAG_MSG_START;
        if (offset + chunk >= total_len) flags |= FRAME_FLAG_MSG_END;

        uint16_t this_seq = s_tx.tx_seq;
        pending_unacked   = true;
        pending_seq       = this_seq;
        pending_chunk     = chunk;

        bool acked = false;
        bool ever_timed_out = false;
        uint32_t retries = 0;

        while (!acked) {
            if (now_ms() >= deadline_ms) {
                return ESP_ERR_TIMEOUT;
            }
            if (s_tx.state != LINK_STATE_CONNECTED) {
                break;
            }

            cur_p = link_get_profile(s_tx.active_profile);
            const phy_profile_t *ack_p = link_get_profile(cur_p->ack_profile_id);
            if (chunk > cur_p->max_payload) {
                break; /* Cat lai khung nho hon neu vua ha bac toc do (chi xay ra khi chua ever_timed_out) */
            }

            s_tx.stats.frames_sent++;
            if (retries > 0) {
                s_tx.stats.frames_retried++;
            }

            link_frame_hdr_t rep_hdr;
            bool got = tx_send_and_recv_reply(cur_p, ack_p, FRAME_TYPE_DATA, flags,
                                              this_seq,
                                              (chunk > 0) ? (data + offset) : NULL,
                                              chunk, true,
                                              &rep_hdr, s_tx.rx_ack_payload, 0, 1500U);
            s_tx.last_tx_activity_ms = now_ms();

            if (got && rep_hdr.type == FRAME_TYPE_ACK && rep_hdr.seq == this_seq) {
                acked = true;
                s_tx.consec_ack_timeouts = 0;
                s_tx.stats.frames_acked++;
                s_tx.stats.payload_bytes_acked += chunk;
                s_tx.tx_seq = (uint16_t)(this_seq + 1U);

                if ((rep_hdr.flags & ACK_FLAG_YIELD) != 0U) {
                    vTaskDelay(pdMS_TO_TICKS(3));
                    s_tx.last_yield_ms = now_ms();
                }

                uint32_t win_errs = tx_record_frame_outcome(retries > 0);
                if (win_errs >= LINK_STEPDOWN_ERR_THRESH) {
                    tx_try_step_down();
                } else {
                    tx_maybe_probe_up();
                }
            } else if (got && rep_hdr.type == FRAME_TYPE_NACK) {
                s_tx.consec_ack_timeouts = 0;
                s_tx.stats.nacks_received++;
                retries++;
                if (retries >= 3U && s_tx.active_profile < LINK_PROFILE_BASE) {
                    const phy_profile_t *next_p = link_get_profile((uint8_t)(s_tx.active_profile + 1U));
                    if (!ever_timed_out || chunk <= next_p->max_payload) {
                        tx_try_step_down();
                        if (s_tx.state != LINK_STATE_CONNECTED) break;
                        retries = 0;
                    } else {
                        tx_drop_to_search("NACK step-down after timeout across shrink");
                        break;
                    }
                } else if (retries >= LINK_TX_MAX_RETRIES_FRAME) {
                    tx_drop_to_search("excessive NACKs");
                    break;
                }
            } else {
                ever_timed_out = true;
                s_tx.stats.ack_timeouts++;
                s_tx.consec_ack_timeouts++;
                retries++;

                if (s_tx.consec_ack_timeouts >= LINK_TX_CONSEC_TO_DOWN) {
                    tx_drop_to_search("consecutive ACK timeouts");
                    vTaskDelay(pdMS_TO_TICKS(LINK_HELLO_INTERVAL_MS));
                    break;
                }
                if (retries >= 2U && s_tx.active_profile < LINK_PROFILE_BASE) {
                    const phy_profile_t *next_p = link_get_profile((uint8_t)(s_tx.active_profile + 1U));
                    if (chunk <= next_p->max_payload) {
                        tx_try_step_down();
                        if (s_tx.state != LINK_STATE_CONNECTED) break;
                    } else {
                        /* Khong cat nho chunk khi chua biet Rx da nhan khung cu hay chua -> dong bo lai seq */
                        tx_drop_to_search("ACK timeout across payload shrink");
                        break;
                    }
                } else {
                    delay_us_exact(300);
                }
            }
        }

        if (acked) {
            offset         += chunk;
            first_frag      = false;
            pending_unacked = false;
        }

        if ((now_ms() - s_tx.last_yield_ms) >= 2000LL) {
            vTaskDelay(pdMS_TO_TICKS(2));
            s_tx.last_yield_ms = now_ms();
        }
    } while (offset < total_len);

    return ESP_OK;
}

/* ============================================================================
 * TX Task (chay tren Core 0)
 * ============================================================================ */
static void link_tx_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG_TX, "Tx Task started on Core %d (W0=GPIO%d, W1=GPIO%d)",
             xPortGetCoreID(), LINK_TX_W0_GPIO, LINK_TX_W1_GPIO);

    while (true) {
        if (s_tx.state != LINK_STATE_CONNECTED) {
            if (!tx_do_handshake()) {
                vTaskDelay(pdMS_TO_TICKS(LINK_HELLO_INTERVAL_MS));
                continue;
            }
        }

        tx_app_req_t *req = NULL;
        if (xQueueReceive(s_tx.app_queue, &req, pdMS_TO_TICKS(80)) == pdTRUE && req != NULL) {
            req->result = tx_deliver_message(req->data, req->len, req->timeout_ms);
            xSemaphoreGive(req->done_sem);
        } else if (s_tx.state == LINK_STATE_CONNECTED && (now_ms() - s_tx.last_tx_activity_ms) >= 100) {
            /* Gui goi PING dinh ky khi ranh de phat hien som khi rut day */
            const phy_profile_t *cur_p = link_get_profile(s_tx.active_profile);
            const phy_profile_t *ack_p = link_get_profile(cur_p->ack_profile_id);
            link_frame_hdr_t rep_hdr;
            bool ok = tx_send_and_recv_reply(cur_p, ack_p, FRAME_TYPE_PING, 0,
                                             s_tx.tx_seq, NULL, 0, false,
                                             &rep_hdr, s_tx.rx_ack_payload, 0, 1500U);
            s_tx.last_tx_activity_ms = now_ms();
            if (ok && rep_hdr.type == FRAME_TYPE_ACK) {
                s_tx.consec_ack_timeouts = 0;
                if ((rep_hdr.flags & ACK_FLAG_YIELD) != 0U) {
                    vTaskDelay(pdMS_TO_TICKS(3));
                    s_tx.last_yield_ms = now_ms();
                }
            } else if (++s_tx.consec_ack_timeouts >= 3U) {
                tx_drop_to_search("keepalive PING timeout");
            }
        }
    }
}

/* ============================================================================
 * RX Phan hoi goi dieu khien & Xu ly yeu cau do kenh PROBE_REQ
 * ============================================================================ */
static void rx_send_reply(const phy_profile_t *rx_prof,
                          const phy_profile_t *ack_prof,
                          frame_type_t type,
                          uint8_t flags,
                          uint16_t seq,
                          uint8_t session_id,
                          const uint8_t *payload,
                          uint16_t payload_len)
{
    link_frame_hdr_t hdr;
    framing_build_frame(&hdr, s_rx.tx_ctrl_payload, type, flags, seq,
                        session_id, payload, payload_len, false);

    uint16_t wire_len = (payload_len > 0) ? (uint16_t)(payload_len + LINK_FRAME_CRC32_SIZE) : 0U;
    phy_port_set_drive(&s_rx.port, ack_prof->default_drive);
    delay_us_exact(turnaround_guard_us(rx_prof, LINK_TURNAROUND_GUARD_US));
    phy_send_frame(&s_rx.port, ack_prof, (const uint8_t *)&hdr,
                   (wire_len > 0) ? s_rx.tx_ctrl_payload : NULL, wire_len);
}

static void rx_handle_probe_req(const link_frame_hdr_t *hdr,
                                const payload_probe_req_t *req,
                                const phy_profile_t *cur_prof,
                                const phy_profile_t *cur_ack)
{
    /* Xac nhan PROBE_REQ truoc khi chuyen tam sang cand_profile */
    rx_send_reply(cur_prof, cur_ack, FRAME_TYPE_ACK, ACK_FLAG_OK, hdr->seq, hdr->session_id, NULL, 0);

    const phy_profile_t *cand_prof = link_get_profile(req->cand_profile);
    const phy_profile_t *cand_ack  = link_get_profile(cand_prof->ack_profile_id);
    uint16_t plen = (LINK_PROBE_PAYLOAD_BYTES <= cand_prof->max_payload)
                        ? LINK_PROBE_PAYLOAD_BYTES
                        : cand_prof->max_payload;
    uint32_t wait_us = phy_calc_frame_time_us(cand_prof, plen) + 8500U;
    uint8_t saved_phase = s_rx.port.sample_phase_pct;

    uint8_t nframes = (req->num_frames <= LINK_PROBE_NUM_FRAMES) ? req->num_frames : LINK_PROBE_NUM_FRAMES;
    for (uint8_t k = 0; k < nframes; k++) {
        s_rx.port.sample_phase_pct = s_probe_phases[k];
        link_frame_hdr_t phdr;
        uint16_t rlen = 0;
        phy_status_t st = phy_recv_frame(&s_rx.port, cand_prof, wait_us,
                                         (uint8_t *)&phdr, s_rx.rx_payload, plen,
                                         framing_validate_hdr_iram, &rlen);
        if (st == PHY_OK && phdr.type == FRAME_TYPE_PROBE_DATA &&
            phdr.seq == (uint16_t)(k + 1U) && rlen == plen &&
            framing_verify_and_extract_payload(s_rx.rx_payload, rlen, phdr.seq, true) &&
            memcmp(s_rx.rx_payload, s_rx.probe_expected, plen) == 0) {
            rx_send_reply(cand_prof, cand_ack, FRAME_TYPE_ACK, ACK_FLAG_OK,
                          phdr.seq, phdr.session_id, NULL, 0);
        } else if (st == PHY_OK && phdr.type == FRAME_TYPE_PROBE_DATA) {
            /* Header dung nhung payload/seq sai -> bao NACK ngay de Tx gui tiep pha sau */
            rx_send_reply(cand_prof, cand_ack, FRAME_TYPE_NACK, NACK_FLAG_CRC_ERR,
                          phdr.seq, phdr.session_id, NULL, 0);
        } else if (st == PHY_ERR_HDR_CRC) {
            /* Cho Tx gui het phan than khung loi truoc khi chuyen pha ke tiep */
            delay_us_exact(phy_calc_frame_time_us(cand_prof, plen) + 400U);
        } else {
            break; /* Timeout han -> thoat cua so Probe */
        }
    }
    s_rx.port.sample_phase_pct = saved_phase;
    s_rx.last_valid_rx_ms = now_ms();
}

static void rx_drop_to_search(const char *reason)
{
    if (s_rx.state != LINK_STATE_SEARCH) {
        s_rx.stats.link_timeouts++;
        ESP_LOGW(TAG_RX, "RX LINK TIMEOUT (%s) -> reverting to SEARCH on %s",
                 reason, link_get_profile(LINK_PROFILE_BASE)->name);
    }
    s_rx.state                 = LINK_STATE_SEARCH;
    s_rx.stats.state           = LINK_STATE_SEARCH;
    s_rx.active_profile        = LINK_PROFILE_BASE;
    s_rx.stats.active_profile  = LINK_PROFILE_BASE;
    s_rx.port.sample_phase_pct = 50U;
    s_rx.just_switched_cfg     = false;
    phy_port_release_bus(&s_rx.port);
}

/* ============================================================================
 * RX Task (chay tren Core 1)
 * ============================================================================ */
static void link_rx_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG_RX, "Rx Task started on Core %d (W0=GPIO%d, W1=GPIO%d)",
             xPortGetCoreID(), LINK_RX_W0_GPIO, LINK_RX_W1_GPIO);

    while (true) {
        const phy_profile_t *prof     = link_get_profile(s_rx.active_profile);
        const phy_profile_t *ack_prof = link_get_profile(prof->ack_profile_id);

        link_frame_hdr_t hdr;
        uint16_t plen = 0;

        phy_status_t st = phy_recv_frame(&s_rx.port, prof, 30000U,
                                         (uint8_t *)&hdr, s_rx.rx_payload,
                                         LINK_MAX_PAYLOAD_BYTES,
                                         framing_validate_hdr_iram, &plen);

        if (st != PHY_OK) {
            if (st == PHY_ERR_HDR_CRC) {
                s_rx.stats.hdr_errors++;
            }
            if (s_rx.state != LINK_STATE_SEARCH) {
                int64_t now       = now_ms();
                int64_t silent_ms = now - s_rx.last_valid_rx_ms;
                int64_t limit_ms  = s_rx.just_switched_cfg ? 100LL : (int64_t)LINK_RX_IDLE_TIMEOUT_MS;
                if (silent_ms >= limit_ms) {
                    rx_drop_to_search(s_rx.just_switched_cfg ? "new CFG timeout" : "silence timeout");
                }
                if ((now - s_rx.last_yield_ms) >= 1500LL) {
                    vTaskDelay(pdMS_TO_TICKS(2));
                    s_rx.last_yield_ms = now_ms();
                }
            } else {
                vTaskDelay(1);
                s_rx.last_yield_ms = now_ms();
            }
            continue;
        }

        bool is_scrambled = (hdr.type == FRAME_TYPE_DATA);
        if (plen > 0) {
            if (!framing_verify_and_extract_payload(s_rx.rx_payload, plen, hdr.seq, is_scrambled)) {
                s_rx.stats.crc_errors++;
                if (hdr.type == FRAME_TYPE_DATA) {
                    rx_send_reply(prof, ack_prof, FRAME_TYPE_NACK, NACK_FLAG_CRC_ERR,
                                  hdr.seq, hdr.session_id, NULL, 0);
                }
                continue;
            }
        }

        s_rx.last_valid_rx_ms  = now_ms();
        s_rx.just_switched_cfg = false;

        switch ((frame_type_t)hdr.type) {
            case FRAME_TYPE_HELLO: {
                if (plen == sizeof(payload_hello_t)) {
                    payload_hello_t hello;
                    memcpy(&hello, s_rx.rx_payload, sizeof(hello));
                    if (hello.proto_ver == LINK_PROTO_VERSION) {
                        bool resumed = (s_rx.session_valid && s_rx.session_id == hdr.session_id);
                        if (!resumed) {
                            s_rx.session_valid = true;
                            s_rx.session_id    = hdr.session_id;
                            s_rx.expected_seq  = hello.tx_seq;
                        }
                        s_rx.state                 = LINK_STATE_TRAINING;
                        s_rx.stats.state           = LINK_STATE_TRAINING;
                        s_rx.active_profile        = LINK_PROFILE_BASE;
                        s_rx.stats.active_profile  = LINK_PROFILE_BASE;
                        s_rx.port.sample_phase_pct = 50U;

                        payload_hello_ack_t hack = {
                            .proto_ver       = LINK_PROTO_VERSION,
                            .resumed         = resumed ? 1U : 0U,
                            .rx_expected_seq = s_rx.expected_seq,
                        };
                        rx_send_reply(prof, link_get_profile(LINK_PROFILE_BASE),
                                      FRAME_TYPE_HELLO_ACK, 0, hdr.seq, hdr.session_id,
                                      (const uint8_t *)&hack, sizeof(hack));
                    }
                }
                break;
            }

            case FRAME_TYPE_PROBE_REQ: {
                if (plen == sizeof(payload_probe_req_t)) {
                    payload_probe_req_t req;
                    memcpy(&req, s_rx.rx_payload, sizeof(req));
                    rx_handle_probe_req(&hdr, &req, prof, ack_prof);
                }
                break;
            }

            case FRAME_TYPE_CFG_SET: {
                if (plen == sizeof(payload_cfg_set_t)) {
                    payload_cfg_set_t cfg;
                    memcpy(&cfg, s_rx.rx_payload, sizeof(cfg));
                    if (cfg.new_profile < LINK_NUM_PROFILES) {
                        rx_send_reply(prof, ack_prof, FRAME_TYPE_ACK, ACK_FLAG_OK,
                                      hdr.seq, hdr.session_id, NULL, 0);
                        s_rx.active_profile        = cfg.new_profile;
                        s_rx.stats.active_profile  = cfg.new_profile;
                        s_rx.port.sample_phase_pct = (cfg.sample_phase_pct >= 20U && cfg.sample_phase_pct <= 80U)
                                                         ? cfg.sample_phase_pct : 50U;
                        s_rx.state                 = LINK_STATE_CONNECTED;
                        s_rx.stats.state           = LINK_STATE_CONNECTED;
                        s_rx.just_switched_cfg     = true;
                        s_rx.last_valid_rx_ms      = now_ms();
                    }
                }
                break;
            }

            case FRAME_TYPE_PING: {
                bool need_yield = (now_ms() - s_rx.last_yield_ms) >= 1500LL;
                rx_send_reply(prof, ack_prof, FRAME_TYPE_ACK,
                              (uint8_t)(ACK_FLAG_OK | (need_yield ? ACK_FLAG_YIELD : 0U)),
                              hdr.seq, hdr.session_id, NULL, 0);
                if (need_yield) {
                    vTaskDelay(pdMS_TO_TICKS(2));
                    s_rx.last_yield_ms = now_ms();
                }
                break;
            }

            case FRAME_TYPE_DATA: {
                bool need_yield = (now_ms() - s_rx.last_yield_ms) >= 1500LL;
                uint8_t yflag   = need_yield ? ACK_FLAG_YIELD : 0U;

                if (hdr.seq == s_rx.expected_seq) {
                    s_rx.expected_seq = (uint16_t)(s_rx.expected_seq + 1U);
                    s_rx.stats.frames_received++;
                    s_rx.stats.payload_bytes_delivered += plen;
                    bool is_start = (hdr.flags & FRAME_FLAG_MSG_START) != 0;
                    bool is_end   = (hdr.flags & FRAME_FLAG_MSG_END) != 0;
                    if (is_end) {
                        s_rx.stats.msgs_delivered++;
                    }
                    if (s_rx.rx_cb) {
                        s_rx.rx_cb(s_rx.rx_payload, plen, is_start, is_end, s_rx.rx_user_ctx);
                    }
                    rx_send_reply(prof, ack_prof, FRAME_TYPE_ACK, (uint8_t)(ACK_FLAG_OK | yflag),
                                  hdr.seq, hdr.session_id, NULL, 0);
                    if (need_yield) {
                        vTaskDelay(pdMS_TO_TICKS(2));
                        s_rx.last_yield_ms = now_ms();
                    }
                } else if (hdr.seq == (uint16_t)(s_rx.expected_seq - 1U)) {
                    s_rx.stats.frames_duplicate++;
                    rx_send_reply(prof, ack_prof, FRAME_TYPE_ACK, (uint8_t)(ACK_FLAG_DUP | yflag),
                                  hdr.seq, hdr.session_id, NULL, 0);
                    if (need_yield) {
                        vTaskDelay(pdMS_TO_TICKS(2));
                        s_rx.last_yield_ms = now_ms();
                    }
                } else {
                    rx_send_reply(prof, ack_prof, FRAME_TYPE_NACK, NACK_FLAG_SEQ_ERR,
                                  hdr.seq, hdr.session_id, NULL, 0);
                }
                break;
            }

            default:
                break;
        }
    }
}

/* ============================================================================
 * API Cong khai cho tang ung dung (Module 5)
 * ============================================================================ */
esp_err_t link_system_start(link_rx_frag_cb_t rx_cb, void *rx_user_ctx)
{
    memset(&s_tx, 0, sizeof(s_tx));
    memset(&s_rx, 0, sizeof(s_rx));
    framing_init();

    const phy_profile_t *base = link_get_profile(LINK_PROFILE_BASE);

    /* Khoi tao TX (Core 0) */
    esp_err_t err = phy_port_init(&s_tx.port, LINK_TX_W0_GPIO, LINK_TX_W1_GPIO, base->default_drive);
    if (err != ESP_OK) return err;

    s_tx.state                = LINK_STATE_SEARCH;
    s_tx.session_id           = (uint8_t)((esp_random() & 0xFEU) | 1U);
    s_tx.tx_seq               = 1U;
    s_tx.active_profile       = LINK_PROFILE_BASE;
    s_tx.active_phase_pct     = 50U;
    s_tx.last_yield_ms        = now_ms();
    s_tx.probeup_interval_ms  = LINK_PROBEUP_MIN_INTERVAL_MS;
    s_tx.stats.state          = LINK_STATE_SEARCH;
    s_tx.stats.active_profile = LINK_PROFILE_BASE;
    framing_fill_probe_pattern(s_tx.probe_buf, LINK_PROBE_PAYLOAD_BYTES);

    s_tx.app_queue = xQueueCreate(4, sizeof(tx_app_req_t *));
    if (!s_tx.app_queue) return ESP_ERR_NO_MEM;

    /* Khoi tao RX (Core 1) */
    err = phy_port_init(&s_rx.port, LINK_RX_W0_GPIO, LINK_RX_W1_GPIO, base->default_drive);
    if (err != ESP_OK) return err;

    s_rx.state                = LINK_STATE_SEARCH;
    s_rx.active_profile       = LINK_PROFILE_BASE;
    s_rx.last_yield_ms        = now_ms();
    s_rx.stats.state          = LINK_STATE_SEARCH;
    s_rx.stats.active_profile = LINK_PROFILE_BASE;
    s_rx.rx_cb                = rx_cb;
    s_rx.rx_user_ctx          = rx_user_ctx;
    framing_fill_probe_pattern(s_rx.probe_expected, LINK_PROBE_PAYLOAD_BYTES);

    /* Bat Rx Task (Core 1) truoc de san sang lang nghe khi Tx Task (Core 0) phat HELLO */
    if (xTaskCreatePinnedToCore(link_rx_task, "link_rx_task", LINK_TASK_STACK_SIZE, NULL,
                                LINK_RX_TASK_PRIO, NULL, LINK_RX_TASK_CORE) != pdPASS) {
        return ESP_FAIL;
    }
    vTaskDelay(pdMS_TO_TICKS(20));

    if (xTaskCreatePinnedToCore(link_tx_task, "link_tx_task", LINK_TASK_STACK_SIZE, NULL,
                                LINK_TX_TASK_PRIO, NULL, LINK_TX_TASK_CORE) != pdPASS) {
        return ESP_FAIL;
    }
    return ESP_OK;
}

bool link_tx_wait_connected(uint32_t timeout_ms)
{
    int64_t dl = now_ms() + (int64_t)timeout_ms;
    while (now_ms() < dl) {
        if (s_tx.state == LINK_STATE_CONNECTED) {
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return (s_tx.state == LINK_STATE_CONNECTED);
}

esp_err_t link_tx_send_message(const uint8_t *data, size_t len, uint32_t timeout_ms)
{
    if (len > 0 && data == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    StaticSemaphore_t sem_buf;
    tx_app_req_t req = {
        .data       = data,
        .len        = len,
        .timeout_ms = timeout_ms,
        .done_sem   = xSemaphoreCreateBinaryStatic(&sem_buf),
        .result     = ESP_ERR_TIMEOUT,
    };

    tx_app_req_t *preq = &req;
    if (xQueueSend(s_tx.app_queue, &preq, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    xSemaphoreTake(req.done_sem, portMAX_DELAY);
    return req.result;
}

void link_tx_get_stats(link_tx_stats_t *out)
{
    if (out) *out = s_tx.stats;
}

void link_rx_get_stats(link_rx_stats_t *out)
{
    if (out) *out = s_rx.stats;
}
