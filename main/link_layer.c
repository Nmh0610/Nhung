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

/* ============================================================================
 * TX Application Request (App -> Tx Task on Core 0 only)
 * ============================================================================ */
typedef struct {
    const uint8_t    *data;
    size_t            len;
    uint32_t          timeout_ms;
    SemaphoreHandle_t done_sem;
    esp_err_t         result;
} tx_app_req_t;

/* ============================================================================
 * Strictly Independent Per-Core Contexts
 *   s_tx: owned EXCLUSIVELY by Core 0 (Tx Task)
 *   s_rx: owned EXCLUSIVELY by Core 1 (Rx Task)
 *   NO shared protocol variables between s_tx and s_rx!
 * ============================================================================ */
typedef struct {
    phy_port_t       port;
    link_state_t     state;
    uint8_t          session_id;
    uint16_t         tx_seq;
    uint8_t          active_profile;
    gpio_drive_cap_t active_drive;
    uint8_t          rx_phase_pct;
    uint8_t          last_eye_width_pct;
    uint8_t          probe_seq_id;

    /* Runtime adaptation tracking */
    uint8_t          err_window[LINK_ADAPT_WIN_SIZE];
    uint8_t          err_win_idx;
    uint32_t         consec_clean_frames;
    uint32_t         consec_ack_timeouts;
    int64_t          last_probeup_ms;
    int64_t          last_upgrade_ms;
    uint32_t         probeup_interval_ms;
    int64_t          last_tx_activity_ms;
    int64_t          last_yield_ms;
    volatile bool    retrain_requested;

    /* Scratch buffers (TX task private, 4-byte aligned for fast 32-bit XOR/CRC32) */
    uint8_t          wire_payload[LINK_MAX_PAYLOAD_BYTES + LINK_FRAME_CRC32_SIZE] __attribute__((aligned(4)));
    uint8_t          rx_ack_payload[64 + LINK_FRAME_CRC32_SIZE] __attribute__((aligned(4)));
    uint8_t          stress_buf[LINK_PROBE_SUB_BYTES] __attribute__((aligned(4)));

    /* App interface */
    QueueHandle_t    app_queue;
    link_tx_stats_t  stats;
} link_tx_ctx_t;

typedef struct {
    phy_port_t       port;
    link_state_t     state;
    bool             session_valid;
    uint8_t          session_id;
    uint16_t         expected_seq;
    uint8_t          active_profile;
    uint8_t          rx_phase_pct;
    int64_t          last_valid_rx_ms;
    int64_t          last_yield_ms;
    bool             just_switched_cfg;

    /* Scratch buffers (RX task private, 4-byte aligned for fast 32-bit XOR/CRC32) */
    uint8_t          rx_payload[LINK_MAX_PAYLOAD_BYTES + LINK_FRAME_CRC32_SIZE] __attribute__((aligned(4)));
    uint8_t          tx_ctrl_payload[64 + LINK_FRAME_CRC32_SIZE] __attribute__((aligned(4)));
    uint8_t          probe_rx_buf[LINK_PROBE_SUB_BYTES] __attribute__((aligned(4)));
    uint8_t          expected_stress[LINK_PROBE_SUB_BYTES] __attribute__((aligned(4)));

    /* Delivery callback (Rx Task -> Rx App Verifier) */
    link_rx_frag_cb_t rx_cb;
    void             *rx_user_ctx;
    link_rx_stats_t   stats;
} link_rx_ctx_t;

static link_tx_ctx_t s_tx;
static link_rx_ctx_t s_rx;

/* ============================================================================
 * Helpers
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

const char *link_drive_str(gpio_drive_cap_t drv)
{
    switch (drv) {
        case GPIO_DRIVE_CAP_0: return "5mA";
        case GPIO_DRIVE_CAP_1: return "10mA";
        case GPIO_DRIVE_CAP_2: return "20mA";
        case GPIO_DRIVE_CAP_3: return "40mA";
        default:               return "?mA";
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

static inline uint32_t turnaround_guard_for_profile(const phy_profile_t *prev_rx_prof, uint32_t base_us)
{
    /* Wait base_us + 1 full symbol duration so sender finishes its final symbol + postamble + Hi-Z */
    uint32_t sym_us = (prev_rx_prof->sym_cycles + LINK_CPU_FREQ_MHZ - 1U) / LINK_CPU_FREQ_MHZ;
    return base_us + sym_us;
}

static void tx_reset_adapt_window(void)
{
    memset(s_tx.err_window, 0, sizeof(s_tx.err_window));
    s_tx.err_win_idx = 0;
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
 * TX Low-Level Transaction: Send Frame + Wait for Response on ACK Profile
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
    phy_send_frame(&s_tx.port, tx_prof, (const uint8_t *)&hdr,
                   (wire_len > 0) ? s_tx.wire_payload : NULL, wire_len);

    uint32_t reply_wire_us = phy_calc_frame_time_us(ack_prof, max_reply_payload);
    uint32_t tx_guard_us   = turnaround_guard_for_profile(tx_prof, LINK_TURNAROUND_GUARD_US);
    uint32_t wait_us = reply_wire_us + tx_guard_us + 3500U + extra_timeout_us;

    uint16_t rep_plen = 0;
    phy_status_t st = phy_recv_frame(&s_tx.port, ack_prof, 50U, wait_us,
                                     (uint8_t *)out_reply_hdr,
                                     out_reply_payload,
                                     max_reply_payload,
                                     framing_validate_hdr_iram,
                                     &rep_plen, NULL);
    if (st != PHY_OK) {
        return false;
    }
    if (rep_plen > 0) {
        if (!framing_verify_and_extract_payload(out_reply_payload, rep_plen,
                                                out_reply_hdr->seq, false)) {
            return false;
        }
    }
    delay_us_exact(turnaround_guard_for_profile(ack_prof, LINK_POST_ACK_GUARD_US));
    return true;
}

/* ============================================================================
 * TX Channel Probing (5-Point Eye-Margin Sweep on Candidate Profile & Drive)
 * ============================================================================ */
static bool tx_probe_candidate(uint8_t cand_profile,
                               gpio_drive_cap_t cand_drive,
                               payload_probe_report_t *out_rep)
{
    const phy_profile_t *cur_prof  = link_get_profile(s_tx.active_profile);
    const phy_profile_t *ack_prof  = link_get_profile(cur_prof->ack_profile_id);
    const phy_profile_t *cand_prof = link_get_profile(cand_profile);

    uint8_t pid = ++s_tx.probe_seq_id;
    payload_probe_prep_t prep = {
        .cand_profile = cand_profile,
        .cand_drive   = (uint8_t)cand_drive,
        .num_phases   = LINK_PROBE_PHASES,
        .probe_id     = pid,
        .sub_len      = LINK_PROBE_SUB_BYTES,
        .gap_us       = LINK_PROBE_GAP_US,
    };

    /* Step 1: Send PROBE_PREP on currently active safe profile */
    link_frame_hdr_t ack_hdr;
    bool prep_ok = false;
    for (int attempt = 0; attempt < 2; attempt++) {
        if (tx_send_and_recv_reply(cur_prof, ack_prof, FRAME_TYPE_PROBE_PREP, 0,
                                   s_tx.tx_seq, (const uint8_t *)&prep, sizeof(prep),
                                   false, &ack_hdr, s_tx.rx_ack_payload, 0, 2000U)) {
            if (ack_hdr.type == FRAME_TYPE_ACK) {
                prep_ok = true;
                break;
            }
        }
        delay_us_exact(500);
    }
    if (!prep_ok) {
        return false;
    }

    /* Step 2: Switch temporarily to candidate drive & emit 5 stress sub-bursts */
    gpio_drive_cap_t saved_drv = s_tx.port.cur_drive;
    phy_port_set_drive(&s_tx.port, cand_drive);
    delay_us_exact(LINK_PROBE_PREP_GUARD_US);

    for (uint8_t k = 0; k < LINK_PROBE_PHASES; k++) {
        phy_send_raw_burst(&s_tx.port, cand_prof, s_tx.stress_buf, LINK_PROBE_SUB_BYTES);
        if (k + 1U < LINK_PROBE_PHASES) {
            delay_us_exact(LINK_PROBE_GAP_US);
        }
    }

    phy_port_set_drive(&s_tx.port, saved_drv);
    phy_port_release_bus(&s_tx.port);

    /* Step 3: Receive PROBE_REPORT from RX on safe ACK profile */
    uint32_t report_wire_us = phy_calc_frame_time_us(ack_prof, sizeof(payload_probe_report_t));
    uint32_t wait_us = report_wire_us + 12000U;
    link_frame_hdr_t rep_hdr;
    uint16_t rep_plen = 0;
    phy_status_t st = phy_recv_frame(&s_tx.port, ack_prof, 50U, wait_us,
                                     (uint8_t *)&rep_hdr, s_tx.rx_ack_payload,
                                     sizeof(payload_probe_report_t),
                                     framing_validate_hdr_iram, &rep_plen, NULL);
    if (st != PHY_OK || rep_hdr.type != FRAME_TYPE_PROBE_REPORT ||
        rep_plen != sizeof(payload_probe_report_t)) {
        return false;
    }
    if (!framing_verify_and_extract_payload(s_tx.rx_ack_payload, rep_plen,
                                            rep_hdr.seq, false)) {
        return false;
    }
    memcpy(out_rep, s_tx.rx_ack_payload, sizeof(*out_rep));
    delay_us_exact(turnaround_guard_for_profile(ack_prof, LINK_POST_ACK_GUARD_US));

#if CONFIG_LINK_ENABLE_VERBOSE_TRACE
    ESP_LOGI(TAG_TX, "  Probe %-12s drv=%-4s -> mask=0x%02X eye=%2u%% phase=%2u%% bit_err=%u ambig=%u",
             cand_prof->name, link_drive_str(cand_drive),
             out_rep->pass_mask, out_rep->eye_width_pct,
             out_rep->best_phase_pct, out_rep->total_bit_errors, out_rep->ambig_count);
#endif
    return (out_rep->probe_id == pid);
}

static bool tx_commit_config(uint8_t new_profile, gpio_drive_cap_t new_drive, uint8_t rx_phase_pct)
{
    const phy_profile_t *cur_prof = link_get_profile(s_tx.active_profile);
    const phy_profile_t *ack_prof = link_get_profile(cur_prof->ack_profile_id);

    payload_cfg_set_t cfg = {
        .new_profile  = new_profile,
        .new_drive    = (uint8_t)new_drive,
        .rx_phase_pct = rx_phase_pct,
        .reserved     = 0,
    };

    link_frame_hdr_t ack_hdr;
    bool ok = false;
    for (int attempt = 0; attempt < 2; attempt++) {
        if (tx_send_and_recv_reply(cur_prof, ack_prof, FRAME_TYPE_CFG_SET, 0,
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

    /* Switch locally and verify with an immediate PING on the new profile */
    s_tx.active_profile = new_profile;
    s_tx.active_drive   = new_drive;
    s_tx.rx_phase_pct   = rx_phase_pct;
    phy_port_set_drive(&s_tx.port, new_drive);
    s_tx.stats.active_profile = new_profile;
    s_tx.stats.active_drive   = new_drive;
    s_tx.stats.rx_phase_pct   = rx_phase_pct;
    tx_reset_adapt_window();

    const phy_profile_t *new_prof     = link_get_profile(new_profile);
    const phy_profile_t *new_ack_prof = link_get_profile(new_prof->ack_profile_id);
    delay_us_exact(100);

    bool ping_ok = false;
    for (int attempt = 0; attempt < 2; attempt++) {
        if (tx_send_and_recv_reply(new_prof, new_ack_prof, FRAME_TYPE_PING, 0,
                                   s_tx.tx_seq, NULL, 0, false,
                                   &ack_hdr, s_tx.rx_ack_payload, 0, 1500U)) {
            if (ack_hdr.type == FRAME_TYPE_ACK) {
                ping_ok = true;
                break;
            }
        }
        delay_us_exact(300);
    }
    return ping_ok;
}

static bool probe_passes_margin(const payload_probe_report_t *rep)
{
    /* Require >= 30% contiguous error-free eye opening (at least 2 adjacent passing phases) */
    return (rep->eye_width_pct >= 30U);
}

/* ============================================================================
 * Full Adaptive Channel Training (Binary Search Rate + Drive Strength Tuning)
 * ============================================================================ */
static bool tx_run_channel_training(void)
{
    s_tx.state       = LINK_STATE_TRAINING;
    s_tx.stats.state = LINK_STATE_TRAINING;

    int64_t t0 = esp_timer_get_time();
    ESP_LOGI(TAG_TX, "Starting automatic channel characterization (eye-margin probing)...");

    uint8_t          best_p     = LINK_PROFILE_BASE;
    uint8_t          best_phase = 50U;
    uint8_t          best_eye   = 60U;
    gpio_drive_cap_t best_drv   = link_get_profile(LINK_PROFILE_BASE)->default_drive;

    /* Phase 1: Binary search across P0 (20 Mbps) .. P10 (80 kbps) */
    int lo = LINK_PROFILE_FASTEST;
    int hi = (int)LINK_PROFILE_BASE - 1;

    while (lo <= hi) {
        int mid = (lo + hi) / 2;
        const phy_profile_t *mp = link_get_profile((uint8_t)mid);
        payload_probe_report_t rep;
        memset(&rep, 0, sizeof(rep));

        bool got_rep = tx_probe_candidate((uint8_t)mid, mp->default_drive, &rep);
        if (!got_rep) {
            /* Link may have dropped mid-training */
            ESP_LOGW(TAG_TX, "Probe communication lost during training!");
            return false;
        }

        if (probe_passes_margin(&rep)) {
            best_p     = (uint8_t)mid;
            best_phase = rep.best_phase_pct;
            best_eye   = rep.eye_width_pct;
            best_drv   = mp->default_drive;
            hi         = mid - 1; /* Search faster */
        } else {
            lo         = mid + 1; /* Search slower */
        }
    }

    /* Phase 2: Optimize GPIO drive strength at best_p to maximize eye opening
     * (e.g. lower drive reduces ringing on long unterminated wires; higher drive
     * overcomes capacitive rise-time slowing). */
    static const gpio_drive_cap_t drv_candidates[3] = {
        GPIO_DRIVE_CAP_3, GPIO_DRIVE_CAP_2, GPIO_DRIVE_CAP_1
    };
    for (int i = 0; i < 3; i++) {
        gpio_drive_cap_t cand_drv = drv_candidates[i];
        if (cand_drv == best_drv) {
            continue;
        }
        payload_probe_report_t rep;
        memset(&rep, 0, sizeof(rep));
        if (!tx_probe_candidate(best_p, cand_drv, &rep)) {
            return false;
        }
        if (rep.eye_width_pct > best_eye) {
            best_eye   = rep.eye_width_pct;
            best_phase = rep.best_phase_pct;
            best_drv   = cand_drv;
        }
    }

    /* If alternate drive damped ringing, check if one tier faster is now unlocked! */
    if (best_p > LINK_PROFILE_FASTEST) {
        uint8_t faster_p = (uint8_t)(best_p - 1U);
        if (best_drv != link_get_profile(faster_p)->default_drive) {
            payload_probe_report_t rep;
            memset(&rep, 0, sizeof(rep));
            if (tx_probe_candidate(faster_p, best_drv, &rep) && probe_passes_margin(&rep)) {
                best_p     = faster_p;
                best_phase = rep.best_phase_pct;
                best_eye   = rep.eye_width_pct;
            }
        }
    }

    s_tx.last_eye_width_pct       = best_eye;
    s_tx.stats.last_eye_width_pct = best_eye;

    /* Phase 3: Commit chosen profile to RX */
    if (!tx_commit_config(best_p, best_drv, best_phase)) {
        ESP_LOGW(TAG_TX, "CFG_SET commit failed; will revert to BASE.");
        return false;
    }

    int64_t elapsed_ms = (esp_timer_get_time() - t0) / 1000LL;
    const phy_profile_t *chosen = link_get_profile(best_p);
    ESP_LOGI(TAG_TX, "Training done in %lld ms -> %s (raw %.2f Mbps, max_pl=%u B, drv=%s, phase=%u%%, eye=%u%%)",
             (long long)elapsed_ms, chosen->name,
             (double)chosen->raw_bps / 1e6, chosen->max_payload,
             link_drive_str(best_drv), best_phase, best_eye);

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
    s_tx.active_drive         = link_get_profile(LINK_PROFILE_BASE)->default_drive;
    s_tx.rx_phase_pct         = 50U;
    s_tx.stats.active_profile = LINK_PROFILE_BASE;
    s_tx.stats.active_drive   = s_tx.active_drive;
    s_tx.stats.rx_phase_pct   = 50U;
    s_tx.consec_ack_timeouts  = 0;
    phy_port_set_drive(&s_tx.port, s_tx.active_drive);
    phy_port_release_bus(&s_tx.port);
    tx_reset_adapt_window();
}

/* ============================================================================
 * TX Runtime Rate Adaptation (Step-Down on errors, Periodic Probe-Up)
 * ============================================================================ */
static void tx_try_step_down(void)
{
    if (s_tx.active_profile >= LINK_PROFILE_BASE) {
        return;
    }
    uint8_t next_p = (uint8_t)(s_tx.active_profile + 1U);
    const phy_profile_t *np = link_get_profile(next_p);
    ESP_LOGW(TAG_TX, "High error rate -> stepping down to %s", np->name);

    /* Probe next slower profile quickly for exact phase calibration */
    payload_probe_report_t rep;
    uint8_t phase = 50U;
    if (tx_probe_candidate(next_p, np->default_drive, &rep) && rep.eye_width_pct > 0) {
        phase = rep.best_phase_pct;
        s_tx.last_eye_width_pct       = rep.eye_width_pct;
        s_tx.stats.last_eye_width_pct = rep.eye_width_pct;
    }

    if (tx_commit_config(next_p, np->default_drive, phase)) {
        s_tx.stats.profile_stepdowns++;
        int64_t t = now_ms();
        /* If we stepped down right after an upgrade, back off future Probe-Up attempts
         * exponentially (2.5s -> 5s -> 10s -> 20s) to prevent oscillation! */
        if (s_tx.last_upgrade_ms != 0 && (t - s_tx.last_upgrade_ms) < 4000LL) {
            uint32_t next_iv = s_tx.probeup_interval_ms * 2U;
            if (next_iv > 20000U) next_iv = 20000U;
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
    uint32_t iv = (s_tx.probeup_interval_ms >= LINK_PROBEUP_MIN_INTERVAL_MS)
                    ? s_tx.probeup_interval_ms : LINK_PROBEUP_MIN_INTERVAL_MS;
    if (s_tx.consec_clean_frames < LINK_PROBEUP_CLEAN_FRAMES ||
        (t - s_tx.last_probeup_ms) < (int64_t)iv) {
        return;
    }

    s_tx.last_probeup_ms = t;
    uint8_t faster_p = (uint8_t)(s_tx.active_profile - 1U);
    const phy_profile_t *fp = link_get_profile(faster_p);

    /* Require >= 45% eye margin (3 adjacent clean phases) when upgrading into ultra-fast P0..P2 */
    uint8_t min_eye = (fp->sym_cycles <= 40U) ? 45U : 30U;

    payload_probe_report_t rep;
    memset(&rep, 0, sizeof(rep));
    gpio_drive_cap_t try_drv = fp->default_drive;
    bool ok = tx_probe_candidate(faster_p, try_drv, &rep);
    if (ok && rep.eye_width_pct >= min_eye) {
        ESP_LOGI(TAG_TX, "Channel improved -> upgrading to %s (eye=%u%%, phase=%u%%)",
                 fp->name, rep.eye_width_pct, rep.best_phase_pct);
        s_tx.last_eye_width_pct       = rep.eye_width_pct;
        s_tx.stats.last_eye_width_pct = rep.eye_width_pct;
        if (tx_commit_config(faster_p, try_drv, rep.best_phase_pct)) {
            s_tx.stats.profile_upgrades++;
            s_tx.last_upgrade_ms = now_ms();
        } else {
            tx_drop_to_search("upgrade CFG_SET failed");
        }
    } else {
        /* Stay on current profile, back off probe-up gently (up to 10 s) so logs & throughput stay clean */
        s_tx.consec_clean_frames = 0;
        uint32_t next_iv = iv * 2U;
        if (next_iv > 10000U) next_iv = 10000U;
        s_tx.probeup_interval_ms = next_iv;
    }
}

/* ============================================================================
 * TX Handshake (HELLO / HELLO_ACK on BASE Profile)
 * ============================================================================ */
static bool tx_do_handshake(void)
{
    const phy_profile_t *base = link_get_profile(LINK_PROFILE_BASE);
    phy_port_set_drive(&s_tx.port, base->default_drive);

    payload_hello_t hello = {
        .proto_ver = LINK_PROTO_VERSION,
        .reserved  = 0,
        .tx_seq    = s_tx.tx_seq,
    };

    link_frame_hdr_t rep_hdr;
    if (!tx_send_and_recv_reply(base, base, FRAME_TYPE_HELLO, 0,
                                s_tx.tx_seq, (const uint8_t *)&hello, sizeof(hello),
                                false, &rep_hdr, s_tx.rx_ack_payload,
                                sizeof(payload_hello_ack_t), 6000U)) {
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
        /* Seamless reconnect: align tx_seq with RX's expected_seq so zero bytes are lost/duplicated */
        s_tx.tx_seq = hack.rx_expected_seq;
        s_tx.stats.link_recoveries++;
        ESP_LOGI(TAG_TX, "LINK RECOVERED on BASE (session=%u, resumed seq=%u)",
                 s_tx.session_id, s_tx.tx_seq);
    } else {
        ESP_LOGI(TAG_TX, "LINK DISCOVERED on BASE (session=%u, start seq=%u)",
                 s_tx.session_id, s_tx.tx_seq);
    }

    s_tx.active_profile      = LINK_PROFILE_BASE;
    s_tx.active_drive        = base->default_drive;
    s_tx.rx_phase_pct        = 50U;
    s_tx.consec_ack_timeouts = 0;
    s_tx.last_tx_activity_ms = now_ms();

    /* Immediately characterize physical channel and select optimal profile */
    if (!tx_run_channel_training()) {
        tx_drop_to_search("training failed");
        return false;
    }
    return true;
}

/* ============================================================================
 * TX Reliable Message Delivery (SAR + ARQ + Hot-Plug Seamless Resume)
 * ============================================================================ */
static esp_err_t tx_deliver_message(const uint8_t *data, size_t total_len, uint32_t timeout_ms)
{
    int64_t  deadline_ms     = now_ms() + (int64_t)timeout_ms;
    size_t   offset          = 0;
    bool     first_frag      = true;
    bool     pending_unacked = false;
    uint16_t pending_seq     = 0;
    uint16_t pending_chunk   = 0;

    /* Handle 0-byte messages cleanly as a single START|END empty frame */
    do {
        if (now_ms() >= deadline_ms) {
            return ESP_ERR_TIMEOUT;
        }

        /* If disconnected, wait for physical wire reconnection & re-training */
        while (s_tx.state != LINK_STATE_CONNECTED) {
            if (now_ms() >= deadline_ms) {
                return ESP_ERR_TIMEOUT;
            }
            if (!tx_do_handshake()) {
                vTaskDelay(pdMS_TO_TICKS(LINK_HELLO_INTERVAL_MS));
            } else if (pending_unacked) {
                /* If RX already received pending_seq before disconnect (only ACK was lost),
                 * HELLO_ACK aligned s_tx.tx_seq to pending_seq + 1 -> advance offset seamlessly! */
                if (s_tx.tx_seq == (uint16_t)(pending_seq + 1U)) {
                    offset += pending_chunk;
                    first_frag = false;
                }
                pending_unacked = false;
            }
        }

        if (offset >= total_len && !first_frag) {
            break;
        }

        if (s_tx.retrain_requested) {
            s_tx.retrain_requested = false;
            tx_drop_to_search("retrain requested");
            continue;
        }

        const phy_profile_t *prof = link_get_profile(s_tx.active_profile);
        size_t remain = total_len - offset;
        uint16_t chunk = (remain > prof->max_payload) ? prof->max_payload : (uint16_t)remain;
        bool last_frag = (offset + chunk >= total_len);

        uint8_t flags = 0;
        if (first_frag) flags |= FRAME_FLAG_MSG_START;
        if (last_frag)  flags |= FRAME_FLAG_MSG_END;

        uint16_t this_seq = s_tx.tx_seq;
        pending_unacked   = true;
        pending_seq       = this_seq;
        pending_chunk     = chunk;
        bool     acked    = false;
        uint32_t retries  = 0;

        while (!acked) {
            if (now_ms() >= deadline_ms) {
                return ESP_ERR_TIMEOUT;
            }

            const phy_profile_t *cur_p = link_get_profile(s_tx.active_profile);
            const phy_profile_t *ack_p = link_get_profile(cur_p->ack_profile_id);

            /* If profile stepped down mid-retry and chunk now exceeds new max_payload,
             * re-slice from current offset! */
            if (chunk > cur_p->max_payload) {
                break;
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
                    /* Cooperative OS yield requested by RX over the wire:
                     * pause 3 ms so BOTH IDLE0 (Core 0) and IDLE1 (Core 1) feed TWDT
                     * with zero missed preambles or retries! */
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
                    tx_try_step_down();
                    if (s_tx.state != LINK_STATE_CONNECTED) {
                        break;
                    }
                    retries = 0;
                } else if (retries >= LINK_TX_MAX_RETRIES_FRAME) {
                    tx_drop_to_search("excessive NACKs");
                    break;
                }
            } else {
                /* ACK timeout (corrupted header, wire noise, or physical unplug) */
                s_tx.stats.ack_timeouts++;
                s_tx.consec_ack_timeouts++;
                retries++;

                if (s_tx.consec_ack_timeouts >= LINK_TX_CONSEC_TO_DOWN) {
                    tx_drop_to_search("consecutive ACK timeouts");
                    /* Wait briefly so RX's RX_LINK_TIMEOUT also settles cleanly */
                    vTaskDelay(pdMS_TO_TICKS(LINK_HELLO_INTERVAL_MS));
                    break;
                }
                if (retries >= 2U && s_tx.active_profile < LINK_PROFILE_BASE) {
                    tx_try_step_down();
                    if (s_tx.state != LINK_STATE_CONNECTED) {
                        break;
                    }
                } else {
                    delay_us_exact(300);
                }
            }
        }

        if (acked) {
            offset          += chunk;
            first_frag       = false;
            pending_unacked  = false;
        }

        /* Safety-net periodic 2 ms yield on Core 0 so IDLE0 always feeds TWDT even without RX hint */
        if ((now_ms() - s_tx.last_yield_ms) >= 2000LL) {
            vTaskDelay(pdMS_TO_TICKS(2));
            s_tx.last_yield_ms = now_ms();
        }
    } while (offset < total_len);

    return ESP_OK;
}

/* ============================================================================
 * TX Task Entry (Pinned to Core 0)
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

        if (s_tx.retrain_requested) {
            s_tx.retrain_requested = false;
            tx_drop_to_search("retrain requested");
            vTaskDelay(pdMS_TO_TICKS(LINK_RX_IDLE_TIMEOUT_MS + 50U));
            continue;
        }

        /* Wait up to 80 ms for an application message; send keepalive PING when idle */
        tx_app_req_t *req = NULL;
        if (xQueueReceive(s_tx.app_queue, &req, pdMS_TO_TICKS(80)) == pdTRUE && req != NULL) {
            req->result = tx_deliver_message(req->data, req->len, req->timeout_ms);
            xSemaphoreGive(req->done_sem);
        } else if (s_tx.state == LINK_STATE_CONNECTED) {
            /* Idle keepalive PING detects hot-unplug even when no app traffic flows */
            int64_t idle_ms = now_ms() - s_tx.last_tx_activity_ms;
            if (idle_ms >= 80) {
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
                } else {
                    s_tx.consec_ack_timeouts++;
                    if (s_tx.consec_ack_timeouts >= 3U) {
                        tx_drop_to_search("keepalive PING timeout");
                    }
                }
            }
        }
    }
}

/* ============================================================================
 * RX Helper: Send Control Reply (ACK / NACK / HELLO_ACK / PROBE_REPORT)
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
    phy_port_set_drive(&s_rx.port, ack_prof->default_drive);
    link_frame_hdr_t hdr;
    framing_build_frame(&hdr, s_rx.tx_ctrl_payload, type, flags, seq,
                        session_id, payload, payload_len, false);

    uint16_t wire_len = (payload_len > 0) ? (uint16_t)(payload_len + LINK_FRAME_CRC32_SIZE) : 0U;
    delay_us_exact(turnaround_guard_for_profile(rx_prof, LINK_TURNAROUND_GUARD_US));
    phy_send_frame(&s_rx.port, ack_prof, (const uint8_t *)&hdr,
                   (wire_len > 0) ? s_rx.tx_ctrl_payload : NULL, wire_len);
}

/* ============================================================================
 * RX Handler: 5-Point Eye-Margin Channel Probe
 * ============================================================================ */
static void rx_handle_probe_prep(const link_frame_hdr_t *hdr,
                                 const payload_probe_prep_t *prep,
                                 const phy_profile_t *rx_prof,
                                 const phy_profile_t *ack_prof)
{
    /* Acknowledge PROBE_PREP immediately */
    rx_send_reply(rx_prof, ack_prof, FRAME_TYPE_ACK, ACK_FLAG_OK, hdr->seq, hdr->session_id, NULL, 0);

    int64_t t_start = esp_timer_get_time();
    const phy_profile_t *cand_prof = link_get_profile(prep->cand_profile);

    uint8_t  num_phases = (prep->num_phases <= LINK_PROBE_PHASES) ? prep->num_phases : LINK_PROBE_PHASES;
    uint16_t sub_len    = (prep->sub_len <= LINK_PROBE_SUB_BYTES) ? prep->sub_len : LINK_PROBE_SUB_BYTES;
    uint32_t sub_dur_us = phy_calc_raw_burst_time_us(cand_prof, sub_len);
    uint32_t tx_pre_us  = turnaround_guard_for_profile(ack_prof, LINK_POST_ACK_GUARD_US)
                        + LINK_PROBE_PREP_GUARD_US;
    uint32_t total_us   = tx_pre_us + (uint32_t)num_phases * (sub_dur_us + prep->gap_us);
    int64_t  safe_tx_done_us = t_start + (int64_t)total_us + 2500LL;

    uint8_t  pass_mask     = 0;
    uint32_t total_errs    = 0;
    uint32_t total_ambig   = 0;
    bool     last_burst_ok = false;

    for (uint8_t k = 0; k < num_phases; k++) {
        int64_t now_us = esp_timer_get_time();
        if (now_us >= safe_tx_done_us) {
            total_errs += (uint32_t)sub_len * 8U;
            last_burst_ok = false;
            continue;
        }

        /* Deadline positioned halfway inside the inter-burst gap after sub-burst k
         * so a missed sub-burst times out cleanly BEFORE sub-burst k+1 starts! */
        int64_t sub_deadline = t_start + (int64_t)tx_pre_us
                             + (int64_t)k * (int64_t)(sub_dur_us + prep->gap_us)
                             + (int64_t)sub_dur_us + (int64_t)(prep->gap_us / 2U);
        int64_t wait_us = sub_deadline - now_us;
        if (wait_us < 100LL) {
            wait_us = 100LL;
        }
        if (now_us + wait_us > safe_tx_done_us) {
            wait_us = safe_tx_done_us - now_us;
        }

        uint32_t ambig = 0;
        phy_status_t st = phy_recv_raw_burst(&s_rx.port, cand_prof, g_probe_phase_pct[k],
                                             (uint32_t)wait_us, s_rx.probe_rx_buf,
                                             sub_len, &ambig);
        total_ambig += ambig;
        if (st == PHY_OK) {
            last_burst_ok = true;
            uint32_t errs = framing_count_bit_errors(s_rx.probe_rx_buf, s_rx.expected_stress, sub_len);
            total_errs += errs;
            if (errs == 0U) {
                pass_mask |= (uint8_t)(1U << k);
            }
        } else {
            last_burst_ok = false;
            total_errs += (uint32_t)sub_len * 8U;
        }
    }

    /* Contention-free guarantee: if last sub-burst wasn't cleanly received, wait until
     * TX is mathematically guaranteed to have finished all bursts and entered Hi-Z! */
    if (!last_burst_ok) {
        int64_t rem = safe_tx_done_us - esp_timer_get_time();
        if (rem > 0) {
            delay_us_exact((uint32_t)rem);
        }
    } else {
        delay_us_exact(turnaround_guard_for_profile(cand_prof, 30U));
    }

    uint8_t best_phase = 50U;
    uint8_t eye_width  = 0U;
    framing_analyze_eye(pass_mask, &best_phase, &eye_width);

    payload_probe_report_t rep = {
        .probe_id         = prep->probe_id,
        .pass_mask        = pass_mask,
        .best_phase_pct   = best_phase,
        .eye_width_pct    = eye_width,
        .total_bit_errors = (total_errs > 0xFFFFU) ? 0xFFFFU : (uint16_t)total_errs,
        .ambig_count      = (total_ambig > 0xFFFFU) ? 0xFFFFU : (uint16_t)total_ambig,
    };

    rx_send_reply(cand_prof, ack_prof, FRAME_TYPE_PROBE_REPORT, 0, hdr->seq, hdr->session_id,
                  (const uint8_t *)&rep, sizeof(rep));
}

static void rx_drop_to_search(const char *reason)
{
    if (s_rx.state != LINK_STATE_SEARCH) {
        s_rx.stats.link_timeouts++;
        ESP_LOGW(TAG_RX, "RX LINK TIMEOUT (%s) -> reverting to SEARCH on %s",
                 reason, link_get_profile(LINK_PROFILE_BASE)->name);
    }
    s_rx.state                = LINK_STATE_SEARCH;
    s_rx.stats.state          = LINK_STATE_SEARCH;
    s_rx.active_profile       = LINK_PROFILE_BASE;
    s_rx.rx_phase_pct         = 50U;
    s_rx.just_switched_cfg    = false;
    s_rx.stats.active_profile = LINK_PROFILE_BASE;
    s_rx.stats.rx_phase_pct   = 50U;
    phy_port_release_bus(&s_rx.port);
}

/* ============================================================================
 * RX Task Entry (Pinned to Core 1)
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

        /* Listen in bounded chunks (30 ms) so WDT stays happy and idle timeout is prompt */
        phy_status_t st = phy_recv_frame(&s_rx.port, prof, s_rx.rx_phase_pct, 30000U,
                                         (uint8_t *)&hdr, s_rx.rx_payload,
                                         LINK_MAX_PAYLOAD_BYTES,
                                         framing_validate_hdr_iram, &plen, NULL);

        if (st != PHY_OK) {
            if (st == PHY_ERR_HDR_CRC || st == PHY_ERR_HDR_SYNC) {
                s_rx.stats.hdr_errors++;
            }

            if (s_rx.state != LINK_STATE_SEARCH) {
                int64_t now = now_ms();
                int64_t silent_ms = now - s_rx.last_valid_rx_ms;
                int64_t limit_ms  = s_rx.just_switched_cfg ? 80LL : (int64_t)LINK_RX_IDLE_TIMEOUT_MS;
                if (silent_ms >= limit_ms) {
                    rx_drop_to_search(s_rx.just_switched_cfg ? "new CFG verify timeout" : "silence timeout");
                }
                if ((now - s_rx.last_yield_ms) >= 1500LL) {
                    vTaskDelay(pdMS_TO_TICKS(2));
                    s_rx.last_yield_ms = now_ms();
                }
            } else {
                /* Yield briefly in SEARCH mode when bus is quiet */
                vTaskDelay(1);
                s_rx.last_yield_ms = now_ms();
            }
            continue;
        }

        /* Valid header received! Now verify payload CRC32 if payload present */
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

        /* Frame fully verified! Update activity timestamp */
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
                        s_rx.state                = LINK_STATE_TRAINING;
                        s_rx.stats.state          = LINK_STATE_TRAINING;
                        s_rx.active_profile       = LINK_PROFILE_BASE;
                        s_rx.rx_phase_pct         = 50U;
                        s_rx.stats.active_profile = LINK_PROFILE_BASE;
                        s_rx.stats.rx_phase_pct   = 50U;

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

            case FRAME_TYPE_PROBE_PREP: {
                if (plen == sizeof(payload_probe_prep_t)) {
                    payload_probe_prep_t prep;
                    memcpy(&prep, s_rx.rx_payload, sizeof(prep));
                    rx_handle_probe_prep(&hdr, &prep, prof, ack_prof);
                    s_rx.last_valid_rx_ms = now_ms();
                }
                break;
            }

            case FRAME_TYPE_CFG_SET: {
                if (plen == sizeof(payload_cfg_set_t)) {
                    payload_cfg_set_t cfg;
                    memcpy(&cfg, s_rx.rx_payload, sizeof(cfg));
                    if (cfg.new_profile < LINK_NUM_PROFILES) {
                        /* Reply ACK on OLD ack profile first, then atomically switch */
                        rx_send_reply(prof, ack_prof, FRAME_TYPE_ACK, ACK_FLAG_OK,
                                      hdr.seq, hdr.session_id, NULL, 0);
                        s_rx.active_profile       = cfg.new_profile;
                        s_rx.rx_phase_pct         = cfg.rx_phase_pct;
                        s_rx.state                = LINK_STATE_CONNECTED;
                        s_rx.just_switched_cfg    = true;
                        s_rx.last_valid_rx_ms     = now_ms();
                        s_rx.stats.active_profile = cfg.new_profile;
                        s_rx.stats.rx_phase_pct   = cfg.rx_phase_pct;
                        s_rx.stats.state          = LINK_STATE_CONNECTED;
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
                    /* Deliver to app consumer BEFORE sending ACK so that right after ACK finishes,
                     * Rx re-enters phy_recv_frame in <1 us (well inside TX's POST_ACK_GUARD)
                     * and never misses the next frame's preamble! */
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
                    /* Duplicate retransmission (previous ACK was lost) -> re-ACK, do NOT duplicate data */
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
 * Public System Start & Application Interface
 * ============================================================================ */
esp_err_t link_system_start(link_rx_frag_cb_t rx_cb, void *rx_user_ctx)
{
    memset(&s_tx, 0, sizeof(s_tx));
    memset(&s_rx, 0, sizeof(s_rx));
    framing_init();

    /* Initialize TX context (Core 0) */
    const phy_profile_t *base = link_get_profile(LINK_PROFILE_BASE);
    esp_err_t err = phy_port_init(&s_tx.port, LINK_TX_W0_GPIO, LINK_TX_W1_GPIO, base->default_drive);
    if (err != ESP_OK) return err;

    s_tx.state                = LINK_STATE_SEARCH;
    s_tx.session_id           = (uint8_t)((esp_random() & 0xFEU) | 1U);
    s_tx.tx_seq               = 1U;
    s_tx.active_profile       = LINK_PROFILE_BASE;
    s_tx.active_drive         = base->default_drive;
    s_tx.rx_phase_pct         = 50U;
    s_tx.last_yield_ms        = now_ms();
    s_tx.probeup_interval_ms  = LINK_PROBEUP_MIN_INTERVAL_MS;
    s_tx.stats.state          = LINK_STATE_SEARCH;
    s_tx.stats.active_profile = LINK_PROFILE_BASE;
    s_tx.stats.active_drive   = base->default_drive;
    s_tx.stats.rx_phase_pct   = 50U;
    framing_fill_stress_pattern(s_tx.stress_buf, LINK_PROBE_SUB_BYTES);
    s_tx.app_queue = xQueueCreate(4, sizeof(tx_app_req_t *));
    if (!s_tx.app_queue) return ESP_ERR_NO_MEM;

    /* Initialize RX context (Core 1) */
    err = phy_port_init(&s_rx.port, LINK_RX_W0_GPIO, LINK_RX_W1_GPIO, base->default_drive);
    if (err != ESP_OK) return err;

    s_rx.state                = LINK_STATE_SEARCH;
    s_rx.active_profile       = LINK_PROFILE_BASE;
    s_rx.rx_phase_pct         = 50U;
    s_rx.last_yield_ms        = now_ms();
    s_rx.stats.state          = LINK_STATE_SEARCH;
    s_rx.stats.active_profile = LINK_PROFILE_BASE;
    s_rx.stats.rx_phase_pct   = 50U;
    s_rx.rx_cb                = rx_cb;
    s_rx.rx_user_ctx          = rx_user_ctx;
    framing_fill_stress_pattern(s_rx.expected_stress, LINK_PROBE_SUB_BYTES);

    /* Launch Rx Task on Core 1 first so it is already listening when Tx starts */
    BaseType_t ok_rx = xTaskCreatePinnedToCore(
        link_rx_task, "link_rx_task", LINK_TASK_STACK_SIZE, NULL,
        LINK_RX_TASK_PRIO, NULL, LINK_RX_TASK_CORE);
    if (ok_rx != pdPASS) return ESP_FAIL;

    vTaskDelay(pdMS_TO_TICKS(20));

    BaseType_t ok_tx = xTaskCreatePinnedToCore(
        link_tx_task, "link_tx_task", LINK_TASK_STACK_SIZE, NULL,
        LINK_TX_TASK_PRIO, NULL, LINK_TX_TASK_CORE);
    if (ok_tx != pdPASS) return ESP_FAIL;

    return ESP_OK;
}

bool link_tx_wait_connected(uint32_t timeout_ms)
{
    int64_t dl = now_ms() + (int64_t)timeout_ms;
    while (now_ms() < dl) {
        if (s_tx.state == LINK_STATE_CONNECTED) {
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return (s_tx.state == LINK_STATE_CONNECTED);
}

esp_err_t link_tx_send_message(const uint8_t *data, size_t len, uint32_t timeout_ms)
{
    tx_app_req_t req = {
        .data       = data,
        .len        = len,
        .timeout_ms = timeout_ms,
        .done_sem   = xSemaphoreCreateBinary(),
        .result     = ESP_FAIL,
    };
    if (!req.done_sem) {
        return ESP_ERR_NO_MEM;
    }

    tx_app_req_t *ptr = &req;
    if (xQueueSend(s_tx.app_queue, &ptr, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        vSemaphoreDelete(req.done_sem);
        return ESP_ERR_TIMEOUT;
    }

    if (xSemaphoreTake(req.done_sem, pdMS_TO_TICKS(timeout_ms + 500U)) != pdTRUE) {
        /* Note: tx_deliver_message honors req.timeout_ms so it will finish cleanly */
        xSemaphoreTake(req.done_sem, portMAX_DELAY);
    }

    esp_err_t res = req.result;
    vSemaphoreDelete(req.done_sem);
    return res;
}

void link_tx_request_retrain(void)
{
    s_tx.retrain_requested = true;
}

void link_tx_get_stats(link_tx_stats_t *out)
{
    if (out) {
        *out = s_tx.stats;
    }
}

void link_rx_get_stats(link_rx_stats_t *out)
{
    if (out) {
        *out = s_rx.stats;
    }
}
