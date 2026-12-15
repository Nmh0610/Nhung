#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/gpio.h"
#include "protocol_config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    LINK_STATE_SEARCH    = 0,  /* Searching / disconnected, listening or beaconing on BASE */
    LINK_STATE_TRAINING  = 1,  /* Running 5-point eye-margin channel characterization */
    LINK_STATE_CONNECTED = 2,  /* Active data link with runtime adaptation */
} link_state_t;

typedef struct {
    link_state_t     state;
    uint8_t          active_profile;
    gpio_drive_cap_t active_drive;
    uint8_t          rx_phase_pct;
    uint8_t          last_eye_width_pct;
    uint32_t         frames_sent;
    uint32_t         frames_acked;
    uint32_t         frames_retried;
    uint32_t         nacks_received;
    uint32_t         ack_timeouts;
    uint32_t         link_drops;
    uint32_t         link_recoveries;
    uint32_t         profile_stepdowns;
    uint32_t         profile_upgrades;
    uint64_t         payload_bytes_acked;
} link_tx_stats_t;

typedef struct {
    link_state_t     state;
    uint8_t          active_profile;
    uint8_t          rx_phase_pct;
    uint32_t         frames_received;
    uint32_t         frames_duplicate;
    uint32_t         crc_errors;
    uint32_t         hdr_errors;
    uint32_t         link_timeouts;
    uint32_t         msgs_delivered;
    uint64_t         payload_bytes_delivered;
} link_rx_stats_t;

/* Callback invoked on Core 1 (Rx Task) when a verified ordered data fragment arrives */
typedef void (*link_rx_frag_cb_t)(const uint8_t *data, size_t len,
                                  bool is_msg_start, bool is_msg_end, void *user_ctx);

/* Initialize & start independent Tx Task (Core 0) and Rx Task (Core 1).
 * Tx Task and Rx Task share ZERO protocol state in RAM; all link traffic flows
 * strictly over the two external physical GPIO wires. */
esp_err_t link_system_start(link_rx_frag_cb_t rx_cb, void *rx_user_ctx);

/* Wait until Tx Task achieves LINK_STATE_CONNECTED (after auto-training) */
bool link_tx_wait_connected(uint32_t timeout_ms);

/* Blocking send of an arbitrary binary message (0 bytes up to megabytes).
 * Automatically segments to current adaptive profile's max_payload and guarantees
 * exact content, size, and order (even across mid-transfer rate changes or hot-plug!). */
esp_err_t link_tx_send_message(const uint8_t *data, size_t len, uint32_t timeout_ms);

/* Request Tx Task to run an immediate channel re-training cycle (optional diagnostic) */
void link_tx_request_retrain(void);

/* Snapshot live statistics from TX or RX side */
void link_tx_get_stats(link_tx_stats_t *out);
void link_rx_get_stats(link_rx_stats_t *out);

const char *link_state_str(link_state_t st);
const char *link_drive_str(gpio_drive_cap_t drv);

#ifdef __cplusplus
}
#endif
