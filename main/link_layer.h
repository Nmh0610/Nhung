#pragma once

#include "protocol_config.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    LINK_STATE_SEARCH    = 0,
    LINK_STATE_TRAINING  = 1,
    LINK_STATE_CONNECTED = 2,
} link_state_t;

typedef struct {
    link_state_t state;
    uint8_t      active_profile;
    uint32_t     frames_sent;
    uint32_t     frames_acked;
    uint32_t     frames_retried;
    uint32_t     nacks_received;
    uint32_t     link_drops;
    uint32_t     link_recoveries;
    uint32_t     profile_stepdowns;
} link_tx_stats_t;

typedef struct {
    link_state_t state;
    uint8_t      active_profile;
    uint32_t     frames_received;
    uint32_t     crc_errors;
    uint32_t     hdr_errors;
} link_rx_stats_t;

typedef void (*link_rx_frag_cb_t)(const uint8_t *data, uint16_t len,
                                  bool msg_start, bool msg_end, void *user_ctx);

esp_err_t   link_system_start(link_rx_frag_cb_t rx_cb, void *rx_user_ctx);
bool        link_tx_wait_connected(uint32_t timeout_ms);
esp_err_t   link_tx_send_message(const uint8_t *data, size_t len, uint32_t timeout_ms);
void        link_tx_get_stats(link_tx_stats_t *out);
void        link_rx_get_stats(link_rx_stats_t *out);
const char *link_state_str(link_state_t st);

#ifdef __cplusplus
}
#endif
