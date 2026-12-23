#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "esp_err.h"
#include "protocol_config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    LINK_STATE_SEARCH    = 0,  /* Dang tim ket noi tren kenh goc P5_25K_BASE */
    LINK_STATE_TRAINING  = 1,  /* Dang do tu dong chon bac toc do phu hop */
    LINK_STATE_CONNECTED = 2,  /* Da ket noi va dang truyen du lieu */
} link_state_t;

typedef struct {
    link_state_t state;
    uint8_t      active_profile;
    uint32_t     frames_sent;
    uint32_t     frames_acked;
    uint32_t     frames_retried;
    uint32_t     nacks_received;
    uint32_t     ack_timeouts;
    uint32_t     link_drops;
    uint32_t     link_recoveries;
    uint32_t     profile_stepdowns;
    uint32_t     profile_upgrades;
    uint64_t     payload_bytes_acked;
} link_tx_stats_t;

typedef struct {
    link_state_t state;
    uint8_t      active_profile;
    uint32_t     frames_received;
    uint32_t     frames_duplicate;
    uint32_t     crc_errors;
    uint32_t     hdr_errors;
    uint32_t     link_timeouts;
    uint32_t     msgs_delivered;
    uint64_t     payload_bytes_delivered;
} link_rx_stats_t;

/* Callback duoc goi tu Core 1 (Rx Task) moi khi nhan duoc 1 manh du lieu da xac thuc CRC */
typedef void (*link_rx_frag_cb_t)(const uint8_t *data, size_t len,
                                  bool is_msg_start, bool is_msg_end, void *user_ctx);

/* Khoi chay 2 Task doc lap: Tx Task (Core 0) va Rx Task (Core 1).
 * KHONG chia se bat ky bien trang thai/du lieu nao qua RAM giua 2 Task. */
esp_err_t link_system_start(link_rx_frag_cb_t rx_cb, void *rx_user_ctx);

/* Cho den khi ket noi thanh cong (da hoan tat Training) */
bool link_tx_wait_connected(uint32_t timeout_ms);

/* Gui 1 ban tin nhi phan kich thuoc bat ky (tu dong cat khung, dam bao dung noi dung + thu tu) */
esp_err_t link_tx_send_message(const uint8_t *data, size_t len, uint32_t timeout_ms);

/* Lay thong ke truc tiep tu phia Tx va phia Rx */
void link_tx_get_stats(link_tx_stats_t *out);
void link_rx_get_stats(link_rx_stats_t *out);

const char *link_state_str(link_state_t st);

#ifdef __cplusplus
}
#endif
