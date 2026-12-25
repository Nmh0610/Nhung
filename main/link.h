#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "esp_err.h"

typedef enum { LINK_SEARCH = 0, LINK_TRAIN = 1, LINK_CONN = 2 } link_state_t;

typedef struct {
    link_state_t st;
    const char  *prof_name;
    uint32_t     raw_bps, retry, crc, drop, recov, down, up;
} link_info_t;

typedef void (*rx_cb_t)(const uint8_t *data, uint16_t len, bool start, bool end);

esp_err_t link_init(rx_cb_t cb);
void      link_wait(void);
esp_err_t link_send(const uint8_t *data, size_t len, uint32_t to_ms);
void      link_get_info(link_info_t *out);
