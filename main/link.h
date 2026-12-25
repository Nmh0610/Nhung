#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_timer.h"

/* 2 day tin hieu GPIO vat ly: W0 (32<->25), W1 (33<->26) */
#define TX_W0    GPIO_NUM_32
#define TX_W1    GPIO_NUM_33
#define RX_W0    GPIO_NUM_25
#define RX_W1    GPIO_NUM_26
#define RX_MASK0 ((1UL << RX_W0) | (1UL << RX_W1))

enum { CPU_MHZ = 240, PRE_PULSES = 5, NUM_PROFS = 5, PROF_BASE = 4, MAX_PL = 8192, HDR_SZ = 10, CRC_SZ = 4, PRB_LEN = 128 };
enum { PHY_2BIT_PAR = 0, PHY_DIFF_MAJ5 = 1 };
enum { F_HELLO = 1, F_HACK = 2, F_PROBE = 3, F_CFG = 4, F_DATA = 5, F_ACK = 6, F_NACK = 7 };
enum { FL_START = 1, FL_END = 2, FL_YIELD = 4 };

typedef enum { LINK_SEARCH = 0, LINK_TRAIN = 1, LINK_CONN = 2 } link_state_t;

typedef struct { const char *name; uint8_t mod; uint16_t max_pl; uint32_t sym_cyc, pre_h; } phy_prof_t;

/* Khung dieu khien: chi 10B Header (CRC-8); khung DATA: 10B Header + Payload XOR + CRC-32 */
typedef struct __attribute__((packed)) {
    uint8_t s0, s1, type, flags; uint16_t seq, plen; uint8_t sid, crc8;
} hdr_t;
_Static_assert(sizeof(hdr_t) == HDR_SZ, "10B");

typedef struct {
    link_state_t st;
    const char  *prof_name;
    uint32_t     raw_bps, retry, crc, drop, recov, down, up;
} link_info_t;

typedef void (*rx_cb_t)(const uint8_t *data, uint16_t len, bool start, bool end);

/* Giao dien noi bo giua 5 mo-dun: phy.c, frame.c, tx_task.c, rx_task.c, main.c */
extern const phy_prof_t g_profs[NUM_PROFS];
static inline int64_t  link_ms(void) { return esp_timer_get_time() / 1000LL; }
static inline uint8_t  link_ack_prof(uint8_t p) { return (p < PROF_BASE) ? (uint8_t)(p + 1U) : PROF_BASE; }
static inline uint32_t link_grd_us(uint8_t p, uint32_t b) { return b + (g_profs[p].sym_cyc + CPU_MHZ - 1U) / CPU_MHZ; }

/* 1. Tang vat ly (phy.c) */
esp_err_t phy_init_pins(gpio_num_t w0, gpio_num_t w1, bool tx);
void      phy_idle(bool tx);
uint32_t  phy_frame_us(uint8_t pid, uint16_t plen);
void      phy_send(bool tx, uint8_t pid, const uint8_t *h10, const uint8_t *pl, uint16_t len);
int       phy_recv(bool tx, uint8_t pid, uint32_t to_us, uint8_t *h10, uint8_t *pl, uint16_t max_pl, uint16_t *out_len);

/* 2. Dong khung, xao tron XOR & ROM CRC (frame.c) */
void frame_mk_hdr(hdr_t *h, uint8_t type, uint8_t fl, uint16_t seq, uint16_t plen, uint8_t sid);
bool frame_chk_hdr(const uint8_t *h, uint16_t *plen, uint16_t max_pl);
void frame_pack_pl(uint8_t *dst, const uint8_t *src, uint16_t plen, uint16_t seq);
bool frame_unpack_pl(uint8_t *buf, uint16_t plen, uint16_t seq);
void frame_fill_probe(uint8_t *dst, size_t len);

/* 3 & 4. Giao dien lien ket (tx_task.c & rx_task.c) */
void      tx_init_ctx(void);
uint32_t  rx_get_crc_err(void);
esp_err_t link_init(rx_cb_t cb);
void      link_wait(void);
esp_err_t link_send(const uint8_t *data, size_t len, uint32_t to_ms);
void      link_get_info(link_info_t *out);
