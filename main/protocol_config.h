#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 2 day tin hieu GPIO co dinh tren ESP32-WROOM-32:
 *   W0: GPIO 32 (Tx Core 0) <---> GPIO 25 (Rx Core 1)
 *   W1: GPIO 33 (Tx Core 0) <---> GPIO 26 (Rx Core 1) */
#define LINK_TX_W0_GPIO              (GPIO_NUM_32)
#define LINK_TX_W1_GPIO              (GPIO_NUM_33)
#define LINK_RX_W0_GPIO              (GPIO_NUM_25)
#define LINK_RX_W1_GPIO              (GPIO_NUM_26)
#define LINK_CPU_FREQ_MHZ            (240U)

/* 2 che do vat ly: song song 2 bit (nhanh) & gia vi sai 5 mau (day rat dai / BASE) */
typedef enum {
    PHY_MOD_2BIT_PAR  = 0,
    PHY_MOD_DIFF_MAJ5 = 1,
} phy_mod_t;

typedef struct {
    uint8_t          id;
    const char      *name;
    phy_mod_t        mod;
    uint32_t         sym_cycles;       /* Chu ky CPU 240 MHz cho 1 symbol */
    uint32_t         pre_half_cycles;  /* Do rong nua xung Preamble (1H) */
    uint32_t         hdr_gap_cycles;   /* Khoang nghi kiem tra CRC-8 Header */
    uint16_t         max_payload;      /* Tai toi da moi khung (byte) */
    uint32_t         raw_bps;          /* Toc do bit tho ly thuyet (bit/s) */
    gpio_drive_cap_t drive;            /* Dong lai chan GPIO */
    uint8_t          ack_profile_id;   /* Bac cham an toan de phan hoi ACK */
} phy_profile_t;

/* 5 bac toc do tu 5.93 Mbps xuong 25 kbps (boi so 3 chu ky CPU = bus APB 80 MHz) */
#define LINK_NUM_PROFILES            (5U)
#define LINK_PROFILE_FASTEST         (0U)
#define LINK_PROFILE_BASE            (4U)

/* Kich thuoc khung & tham so giao thuc */
#define LINK_MAX_PAYLOAD_BYTES       (8192U)
#define LINK_FRAME_HDR_SIZE          (10U)
#define LINK_FRAME_CRC32_SIZE        (4U)
#define LINK_PROBE_NUM_FRAMES        (3U)
#define LINK_PROBE_PAYLOAD_BYTES     (128U)

/* Khoang an toan dao chieu ban song cong & nguong loi / phuc hoi */
#define LINK_TURNAROUND_GUARD_US     (25U)
#define LINK_POST_ACK_GUARD_US       (20U)
#define LINK_TX_MAX_RETRIES_FRAME    (6U)
#define LINK_TX_CONSEC_TO_DOWN       (5U)
#define LINK_RX_IDLE_TIMEOUT_MS      (400U)
#define LINK_HELLO_INTERVAL_MS       (40U)
#define LINK_ADAPT_WIN_SIZE          (16U)
#define LINK_STEPDOWN_ERR_THRESH     (3U)

/* Cau hinh 2 FreeRTOS Task doc lap tren 2 nhan */
#define LINK_TX_TASK_CORE            (0)
#define LINK_RX_TASK_CORE            (1)
#define LINK_TASK_PRIO               (5)
#define LINK_TASK_STACK_SIZE         (8192)

extern const phy_profile_t g_phy_profiles[LINK_NUM_PROFILES];

static inline const phy_profile_t *link_get_profile(uint8_t id)
{
    return &g_phy_profiles[(id < LINK_NUM_PROFILES) ? id : LINK_PROFILE_BASE];
}

#ifdef __cplusplus
}
#endif
