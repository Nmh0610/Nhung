#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "driver/gpio.h"
#include "sdkconfig.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * Cau hinh 2 day tin hieu GPIO vat ly (mac dinh cho ESP32-WROOM-32)
 *   Day 0 (W0): GPIO 32 (Tx Core 0) <-----> GPIO 25 (Rx Core 1)
 *   Day 1 (W1): GPIO 33 (Tx Core 0) <-----> GPIO 26 (Rx Core 1)
 * ============================================================================ */
#define LINK_TX_W0_GPIO             ((gpio_num_t)CONFIG_LINK_TX_GPIO_W0)
#define LINK_TX_W1_GPIO             ((gpio_num_t)CONFIG_LINK_TX_GPIO_W1)
#define LINK_RX_W0_GPIO             ((gpio_num_t)CONFIG_LINK_RX_GPIO_W0)
#define LINK_RX_W1_GPIO             ((gpio_num_t)CONFIG_LINK_RX_GPIO_W1)

/* Tan so CPU ESP32 (240 MHz trong sdkconfig.defaults) */
#define LINK_CPU_FREQ_MHZ           (240U)

/* ============================================================================
 * 3 che do truyen vat ly (tu nhanh -> chong nhieu day sieu dai)
 * ============================================================================ */
typedef enum {
    PHY_MOD_2BIT_PAR  = 0,  /* Song song 2 bit/lan, lay 1 mau giua bit (day ngan/vua) */
    PHY_MOD_2BIT_MAJ3 = 1,  /* Song song 2 bit/lan, lay 3 mau bau da so (day dai) */
    PHY_MOD_DIFF_MAJ5 = 2,  /* Gia vi sai 1 bit/lan (01/10), lay 5 mau da so (day sieu dai) */
} phy_mod_t;

/* ============================================================================
 * Cau truc mo ta 1 bac toc do (Profile)
 * ============================================================================ */
typedef struct {
    uint8_t          id;
    const char      *name;
    phy_mod_t        mod;
    uint32_t         sym_cycles;       /* So chu ky CPU 240MHz cho 1 symbol */
    uint32_t         pre_half_cycles;  /* Do rong 1 xung Preamble (1H) */
    uint32_t         hdr_gap_cycles;   /* Khoang nghi giua Header va Payload */
    uint16_t         max_payload;      /* Kich thuoc payload toi da 1 khung (byte) */
    uint32_t         raw_bps;          /* Toc do tho ly thuyet (bit/giay) */
    gpio_drive_cap_t default_drive;    /* Dong lai chan GPIO mac dinh */
    uint8_t          ack_profile_id;   /* Bac cham an toan dung de tra ACK */
} phy_profile_t;

/* 8 bac toc do tu P0 (14.55 Mbps) xuong P7 (25 kbps - kenh goc BASE) */
#define LINK_NUM_PROFILES           (8U)
#define LINK_PROFILE_FASTEST        (0U)
#define LINK_PROFILE_BASE           (7U)

/* Kich thuoc khung truyen (toi da 16 KB tren day ngan de toi da hoa Goodput) */
#define LINK_MAX_PAYLOAD_BYTES      (16384U)
#define LINK_FRAME_HDR_SIZE         (10U)
#define LINK_FRAME_CRC32_SIZE       (4U)

/* Tham so do kenh tu dong (gui 3 khung thu 256 byte co CRC-32) */
#define LINK_PROBE_NUM_FRAMES       (3U)
#define LINK_PROBE_PAYLOAD_BYTES    (256U)

/* Khoang an toan dao chieu ban song cong (micro-giay) */
#define LINK_TURNAROUND_GUARD_US    (25U)
#define LINK_POST_ACK_GUARD_US      (20U)

/* Nguong tu thich nghi & phuc hoi khi dut day */
#define LINK_TX_MAX_RETRIES_FRAME   (6U)    /* So lan gui lai toi da 1 khung */
#define LINK_TX_CONSEC_TO_DOWN      (5U)    /* Mat 5 ACK lien tiep -> LINK DOWN */
#define LINK_RX_IDLE_TIMEOUT_MS     (400U)  /* Rx im lang > 400 ms -> ve SEARCH */
#define LINK_HELLO_INTERVAL_MS      (40U)   /* Chu ky phat HELLO khi tim ket noi */
#define LINK_ADAPT_WIN_SIZE         (16U)   /* Cua so theo doi 16 khung gan nhat */
#define LINK_STEPDOWN_ERR_THRESH    (3U)    /* >= 3 khung loi / 16 khung -> ha bac */
#define LINK_PROBEUP_CLEAN_FRAMES   (200U)  /* 200 khung sach lien tiep -> thu len bac */
#define LINK_PROBEUP_MIN_INTERVAL_MS (5000U)/* Khoang cach toi thieu giua 2 lan thu len bac */

/* Cau hinh 2 Task chay doc lap tren 2 nhan CPU */
#define LINK_TX_TASK_CORE           (0)
#define LINK_RX_TASK_CORE           (1)
#define LINK_TX_TASK_PRIO           (5)
#define LINK_RX_TASK_PRIO           (5)
#define LINK_TASK_STACK_SIZE        (8192)

/* Bang 6 Profile chi doc (dinh nghia trong phy_fast_io.c) */
extern const phy_profile_t g_phy_profiles[LINK_NUM_PROFILES];

static inline const phy_profile_t *link_get_profile(uint8_t id)
{
    if (id >= LINK_NUM_PROFILES) {
        id = LINK_PROFILE_BASE;
    }
    return &g_phy_profiles[id];
}

#ifdef __cplusplus
}
#endif
