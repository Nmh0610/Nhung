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
 * GPIO Pin Configuration (from Kconfig, optimal defaults for ESP32-WROOM-32)
 *   Wire 0: GPIO 32 (TX) <-----> GPIO 25 (RX)
 *   Wire 1: GPIO 33 (TX) <-----> GPIO 26 (RX)
 * ============================================================================ */
#define LINK_TX_W0_GPIO         ((gpio_num_t)CONFIG_LINK_TX_GPIO_W0)
#define LINK_TX_W1_GPIO         ((gpio_num_t)CONFIG_LINK_TX_GPIO_W1)
#define LINK_RX_W0_GPIO         ((gpio_num_t)CONFIG_LINK_RX_GPIO_W0)
#define LINK_RX_W1_GPIO         ((gpio_num_t)CONFIG_LINK_RX_GPIO_W1)

/* CPU clock assumptions (configured to 240 MHz in sdkconfig.defaults) */
#define LINK_CPU_FREQ_MHZ       (240U)
#define LINK_US_TO_CYCLES(us)   ((uint32_t)(us) * LINK_CPU_FREQ_MHZ)

/* ============================================================================
 * PHY Modulation Modes
 * ============================================================================ */
typedef enum {
    PHY_MOD_2BIT_PAR  = 0,  /* 2 bits/symbol parallel, single center-eye sample */
    PHY_MOD_2BIT_MAJ3 = 1,  /* 2 bits/symbol parallel, 3-point bitwise majority vote */
    PHY_MOD_DIFF_MAJ5 = 2,  /* 1 bit/symbol pseudo-differential (01/10), 5-point vote */
} phy_mod_t;

/* ============================================================================
 * Rate Profile Descriptor
 * ============================================================================ */
typedef struct {
    uint8_t        id;
    const char    *name;
    phy_mod_t      mod;
    uint32_t       sym_cycles;       /* CPU cycles per symbol @ 240 MHz */
    uint32_t       pre_half_cycles;  /* Half-period of preamble anchor pulses */
    uint32_t       hdr_gap_cycles;   /* Gap between header and payload for on-the-fly CRC8 */
    uint16_t       max_payload;      /* Optimal max payload bytes for this profile */
    uint32_t       raw_bps;          /* Nominal raw wire bitrate (bits/sec) */
    gpio_drive_cap_t default_drive;  /* Default GPIO drive strength */
    uint8_t        ack_profile_id;   /* Conservative profile used for ACK/NACK return */
} phy_profile_t;

#define LINK_NUM_PROFILES       (12U)
#define LINK_PROFILE_FASTEST    (0U)
#define LINK_PROFILE_BASE       (11U)  /* Ultra-reliable 40 kbps Diff-Maj5 discovery profile */

/* Maximum payload / frame buffer sizing */
#define LINK_MAX_PAYLOAD_BYTES  (16384U)
#define LINK_FRAME_HDR_SIZE     (10U)
#define LINK_FRAME_CRC32_SIZE   (4U)
#define LINK_MAX_WIRE_BYTES     (LINK_FRAME_HDR_SIZE + LINK_MAX_PAYLOAD_BYTES + LINK_FRAME_CRC32_SIZE)

/* ============================================================================
 * Channel Probing & Eye-Margin Sweep Parameters
 * ============================================================================ */
#define LINK_PROBE_PHASES       (5U)
#define LINK_PROBE_SUB_BYTES    (64U)   /* 512 bits per phase point */
#define LINK_PROBE_GAP_US       (240U)  /* Gap between phase sub-bursts */
#define LINK_PROBE_PREP_GUARD_US (160U) /* Delay after PROBE_PREP ACK before burst 0 */

/* ============================================================================
 * Half-Duplex Turnaround & Timeout Timing Parameters
 * ============================================================================ */
#define LINK_TURNAROUND_GUARD_US    (18U)   /* Base guard before RX drives ACK (+ 1 symbol margin) */
#define LINK_POST_ACK_GUARD_US      (14U)   /* Base guard after TX receives ACK (+ 1 symbol margin) */

/* Link recovery & adaptation thresholds */
#define LINK_TX_MAX_RETRIES_FRAME   (6U)    /* Retries before triggering step-down / re-search */
#define LINK_TX_CONSEC_TO_DOWN      (5U)    /* Consecutive ACK timeouts => LINK DOWN */
#define LINK_RX_IDLE_TIMEOUT_MS     (350U)  /* RX returns to BASE SEARCH if silent > 350 ms */
#define LINK_HELLO_INTERVAL_MS      (40U)   /* Beacon interval while searching */
#define LINK_ADAPT_WIN_SIZE         (16U)   /* Sliding window for runtime FER tracking */
#define LINK_STEPDOWN_ERR_THRESH    (3U)    /* >= 3 errored frames in window => step down */
#define LINK_PROBEUP_CLEAN_FRAMES   (120U)  /* Clean frames before probing one step faster */
#define LINK_PROBEUP_MIN_INTERVAL_MS (2500U)/* Minimum interval between upward probes */

/* Task configuration (pinned to two distinct cores) */
#define LINK_TX_TASK_CORE           (0)
#define LINK_RX_TASK_CORE           (1)
#define LINK_TX_TASK_PRIO           (5)
#define LINK_RX_TASK_PRIO           (5)
#define LINK_TASK_STACK_SIZE        (8192)

/* Global read-only profile table & phase sweep grid */
extern const phy_profile_t g_phy_profiles[LINK_NUM_PROFILES];
extern const uint8_t       g_probe_phase_pct[LINK_PROBE_PHASES];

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
