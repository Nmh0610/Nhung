#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "protocol_config.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FRAME_SYNC0             (0xA5U)
#define FRAME_SYNC1             (0x5AU)
#define LINK_PROTO_VERSION      (0x01U)

/* Frame types */
typedef enum {
    FRAME_TYPE_HELLO        = 0x01,
    FRAME_TYPE_HELLO_ACK    = 0x02,
    FRAME_TYPE_PROBE_PREP   = 0x03,
    FRAME_TYPE_PROBE_REPORT = 0x04,
    FRAME_TYPE_CFG_SET      = 0x05,
    FRAME_TYPE_DATA         = 0x10,
    FRAME_TYPE_ACK          = 0x20,
    FRAME_TYPE_NACK         = 0x21,
    FRAME_TYPE_PING         = 0x22,
} frame_type_t;

/* DATA frame flags */
#define FRAME_FLAG_MSG_START    (1U << 0)
#define FRAME_FLAG_MSG_END      (1U << 1)

/* ACK / NACK flags */
#define ACK_FLAG_OK             (0x00U)
#define ACK_FLAG_DUP            (0x01U)
#define ACK_FLAG_YIELD          (0x02U) /* Flow-control hint: RX taking 2ms OS yield; TX pauses too */
#define NACK_FLAG_CRC_ERR       (0x01U)
#define NACK_FLAG_SEQ_ERR       (0x02U)
#define NACK_FLAG_RX_BUSY       (0x03U)

/* 10-byte wire header */
typedef struct __attribute__((packed)) {
    uint8_t  sync0;
    uint8_t  sync1;
    uint8_t  type;
    uint8_t  flags;
    uint16_t seq;
    uint16_t payload_len;
    uint8_t  session_id;
    uint8_t  hdr_crc8;
} link_frame_hdr_t;

_Static_assert(sizeof(link_frame_hdr_t) == LINK_FRAME_HDR_SIZE, "Header must be 10 bytes");

/* Control frame payloads */
typedef struct __attribute__((packed)) {
    uint8_t  proto_ver;
    uint8_t  reserved;
    uint16_t tx_seq;
} payload_hello_t;

typedef struct __attribute__((packed)) {
    uint8_t  proto_ver;
    uint8_t  resumed;          /* 1 if session matched and resumed seamlessly */
    uint16_t rx_expected_seq;
} payload_hello_ack_t;

typedef struct __attribute__((packed)) {
    uint8_t  cand_profile;
    uint8_t  cand_drive;
    uint8_t  num_phases;
    uint8_t  probe_id;
    uint16_t sub_len;
    uint16_t gap_us;
} payload_probe_prep_t;

typedef struct __attribute__((packed)) {
    uint8_t  probe_id;
    uint8_t  pass_mask;        /* Bit k set => phase k had 0 bit errors */
    uint8_t  best_phase_pct;   /* Optimal center-of-eye phase percentage */
    uint8_t  eye_width_pct;    /* Estimated error-free eye opening percentage */
    uint16_t total_bit_errors; /* Sum of bit errors across all phases */
    uint16_t ambig_count;      /* Differential invalid-state count (mode C) */
} payload_probe_report_t;

typedef struct __attribute__((packed)) {
    uint8_t  new_profile;
    uint8_t  new_drive;
    uint8_t  rx_phase_pct;
    uint8_t  reserved;
} payload_cfg_set_t;

/* Initialize fast DRAM Slice-by-4 CRC32 lookup tables (call once at boot) */
void framing_init(void);

/* Fast IRAM CRC8 (poly 0x07) */
uint8_t framing_crc8_iram(const uint8_t *data, size_t len);

/* ROM-accelerated CRC32 */
uint32_t framing_crc32(const uint8_t *data, size_t len);

/* Zero-overhead XOR whitening/scrambling (self-inverse) */
void framing_scramble_xor(uint8_t *dst, const uint8_t *src, size_t len, uint16_t seq);

/* Pack header + compute hdr_crc8; optionally scramble payload and append CRC32 */
void framing_build_frame(link_frame_hdr_t *out_hdr,
                         uint8_t *out_payload_and_crc,
                         frame_type_t type,
                         uint8_t flags,
                         uint16_t seq,
                         uint8_t session_id,
                         const uint8_t *raw_payload,
                         uint16_t payload_len,
                         bool scramble_payload);

/* Verify payload CRC32 and optionally descramble in-place */
bool framing_verify_and_extract_payload(uint8_t *payload_and_crc,
                                        uint16_t payload_len,
                                        uint16_t seq,
                                        bool was_scrambled);

/* IRAM on-the-fly header validator passed to phy_recv_frame */
bool framing_validate_hdr_iram(const uint8_t *hdr_bytes,
                               uint16_t *out_payload_len,
                               uint16_t max_payload_len);

/* Deterministic high-frequency + ISI + crosstalk + PRBS stress pattern for probing */
void framing_fill_stress_pattern(uint8_t *buf, size_t len);

/* Bit error counter for channel probing */
uint32_t framing_count_bit_errors(const uint8_t *a, const uint8_t *b, size_t len);

/* Analyze 5-bit pass mask into best center phase & eye opening width */
void framing_analyze_eye(uint8_t pass_mask, uint8_t *out_best_phase_pct, uint8_t *out_eye_width_pct);

#ifdef __cplusplus
}
#endif
