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
#define LINK_PROTO_VERSION      (0x02U)

/* Cac loai goi tin trong giao thuc */
typedef enum {
    FRAME_TYPE_HELLO        = 0x01, /* Tim ket noi tren kenh goc BASE */
    FRAME_TYPE_HELLO_ACK    = 0x02, /* Xac nhan ket noi + dong bo seq */
    FRAME_TYPE_PROBE_REQ    = 0x03, /* Bao Rx chuan bi thu 1 bac toc do moi */
    FRAME_TYPE_PROBE_DATA   = 0x04, /* Goi du lieu mau kiem thu kenh */
    FRAME_TYPE_CFG_SET      = 0x05, /* Lenh chuyen sang bac toc do moi */
    FRAME_TYPE_DATA         = 0x10, /* Khung du lieu chinh cua nguoi dung */
    FRAME_TYPE_ACK          = 0x20, /* Xac nhan nhan thanh cong */
    FRAME_TYPE_NACK         = 0x21, /* Bao loi CRC hoac sai so thu tu */
    FRAME_TYPE_PING         = 0x22, /* Kiem tra ket noi con song (keepalive) */
} frame_type_t;

/* Co cua khung DATA (danh dau dau va cuoi ban tin lon) */
#define FRAME_FLAG_MSG_START    (1U << 0)
#define FRAME_FLAG_MSG_END      (1U << 1)

/* Co cua ACK / NACK */
#define ACK_FLAG_OK             (0x00U)
#define ACK_FLAG_DUP            (0x01U) /* Khung trung (ACK truoc bi mat) */
#define ACK_FLAG_YIELD          (0x02U) /* Bao Tx nghi 3ms de ca 2 nhan nuoi Watchdog */
#define NACK_FLAG_CRC_ERR       (0x01U)
#define NACK_FLAG_SEQ_ERR       (0x02U)

/* Header 10 byte co dinh dung cho moi khung */
typedef struct __attribute__((packed)) {
    uint8_t  sync0;        /* 0xA5 */
    uint8_t  sync1;        /* 0x5A */
    uint8_t  type;         /* frame_type_t */
    uint8_t  flags;        /* Co START/END hoac co ACK/NACK */
    uint16_t seq;          /* So thu tu khung chong mat/trung goi */
    uint16_t payload_len;  /* So byte du lieu goc (khong tinh 4 byte CRC32) */
    uint8_t  session_id;   /* Ma phien de phuc hoi khi rut/cam day */
    uint8_t  hdr_crc8;     /* Ma kiem tra CRC-8 cho 9 byte dau */
} link_frame_hdr_t;

_Static_assert(sizeof(link_frame_hdr_t) == LINK_FRAME_HDR_SIZE, "Header must be 10 bytes");

/* Payload cac goi dieu khien */
typedef struct __attribute__((packed)) {
    uint8_t  proto_ver;
    uint8_t  reserved;
    uint16_t tx_seq;
} payload_hello_t;

typedef struct __attribute__((packed)) {
    uint8_t  proto_ver;
    uint8_t  resumed;          /* 1 neu khop phien cu -> noi tiep khong mat du lieu */
    uint16_t rx_expected_seq;
} payload_hello_ack_t;

typedef struct __attribute__((packed)) {
    uint8_t  cand_profile;     /* Bac toc do can do thu */
    uint8_t  num_frames;       /* So khung thu can gui (mac dinh 3) */
} payload_probe_req_t;

typedef struct __attribute__((packed)) {
    uint8_t  new_profile;      /* Bac toc do moi can chuyen sang */
    uint8_t  sample_phase_pct; /* Pha lay mau toi uu (%) chon sau Probe (42/50/58) */
} payload_cfg_set_t;

/* Khoi tao bang tra CRC-8 va CRC-32 chuan IEEE 802.3 (goi 1 lan khi boot) */
void framing_init(void);

/* Tinh CRC-8 (da thuc 0x07) cho Header (dat trong IRAM) */
uint8_t framing_crc8_iram(const uint8_t *data, size_t len);

/* Tinh CRC-32 chuan IEEE 802.3 (da thuc 0xEDB88320) cho Payload */
uint32_t framing_crc32(const uint8_t *data, size_t len);

/* Xao tron / giai xao tron du lieu bang phep XOR (tu nghich dao) */
void framing_scramble_xor(uint8_t *dst, const uint8_t *src, size_t len, uint16_t seq);

/* Dong goi khung: tao Header + CRC-8; tuy chon xao tron Payload + gan CRC-32 */
void framing_build_frame(link_frame_hdr_t *out_hdr,
                         uint8_t *out_payload_and_crc,
                         frame_type_t type,
                         uint8_t flags,
                         uint16_t seq,
                         uint8_t session_id,
                         const uint8_t *raw_payload,
                         uint16_t payload_len,
                         bool scramble_payload);

/* Kiem tra CRC-32 va tuy chon giai xao tron tai cho */
bool framing_verify_and_extract_payload(uint8_t *payload_and_crc,
                                        uint16_t payload_len,
                                        uint16_t seq,
                                        bool was_scrambled);

/* Ham kiem tra nhanh Header 10 byte ngay trong khoang hdr_gap (IRAM) */
bool framing_validate_hdr_iram(const uint8_t *hdr_bytes,
                               uint16_t *out_payload_len,
                               uint16_t max_payload_len);

/* Tao chuoi mau kiem thu da dang (0x00, 0xFF, 0x55, 0xAA, PRBS) dung khi do kenh */
void framing_fill_probe_pattern(uint8_t *buf, size_t len);

#ifdef __cplusplus
}
#endif
