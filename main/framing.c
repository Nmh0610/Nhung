#include "framing.h"

#include <string.h>
#include "esp_attr.h"

/* ============================================================================
 * Module 3: Dong khung 10 byte, CRC-8, CRC-32 chuan IEEE 802.3 va Xao tron XOR
 * ============================================================================ */

static DRAM_ATTR uint8_t  s_crc8_table[256];
static DRAM_ATTR uint32_t s_crc32_table[256];
static bool               s_tables_ready = false;

/* Chuoi khoa xao tron 64 byte (giup tranh chuoi toan 0x00 hoac 0xFF keo dai) */
static const DRAM_ATTR uint8_t s_whiten_key[64] = {
    0x9B,0x4E,0xD2,0x75,0x1C,0xE8,0x63,0xA9,0x3D,0xF1,0x54,0x8A,0x26,0xC7,0x0F,0xB3,
    0x7A,0xE2,0x19,0x84,0x5D,0x36,0xCB,0x90,0x47,0xAE,0xF5,0x28,0x61,0xD9,0x0C,0xB6,
    0xE4,0x39,0x8F,0x52,0xC1,0x17,0xAD,0x68,0xF3,0x2C,0x95,0x40,0x7E,0xBA,0x05,0xDF,
    0x23,0x9C,0x67,0xD0,0x4B,0xB8,0x1E,0x85,0x59,0xEA,0x31,0xC4,0x72,0x09,0xF6,0xAD,
};

void framing_init(void)
{
    if (s_tables_ready) {
        return;
    }

    /* Tao bang tra CRC-8 (da thuc x^8 + x^2 + x + 1 = 0x07) */
    for (uint32_t i = 0; i < 256U; i++) {
        uint8_t c = (uint8_t)i;
        for (int b = 0; b < 8; b++) {
            c = (c & 0x80U) ? (uint8_t)((c << 1) ^ 0x07U) : (uint8_t)(c << 1);
        }
        s_crc8_table[i] = c;
    }

    /* Tao bang tra CRC-32 chuan IEEE 802.3 (da thuc dao 0xEDB88320) */
    for (uint32_t i = 0; i < 256U; i++) {
        uint32_t c = i;
        for (int b = 0; b < 8; b++) {
            c = (c & 1U) ? ((c >> 1) ^ 0xEDB88320UL) : (c >> 1);
        }
        s_crc32_table[i] = c;
    }

    s_tables_ready = true;
}

uint8_t IRAM_ATTR framing_crc8_iram(const uint8_t *data, size_t len)
{
    uint8_t crc = 0x00U;
    for (size_t i = 0; i < len; i++) {
        crc = s_crc8_table[crc ^ data[i]];
    }
    return crc;
}

uint32_t IRAM_ATTR framing_crc32(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFUL;
    for (size_t i = 0; i < len; i++) {
        crc = s_crc32_table[(crc ^ data[i]) & 0xFFU] ^ (crc >> 8);
    }
    return crc ^ 0xFFFFFFFFUL;
}

void IRAM_ATTR framing_scramble_xor(uint8_t *dst, const uint8_t *src, size_t len, uint16_t seq)
{
    /* Dich vi tri bat dau theo seq de moi khung co mau bit can bang khac nhau */
    uint32_t off = ((uint32_t)seq * 7U) & 63U;
    for (size_t i = 0; i < len; i++) {
        dst[i] = src[i] ^ s_whiten_key[(off + i) & 63U];
    }
}

void framing_build_frame(link_frame_hdr_t *out_hdr,
                         uint8_t *out_payload_and_crc,
                         frame_type_t type,
                         uint8_t flags,
                         uint16_t seq,
                         uint8_t session_id,
                         const uint8_t *raw_payload,
                         uint16_t payload_len,
                         bool scramble_payload)
{
    out_hdr->sync0       = FRAME_SYNC0;
    out_hdr->sync1       = FRAME_SYNC1;
    out_hdr->type        = (uint8_t)type;
    out_hdr->flags       = flags;
    out_hdr->seq         = seq;
    out_hdr->payload_len = payload_len;
    out_hdr->session_id  = session_id;
    out_hdr->hdr_crc8    = framing_crc8_iram((const uint8_t *)out_hdr, LINK_FRAME_HDR_SIZE - 1U);

    if (payload_len > 0 && raw_payload != NULL && out_payload_and_crc != NULL) {
        if (scramble_payload) {
            framing_scramble_xor(out_payload_and_crc, raw_payload, payload_len, seq);
        } else {
            memcpy(out_payload_and_crc, raw_payload, payload_len);
        }
        uint32_t crc = framing_crc32(out_payload_and_crc, payload_len);
        memcpy(out_payload_and_crc + payload_len, &crc, LINK_FRAME_CRC32_SIZE);
    }
}

bool framing_verify_and_extract_payload(uint8_t *payload_and_crc,
                                        uint16_t payload_len,
                                        uint16_t seq,
                                        bool was_scrambled)
{
    if (payload_len == 0) {
        return true;
    }

    uint32_t rx_crc = 0;
    memcpy(&rx_crc, payload_and_crc + payload_len, LINK_FRAME_CRC32_SIZE);
    uint32_t calc_crc = framing_crc32(payload_and_crc, payload_len);
    if (rx_crc != calc_crc) {
        return false;
    }

    if (was_scrambled) {
        framing_scramble_xor(payload_and_crc, payload_and_crc, payload_len, seq);
    }
    return true;
}

bool IRAM_ATTR framing_validate_hdr_iram(const uint8_t *hdr_bytes,
                                         uint16_t *out_payload_len,
                                         uint16_t max_payload_len)
{
    if (hdr_bytes[0] != FRAME_SYNC0 || hdr_bytes[1] != FRAME_SYNC1) {
        return false;
    }
    uint8_t calc = framing_crc8_iram(hdr_bytes, LINK_FRAME_HDR_SIZE - 1U);
    if (calc != hdr_bytes[LINK_FRAME_HDR_SIZE - 1U]) {
        return false;
    }

    uint16_t plen = (uint16_t)hdr_bytes[6] | ((uint16_t)hdr_bytes[7] << 8);
    if (plen > max_payload_len) {
        return false;
    }
    if (out_payload_len) {
        *out_payload_len = plen;
    }
    return true;
}

void framing_fill_probe_pattern(uint8_t *buf, size_t len)
{
    /* Mau kiem thu gom cac truong hop kho nhat: dao trang thai nhanh, toan 0, toan 1, PRBS */
    const uint8_t fixed[] = {
        0x55, 0xAA, 0x33, 0xCC, 0x0F, 0xF0, 0x00, 0xFF,
        0xA5, 0x5A, 0x01, 0x80, 0x7E, 0x81, 0xAA, 0x55
    };
    uint32_t st = 0x13579BDFUL;
    for (size_t i = 0; i < len; i++) {
        if (i < sizeof(fixed)) {
            buf[i] = fixed[i];
        } else {
            st ^= st << 13;
            st ^= st >> 17;
            st ^= st << 5;
            buf[i] = (uint8_t)(st & 0xFFU);
        }
    }
}
