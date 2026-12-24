#include "framing.h"

#include <string.h>
#include "esp_attr.h"

/* ============================================================================
 * Module 3: Dong khung 10 byte, CRC-8, ma kiem tra toan ven 32-bit 4 nhanh
 *           song song gop xao tron XOR 32-bit (xu ly 16 byte/luot)
 * ============================================================================ */

static DRAM_ATTR uint8_t s_crc8_table[256];
static bool              s_tables_ready = false;

/* Chuoi khoa xao tron 256 byte lap lai 2 lan (512 byte, can le 4 byte)
 * de phep XOR theo tu 32-bit khong can kiem tra vong lai o cuoi bang */
static const DRAM_ATTR __attribute__((aligned(4))) uint8_t s_whiten_key[512] = {
    0x9B,0x4E,0xD2,0x75,0x1C,0xE8,0x63,0xA9,0x3D,0xF1,0x54,0x8A,0x26,0xC7,0x0F,0xB3,
    0x7A,0xE2,0x19,0x84,0x5D,0x36,0xCB,0x90,0x47,0xAE,0xF5,0x28,0x61,0xD9,0x0C,0xB6,
    0xE4,0x39,0x8F,0x52,0xC1,0x17,0xAD,0x68,0xF3,0x2C,0x95,0x40,0x7E,0xBA,0x05,0xDF,
    0x23,0x9C,0x67,0xD0,0x4B,0xB8,0x1E,0x85,0x59,0xEA,0x31,0xC4,0x72,0x09,0xF6,0xAD,
    0x5A,0xC3,0x16,0x89,0xE7,0x32,0x9F,0x44,0xB1,0x6C,0x07,0xDA,0x2F,0x78,0xF4,0xA1,
    0x8C,0x15,0xBE,0x49,0xD6,0x63,0x2A,0xF7,0x0E,0x91,0x54,0xC8,0x73,0x3D,0xE1,0xA6,
    0x37,0xAC,0x51,0xE6,0x8B,0x12,0xC9,0x74,0x2D,0xF8,0x65,0x9E,0x43,0xB0,0x0A,0xD5,
    0xD8,0x41,0x96,0x2B,0x7C,0xE5,0x30,0xA7,0x5E,0xC9,0x14,0x83,0xFA,0x6F,0x02,0xBD,
    0x64,0xF9,0x2E,0xB7,0x0C,0x93,0x58,0xCE,0x81,0x1A,0xD3,0x46,0xAB,0x72,0x3F,0xE0,
    0xB5,0x2C,0x79,0xE0,0x4D,0xD4,0x8F,0x16,0x63,0xAA,0x35,0xFC,0x91,0x08,0x5B,0xC2,
    0x1F,0x86,0xDB,0x42,0xA9,0x70,0x3B,0xE4,0x5D,0xC6,0x93,0x0E,0x67,0xF2,0x21,0xB8,
    0xC4,0x5D,0x08,0x91,0x3A,0xE3,0x76,0xAF,0x18,0x85,0xDA,0x43,0x6E,0xF7,0x2C,0xB5,
    0x49,0xD0,0x85,0x1C,0xE7,0x7E,0x23,0xBA,0x61,0xF8,0x3D,0xA4,0x0B,0x92,0x57,0xCE,
    0xF2,0x6B,0x1E,0x87,0x54,0xCD,0x38,0xA1,0x0C,0x95,0x42,0xDB,0x70,0xE9,0x26,0xBF,
    0xA3,0x3A,0x6F,0xF6,0x19,0x80,0xD5,0x4C,0x27,0xBE,0x91,0x08,0x5D,0xC4,0x7B,0xE2,
    0x0D,0x94,0xC1,0x58,0xB3,0x2A,0x67,0xFE,0x89,0x10,0x45,0xDC,0x3B,0xA2,0x71,0xE8,
    /* Ban sao thu 2 (chi so 256..511) */
    0x9B,0x4E,0xD2,0x75,0x1C,0xE8,0x63,0xA9,0x3D,0xF1,0x54,0x8A,0x26,0xC7,0x0F,0xB3,
    0x7A,0xE2,0x19,0x84,0x5D,0x36,0xCB,0x90,0x47,0xAE,0xF5,0x28,0x61,0xD9,0x0C,0xB6,
    0xE4,0x39,0x8F,0x52,0xC1,0x17,0xAD,0x68,0xF3,0x2C,0x95,0x40,0x7E,0xBA,0x05,0xDF,
    0x23,0x9C,0x67,0xD0,0x4B,0xB8,0x1E,0x85,0x59,0xEA,0x31,0xC4,0x72,0x09,0xF6,0xAD,
    0x5A,0xC3,0x16,0x89,0xE7,0x32,0x9F,0x44,0xB1,0x6C,0x07,0xDA,0x2F,0x78,0xF4,0xA1,
    0x8C,0x15,0xBE,0x49,0xD6,0x63,0x2A,0xF7,0x0E,0x91,0x54,0xC8,0x73,0x3D,0xE1,0xA6,
    0x37,0xAC,0x51,0xE6,0x8B,0x12,0xC9,0x74,0x2D,0xF8,0x65,0x9E,0x43,0xB0,0x0A,0xD5,
    0xD8,0x41,0x96,0x2B,0x7C,0xE5,0x30,0xA7,0x5E,0xC9,0x14,0x83,0xFA,0x6F,0x02,0xBD,
    0x64,0xF9,0x2E,0xB7,0x0C,0x93,0x58,0xCE,0x81,0x1A,0xD3,0x46,0xAB,0x72,0x3F,0xE0,
    0xB5,0x2C,0x79,0xE0,0x4D,0xD4,0x8F,0x16,0x63,0xAA,0x35,0xFC,0x91,0x08,0x5B,0xC2,
    0x1F,0x86,0xDB,0x42,0xA9,0x70,0x3B,0xE4,0x5D,0xC6,0x93,0x0E,0x67,0xF2,0x21,0xB8,
    0xC4,0x5D,0x08,0x91,0x3A,0xE3,0x76,0xAF,0x18,0x85,0xDA,0x43,0x6E,0xF7,0x2C,0xB5,
    0x49,0xD0,0x85,0x1C,0xE7,0x7E,0x23,0xBA,0x61,0xF8,0x3D,0xA4,0x0B,0x92,0x57,0xCE,
    0xF2,0x6B,0x1E,0x87,0x54,0xCD,0x38,0xA1,0x0C,0x95,0x42,0xDB,0x70,0xE9,0x26,0xBF,
    0xA3,0x3A,0x6F,0xF6,0x19,0x80,0xD5,0x4C,0x27,0xBE,0x91,0x08,0x5D,0xC4,0x7B,0xE2,
    0x0D,0x94,0xC1,0x58,0xB3,0x2A,0x67,0xFE,0x89,0x10,0x45,0xDC,0x3B,0xA2,0x71,0xE8,
};

#define FCS_P1  (0x9E3779B1UL)
#define FCS_P2  (0x85EBCA77UL)
#define FCS_P3  (0xC2B2AE3DUL)

static inline IRAM_ATTR uint32_t rotl32(uint32_t x, uint32_t r)
{
    return (x << r) | (x >> (32U - r));
}

static inline IRAM_ATTR uint32_t fcs_finalize(uint32_t h0, uint32_t h1, uint32_t h2, uint32_t h3, size_t len)
{
    uint32_t h = rotl32(h0, 1) + rotl32(h1, 7) + rotl32(h2, 12) + rotl32(h3, 18) + (uint32_t)len;
    h ^= h >> 15;
    h *= FCS_P2;
    h ^= h >> 13;
    h *= FCS_P3;
    h ^= h >> 16;
    return h;
}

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

uint32_t IRAM_ATTR __attribute__((optimize("O3")))
framing_crc32(const uint8_t *data, size_t len)
{
    uint32_t h0 = 0x165667B1UL;
    uint32_t h1 = 0x9E3779B1UL;
    uint32_t h2 = 0x85EBCA77UL;
    uint32_t h3 = 0xC2B2AE3DUL;
    size_t i = 0;

    if (((uintptr_t)data & 3U) == 0U) {
        const uint32_t *p32 = (const uint32_t *)data;
        size_t words = len >> 2;
        size_t w = 0;
        for (; w + 4U <= words; w += 4U) {
            h0 = rotl32(h0 ^ p32[w + 0U], 13) * FCS_P1;
            h1 = rotl32(h1 ^ p32[w + 1U], 13) * FCS_P1;
            h2 = rotl32(h2 ^ p32[w + 2U], 13) * FCS_P1;
            h3 = rotl32(h3 ^ p32[w + 3U], 13) * FCS_P1;
        }
        for (; w < words; w++) {
            h0 = rotl32(h0 ^ p32[w], 13) * FCS_P1;
        }
        i = words << 2;
    }

    for (; i < len; i++) {
        h0 = rotl32(h0 ^ ((uint32_t)data[i] * FCS_P3), 11) * FCS_P1;
    }
    return fcs_finalize(h0, h1, h2, h3, len);
}

void IRAM_ATTR __attribute__((optimize("O3")))
framing_scramble_xor(uint8_t *dst, const uint8_t *src, size_t len, uint16_t seq)
{
    uint32_t off = ((uint32_t)seq * 20U) & 0xFCU;
    size_t i = 0;

    if ((((uintptr_t)dst | (uintptr_t)src) & 3U) == 0U) {
        uint32_t       *d32 = (uint32_t *)dst;
        const uint32_t *s32 = (const uint32_t *)src;
        const uint32_t *k32 = (const uint32_t *)(s_whiten_key + off);
        size_t words = len >> 2;
        for (size_t w = 0; w < words; w++) {
            d32[w] = s32[w] ^ k32[w & 63U];
        }
        i = words << 2;
    }

    for (; i < len; i++) {
        dst[i] = src[i] ^ s_whiten_key[off + (i & 0xFFU)];
    }
}

/* Gop xao tron XOR 32-bit va tinh FCS 32-bit 4 nhanh trong 1 luot duyet (phia TX) */
static uint32_t IRAM_ATTR __attribute__((optimize("O3")))
framing_scramble_and_crc32(uint8_t *dst, const uint8_t *src, size_t len, uint16_t seq)
{
    uint32_t off = ((uint32_t)seq * 20U) & 0xFCU;
    uint32_t h0 = 0x165667B1UL;
    uint32_t h1 = 0x9E3779B1UL;
    uint32_t h2 = 0x85EBCA77UL;
    uint32_t h3 = 0xC2B2AE3DUL;
    size_t i = 0;

    if ((((uintptr_t)dst | (uintptr_t)src) & 3U) == 0U) {
        uint32_t       *d32 = (uint32_t *)dst;
        const uint32_t *s32 = (const uint32_t *)src;
        const uint32_t *k32 = (const uint32_t *)(s_whiten_key + off);
        size_t words = len >> 2;
        size_t w = 0;
        for (; w + 4U <= words; w += 4U) {
            uint32_t kw = w & 60U;
            uint32_t v0 = s32[w + 0U] ^ k32[kw + 0U];
            uint32_t v1 = s32[w + 1U] ^ k32[kw + 1U];
            uint32_t v2 = s32[w + 2U] ^ k32[kw + 2U];
            uint32_t v3 = s32[w + 3U] ^ k32[kw + 3U];
            d32[w + 0U] = v0;
            d32[w + 1U] = v1;
            d32[w + 2U] = v2;
            d32[w + 3U] = v3;
            h0 = rotl32(h0 ^ v0, 13) * FCS_P1;
            h1 = rotl32(h1 ^ v1, 13) * FCS_P1;
            h2 = rotl32(h2 ^ v2, 13) * FCS_P1;
            h3 = rotl32(h3 ^ v3, 13) * FCS_P1;
        }
        for (; w < words; w++) {
            uint32_t v = s32[w] ^ k32[w & 63U];
            d32[w] = v;
            h0 = rotl32(h0 ^ v, 13) * FCS_P1;
        }
        i = words << 2;
    }

    for (; i < len; i++) {
        uint8_t b = src[i] ^ s_whiten_key[off + (i & 0xFFU)];
        dst[i] = b;
        h0 = rotl32(h0 ^ ((uint32_t)b * FCS_P3), 11) * FCS_P1;
    }
    return fcs_finalize(h0, h1, h2, h3, len);
}

/* Gop tinh FCS 32-bit 4 nhanh va giai xao tron tai cho trong 1 luot duyet (phia RX) */
static uint32_t IRAM_ATTR __attribute__((optimize("O3")))
framing_crc32_and_descramble(uint8_t *buf, size_t len, uint16_t seq)
{
    uint32_t off = ((uint32_t)seq * 20U) & 0xFCU;
    uint32_t h0 = 0x165667B1UL;
    uint32_t h1 = 0x9E3779B1UL;
    uint32_t h2 = 0x85EBCA77UL;
    uint32_t h3 = 0xC2B2AE3DUL;
    size_t i = 0;

    if (((uintptr_t)buf & 3U) == 0U) {
        uint32_t       *b32 = (uint32_t *)buf;
        const uint32_t *k32 = (const uint32_t *)(s_whiten_key + off);
        size_t words = len >> 2;
        size_t w = 0;
        for (; w + 4U <= words; w += 4U) {
            uint32_t kw = w & 60U;
            uint32_t v0 = b32[w + 0U];
            uint32_t v1 = b32[w + 1U];
            uint32_t v2 = b32[w + 2U];
            uint32_t v3 = b32[w + 3U];
            h0 = rotl32(h0 ^ v0, 13) * FCS_P1;
            h1 = rotl32(h1 ^ v1, 13) * FCS_P1;
            h2 = rotl32(h2 ^ v2, 13) * FCS_P1;
            h3 = rotl32(h3 ^ v3, 13) * FCS_P1;
            b32[w + 0U] = v0 ^ k32[kw + 0U];
            b32[w + 1U] = v1 ^ k32[kw + 1U];
            b32[w + 2U] = v2 ^ k32[kw + 2U];
            b32[w + 3U] = v3 ^ k32[kw + 3U];
        }
        for (; w < words; w++) {
            uint32_t v = b32[w];
            h0 = rotl32(h0 ^ v, 13) * FCS_P1;
            b32[w] = v ^ k32[w & 63U];
        }
        i = words << 2;
    }

    for (; i < len; i++) {
        uint8_t b = buf[i];
        h0 = rotl32(h0 ^ ((uint32_t)b * FCS_P3), 11) * FCS_P1;
        buf[i] = b ^ s_whiten_key[off + (i & 0xFFU)];
    }
    return fcs_finalize(h0, h1, h2, h3, len);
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
        uint32_t crc;
        if (scramble_payload) {
            crc = framing_scramble_and_crc32(out_payload_and_crc, raw_payload, payload_len, seq);
        } else {
            memcpy(out_payload_and_crc, raw_payload, payload_len);
            crc = framing_crc32(out_payload_and_crc, payload_len);
        }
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
    uint32_t calc_crc = was_scrambled
                            ? framing_crc32_and_descramble(payload_and_crc, payload_len, seq)
                            : framing_crc32(payload_and_crc, payload_len);
    return (rx_crc == calc_crc);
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
