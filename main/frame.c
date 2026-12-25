/* Mo-dun 2: Dong khung Header 10B, xao tron XOR & kiem loi ROM CRC-8 / CRC-32 */
#include "link.h"
#include <string.h>
#include "esp_attr.h"
#include "esp_rom_crc.h"

/* Chuoi khoa gia ngau nhien 16 byte dung xao tron XOR va tao mau thu Probe */
static const DRAM_ATTR uint8_t s_key[16] = {
    0x9B,0x4E,0xD2,0x75,0x1C,0xE8,0x63,0xA9,0x3D,0xF1,0x54,0x8A,0x26,0xC7,0x0F,0xB3
};

static void xor_buf(uint8_t *d, const uint8_t *s, size_t n, uint16_t seq) {
    uint32_t off = ((uint32_t)seq * 5U) & 15U;
    for (size_t i = 0; i < n; i++) d[i] = s[i] ^ s_key[(off + i) & 15U];
}

void frame_mk_hdr(hdr_t *h, uint8_t type, uint8_t fl, uint16_t seq, uint16_t plen, uint8_t sid) {
    *h = (hdr_t){ 0xA5, 0x5A, type, fl, seq, plen, sid, 0 };
    h->crc8 = esp_rom_crc8_be(0, (const uint8_t *)h, HDR_SZ - 1U);
}

bool IRAM_ATTR frame_chk_hdr(const uint8_t *h, uint16_t *plen, uint16_t max_pl) {
    if (h[0] != 0xA5 || h[1] != 0x5A || esp_rom_crc8_be(0, h, HDR_SZ - 1U) != h[HDR_SZ - 1U]) return false;
    uint16_t l = (uint16_t)h[6] | ((uint16_t)h[7] << 8);
    if (l > max_pl) return false;
    *plen = l;
    return true;
}

void frame_pack_pl(uint8_t *dst, const uint8_t *src, uint16_t plen, uint16_t seq) {
    xor_buf(dst, src, plen, seq);
    uint32_t c = esp_rom_crc32_le(0, dst, plen);
    memcpy(dst + plen, &c, CRC_SZ);
}

bool frame_unpack_pl(uint8_t *buf, uint16_t plen, uint16_t seq) {
    if (!plen) return true;
    uint32_t rx = 0;
    memcpy(&rx, buf + plen, CRC_SZ);
    if (rx != esp_rom_crc32_le(0, buf, plen)) return false;
    xor_buf(buf, buf, plen, seq);
    return true;
}

void frame_fill_probe(uint8_t *dst, size_t len) {
    for (size_t i = 0; i < len; i++) dst[i] = s_key[i & 15U] ^ (uint8_t)(i * 17U);
}
