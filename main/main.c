#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "link.h"

static const char *TAG = "APP";
#define BLK_SZ 32768U

static bool s_stream, s_ovf, s_bad;
static uint8_t s_cap[BLK_SZ], s_txbuf[BLK_SZ];
static size_t s_cap_len, s_rx_off;
static uint32_t s_prbs;
static volatile uint32_t s_ok_blk, s_bad_blk;
static volatile uint64_t s_ok_bytes;
static SemaphoreHandle_t s_sem;

static inline uint32_t seed_of(uint32_t id) { return (0x9E3779B9UL * (id + 1UL)) ^ 0xA55A1234UL; }
static inline uint32_t prbs_next(uint32_t s) { s ^= s << 13; s ^= s >> 17; return s ^ (s << 5); }
static void make_prbs(uint8_t *d, size_t n, uint32_t id) {
    uint32_t s = seed_of(id); size_t i = 0;
    if (n >= 4U) { memcpy(d, &id, 4U); i = 4U; }
    for (; i < n; i++) { s = prbs_next(s); d[i] = (uint8_t)s; }
}

static void on_rx(const uint8_t *d, uint16_t len, bool st, bool en) {
    if (!s_stream) {
        if (st) { s_cap_len = 0; s_ovf = false; }
        if (s_cap_len + len <= BLK_SZ) { if (len) memcpy(s_cap + s_cap_len, d, len); s_cap_len += len; } else s_ovf = true;
        if (en) xSemaphoreGive(s_sem);
        return;
    }
    uint16_t i = 0;
    if (st) { s_rx_off = 0; s_bad = (len < 4U); if (len >= 4U) { uint32_t id; memcpy(&id, d, 4U); s_prbs = seed_of(id); i = 4U; } }
    uint32_t s = s_prbs;
    for (; i < len; i++) { s = prbs_next(s); if (d[i] != (uint8_t)s) s_bad = true; }
    s_prbs = s; s_rx_off += len;
    if (en) { if (!s_bad && s_rx_off == BLK_SZ) { s_ok_blk++; s_ok_bytes += BLK_SZ; } else s_bad_blk++; }
}

static int run_case(const char *nm, const uint8_t *b, size_t n) {
    while (xSemaphoreTake(s_sem, 0) == pdTRUE) {}
    bool ok = (link_send(b, n, 15000) == ESP_OK) && (xSemaphoreTake(s_sem, pdMS_TO_TICKS(5000)) == pdTRUE)
           && !s_ovf && s_cap_len == n && (n == 0 || memcmp(s_cap, b, n) == 0);
    ESP_LOGI(TAG, "  [%s] %-18s (%u B)", ok ? "PASS" : "FAIL", nm, (unsigned)n);
    return ok ? 1 : 0;
}

static void tx_app_task(void *arg) {
    (void)arg;
    ESP_LOGI(TAG, "Waiting for 2-wire connection (GPIO32<->25, GPIO33<->26)...");
    link_wait();

    /* TEST 1: 10 mau nhi phan bien (noi dung, kich thuoc, thu tu) */
    ESP_LOGI(TAG, "--- TEST 1: Binary Integrity (10 cases) ---");
    uint8_t b1[1] = {0}, b2[2] = {0xA5, 0x5A};
    uint8_t b17[17] = {0,0xFF,0xA5,0x5A,0x55,0xAA,1,0x80,0x7F,0xFE,0,0,0xFF,0xFF,0x33,0xCC,0x99};
    int pass = run_case("0B empty", NULL, 0) + run_case("1B 0x00", b1, 1) + run_case("2B 0xA55A", b2, 2) + run_case("17B unaligned", b17, 17);
    for (size_t i = 0; i < 256; i++) s_txbuf[i] = (uint8_t)i;
    pass += run_case("256B all bytes", s_txbuf, 256);
    memset(s_txbuf, 0x00, 1024); pass += run_case("1KB all 0x00", s_txbuf, 1024);
    memset(s_txbuf, 0xFF, 1024); pass += run_case("1KB all 0xFF", s_txbuf, 1024);
    const uint8_t xt[4] = {0x55, 0xAA, 0x33, 0xCC};
    for (size_t i = 0; i < 1024; i++) s_txbuf[i] = xt[i & 3];
    pass += run_case("1KB crosstalk", s_txbuf, 1024);
    make_prbs(s_txbuf, 4099, 77);   pass += run_case("4099B prime PRBS", s_txbuf, 4099);
    make_prbs(s_txbuf, BLK_SZ, 99); pass += run_case("32KB large binary", s_txbuf, BLK_SZ);
    ESP_LOGI(TAG, "Integrity Result: %d / 10 PASSED", pass);

    /* TEST 2: Do Goodput 5 giay */
    ESP_LOGI(TAG, "--- TEST 2: Goodput Benchmark (5 s) ---");
    s_stream = true; s_ok_blk = 0; s_bad_blk = 0; s_ok_bytes = 0;
    uint32_t bid = 0; int64_t t0 = esp_timer_get_time();
    while (esp_timer_get_time() - t0 < 5000000LL) { make_prbs(s_txbuf, BLK_SZ, bid); if (link_send(s_txbuf, BLK_SZ, 15000) == ESP_OK) bid++; }
    double gp = (s_ok_bytes * 8.0) / (double)(esp_timer_get_time() - t0);
    link_info_t in; link_get_info(&in);
    ESP_LOGI(TAG, "  %s | %llu B (%lu OK, %lu BAD) | GOODPUT=%.3f Mbps (%.1f%%)",
             in.prof_name, (unsigned long long)s_ok_bytes, (unsigned long)s_ok_blk, (unsigned long)s_bad_blk, gp, (gp * 1e6 / in.raw_bps) * 100.0);

    /* TEST 3: Live stream & Hot-Plug moi 2 giay */
    ESP_LOGI(TAG, "--- TEST 3: Live Stream & Hot-Plug Monitor ---");
    int64_t lt = esp_timer_get_time(); uint64_t lb = s_ok_bytes;
    static const char *st_s[3] = { "SEARCH", "TRAIN", "CONNECTED" };
    while (true) {
        make_prbs(s_txbuf, BLK_SZ, bid);
        if (link_send(s_txbuf, BLK_SZ, 3000) == ESP_OK) bid++;
        int64_t now = esp_timer_get_time();
        if (now - lt >= 2000000LL) {
            link_get_info(&in);
            ESP_LOGI(TAG, "[LIVE] %-9s %-12s | goodput=%5.3f Mbps | ok=%lu bad=%lu | retry=%lu crc=%lu drop=%lu recov=%lu down=%lu up=%lu",
                     st_s[in.st], in.prof_name, ((s_ok_bytes - lb) * 8.0) / (double)(now - lt), (unsigned long)s_ok_blk,
                     (unsigned long)s_bad_blk, (unsigned long)in.retry, (unsigned long)in.crc, (unsigned long)in.drop,
                     (unsigned long)in.recov, (unsigned long)in.down, (unsigned long)in.up);
            lt = now; lb = s_ok_bytes;
        }
    }
}

void app_main(void) {
    ESP_LOGI(TAG, "=== ESP32 2-Wire Adaptive Link (Ban Gon) | W0:32<->25, W1:33<->26 ===");
    s_sem = xSemaphoreCreateBinary();
    ESP_ERROR_CHECK(link_init(on_rx));
    xTaskCreatePinnedToCore(tx_app_task, "tx_task", 8192, NULL, 5, NULL, 0);
}
