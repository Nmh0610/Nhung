#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "link_layer.h"

static const char *TAG = "A2W_APP";

#define BLK_SIZE   (32768U)

/* Ngu canh kiem chung phia thu (Core 1 callback) */
static enum { MODE_CAPTURE = 0, MODE_STREAM = 1 } s_mode = MODE_CAPTURE;
static uint8_t           s_cap_buf[BLK_SIZE];
static size_t            s_cap_len = 0;
static bool              s_cap_ovf = false;
static SemaphoreHandle_t s_cap_sem = NULL;

static uint32_t s_rx_blk_id = 0, s_rx_off = 0, s_rx_prbs = 0;
static bool     s_rx_corrupt = false;
static volatile uint32_t s_ok_blks = 0, s_bad_blks = 0;
static volatile uint64_t s_ok_bytes = 0;

static uint8_t s_tx_buf[BLK_SIZE];

static inline uint32_t prbs_seed(uint32_t blk_id)
{
    return (0x9E3779B9UL * (blk_id + 1UL)) ^ 0xA55A1234UL;
}

static void fill_prbs(uint8_t *dst, size_t len, uint32_t blk_id)
{
    uint32_t st = prbs_seed(blk_id);
    size_t i = 0;
    if (len >= 4U) {
        memcpy(dst, &blk_id, 4U);
        i = 4U;
    }
    for (; i < len; i++) {
        st ^= st << 13; st ^= st >> 17; st ^= st << 5;
        dst[i] = (uint8_t)st;
    }
}

static void on_rx_fragment(const uint8_t *data, uint16_t len, bool is_start, bool is_end, void *ctx)
{
    (void)ctx;
    if (s_mode == MODE_CAPTURE) {
        if (is_start) { s_cap_len = 0; s_cap_ovf = false; }
        if (s_cap_len + len <= sizeof(s_cap_buf)) {
            if (len > 0) memcpy(s_cap_buf + s_cap_len, data, len);
            s_cap_len += len;
        } else {
            s_cap_ovf = true;
        }
        if (is_end && s_cap_sem) xSemaphoreGive(s_cap_sem);
        return;
    }

    /* MODE_STREAM: kiem chung tung byte luong 32 KB PRBS tai Core 1 */
    uint16_t i = 0;
    if (is_start) {
        s_rx_off = 0;
        s_rx_corrupt = (len < 4U);
        if (len >= 4U) {
            memcpy(&s_rx_blk_id, data, 4U);
            s_rx_prbs = prbs_seed(s_rx_blk_id);
            i = 4U;
        }
    }
    uint32_t st = s_rx_prbs;
    for (; i < len; i++) {
        st ^= st << 13; st ^= st >> 17; st ^= st << 5;
        if (data[i] != (uint8_t)st) s_rx_corrupt = true;
    }
    s_rx_prbs = st;
    s_rx_off += len;

    if (is_end) {
        if (!s_rx_corrupt && s_rx_off == BLK_SIZE) { s_ok_blks++; s_ok_bytes += BLK_SIZE; }
        else                                       { s_bad_blks++; }
    }
}

static bool test1_case(const char *name, const uint8_t *buf, size_t len)
{
    while (xSemaphoreTake(s_cap_sem, 0) == pdTRUE) {}
    esp_err_t err = link_tx_send_message(buf, len, 10000);
    bool got = (err == ESP_OK) && (xSemaphoreTake(s_cap_sem, pdMS_TO_TICKS(5000)) == pdTRUE);
    bool ok  = got && !s_cap_ovf && (s_cap_len == len) && (len == 0 || memcmp(s_cap_buf, buf, len) == 0);
    ESP_LOGI(TAG, "  [%s] %-30s | len=%5u B", ok ? "PASS" : "FAIL", name, (unsigned)len);
    return ok;
}

static void run_test1_integrity(void)
{
    ESP_LOGI(TAG, "=== TEST 1: Arbitrary Binary Integrity (10 cases) ===");
    s_mode = MODE_CAPTURE;
    int pass = 0;

    pass += test1_case("0B empty message", NULL, 0);

    uint8_t b1[1] = { 0x00 };
    pass += test1_case("1B single 0x00", b1, 1);

    uint8_t b2[2] = { 0xA5, 0x5A };
    pass += test1_case("2B embedded Sync 0xA55A", b2, 2);

    uint8_t b17[17] = { 0x00,0xFF,0xA5,0x5A,0x55,0xAA,0x01,0x80,0x7F,0xFE,0x00,0x00,0xFF,0xFF,0x33,0xCC,0x99 };
    pass += test1_case("17B unaligned + Sync + edges", b17, 17);

    for (size_t i = 0; i < 256; i++) s_tx_buf[i] = (uint8_t)i;
    pass += test1_case("256B full byte alphabet", s_tx_buf, 256);

    memset(s_tx_buf, 0x00, 1024);
    pass += test1_case("1024B all 0x00 (DC stress)", s_tx_buf, 1024);

    memset(s_tx_buf, 0xFF, 1024);
    pass += test1_case("1024B all 0xFF (DC stress)", s_tx_buf, 1024);

    const uint8_t xt[4] = { 0x55, 0xAA, 0x33, 0xCC };
    for (size_t i = 0; i < 1024; i++) s_tx_buf[i] = xt[i & 3];
    pass += test1_case("1024B crosstalk stress", s_tx_buf, 1024);

    fill_prbs(s_tx_buf, 4099, 777);
    pass += test1_case("4099B multi-frag prime PRBS", s_tx_buf, 4099);

    fill_prbs(s_tx_buf, BLK_SIZE, 999);
    pass += test1_case("32768B large binary transfer", s_tx_buf, BLK_SIZE);

    ESP_LOGI(TAG, "Integrity Result: %d / 10 PASSED", pass);
}

void app_main(void)
{
    ESP_LOGI(TAG, "======================================================");
    ESP_LOGI(TAG, "  ESP32-WROOM-32 Adaptive 2-Wire Link (Ban Rut Gon)");
    ESP_LOGI(TAG, "  Profiles: 5 (5.93 Mbps -> 25 kbps) | 2-Wire GPIO");
    ESP_LOGI(TAG, "  Wiring  : W0 GPIO32<->25 | W1 GPIO33<->26");
    ESP_LOGI(TAG, "======================================================");

    s_cap_sem = xSemaphoreCreateBinary();
    ESP_ERROR_CHECK(link_system_start(on_rx_fragment, NULL));

    while (!link_tx_wait_connected(2000)) {
        ESP_LOGW(TAG, "Waiting for physical 2-wire connection (32<->25, 33<->26)...");
    }

    /* 1. Kiem thu 10 mau nhi phan bien */
    run_test1_integrity();

    /* 2. Do Goodput lien tuc trong 5 giay */
    ESP_LOGI(TAG, "=== TEST 2: Goodput Benchmark (5000 ms) ===");
    s_mode = MODE_STREAM;
    s_rx_blk_id = 0; s_ok_blks = 0; s_bad_blks = 0; s_ok_bytes = 0;

    uint32_t tx_blk = 0;
    int64_t  t0     = esp_timer_get_time();
    while ((esp_timer_get_time() - t0) < 5000000LL) {
        fill_prbs(s_tx_buf, BLK_SIZE, tx_blk);
        if (link_tx_send_message(s_tx_buf, BLK_SIZE, 15000) == ESP_OK) tx_blk++;
    }
    double sec  = (double)(esp_timer_get_time() - t0) / 1e6;
    double mbps = ((double)s_ok_bytes * 8.0) / (sec * 1e6);
    link_tx_stats_t ts; link_rx_stats_t rs;
    link_tx_get_stats(&ts); link_rx_get_stats(&rs);
    const phy_profile_t *cp = link_get_profile(ts.active_profile);

    ESP_LOGI(TAG, "  Profile : %s (raw %.2f Mbps)", cp->name, (double)cp->raw_bps / 1e6);
    ESP_LOGI(TAG, "  Verified: %llu bytes (%lu OK, %lu BAD) in %.3f s",
             (unsigned long long)s_ok_bytes, (unsigned long)s_ok_blks, (unsigned long)s_bad_blks, sec);
    ESP_LOGI(TAG, "  GOODPUT : %.3f Mbps | Efficiency: %.1f%%", mbps, (mbps * 1e6 / cp->raw_bps) * 100.0);

    /* 3. Truyen lien tuc & giam sat Hot-Plug moi 2 giay */
    ESP_LOGI(TAG, "=== TEST 3: Live Stream & Hot-Plug Monitor ===");
    int64_t  last_t = esp_timer_get_time();
    uint64_t last_b = s_ok_bytes;
    while (true) {
        fill_prbs(s_tx_buf, BLK_SIZE, tx_blk);
        if (link_tx_send_message(s_tx_buf, BLK_SIZE, 3000) == ESP_OK) tx_blk++;

        int64_t now = esp_timer_get_time();
        if ((now - last_t) >= 2000000LL) {
            double gp = ((double)(s_ok_bytes - last_b) * 8.0) / ((double)(now - last_t));
            link_tx_get_stats(&ts); link_rx_get_stats(&rs);
            ESP_LOGI(TAG, "[LIVE] %-9s %-12s | goodput=%6.3f Mbps | ok=%lu bad=%lu | retry=%lu crc=%lu drop=%lu recov=%lu down=%lu",
                     link_state_str(ts.state), link_get_profile(ts.active_profile)->name, gp,
                     (unsigned long)s_ok_blks, (unsigned long)s_bad_blks,
                     (unsigned long)ts.frames_retried, (unsigned long)rs.crc_errors,
                     (unsigned long)ts.link_drops, (unsigned long)ts.link_recoveries,
                     (unsigned long)ts.profile_stepdowns);
            last_t = now;
            last_b = s_ok_bytes;
        }
    }
}
