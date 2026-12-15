#include "app_tests.h"

#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "link_layer.h"
#include "protocol_config.h"

static const char *TAG = "APP_TEST";

#define MAX_TEST_MSG_BYTES   (32768U)
#define STREAM_BLOCK_BYTES   (32768U)
#define STREAM_MAGIC         (0x54535431UL) /* "TST1" */

/* ============================================================================
 * RX Verifier State (Application Consumer above Rx Task)
 * ============================================================================ */
typedef enum {
    RX_MODE_CAPTURE_EXACT = 0, /* Captures complete message for byte-by-byte test compare */
    RX_MODE_STREAM_VERIFY = 1, /* On-the-fly verification of continuous PRBS stream blocks */
} rx_verify_mode_t;

static struct {
    rx_verify_mode_t  mode;
    SemaphoreHandle_t msg_ready_sem;

    /* Exact capture buffer (Test 1) */
    uint8_t          *cap_buf;
    size_t            cap_len;
    bool              cap_overflow;
    bool              in_msg;

    /* Continuous stream verifier (Tests 2 & 3) */
    uint32_t          expected_block_id;
    size_t            stream_cur_offset;
    uint32_t          stream_cur_lfsr;
    uint8_t           stream_hdr_buf[8];
    bool              stream_block_bad;
    uint32_t          stream_blocks_ok;
    uint32_t          stream_blocks_bad;
    uint64_t          stream_bytes_verified;
} s_vfy;

static inline uint32_t lfsr_step(uint32_t s)
{
    /* Fast xorshift32 PRNG for deterministic binary stream generation */
    s ^= s << 13;
    s ^= s >> 17;
    s ^= s << 5;
    return s;
}

static void fill_prbs_block(uint8_t *buf, size_t len, uint32_t block_id)
{
    uint32_t magic = STREAM_MAGIC;
    memcpy(buf, &magic, 4);
    memcpy(buf + 4, &block_id, 4);

    uint32_t st = block_id * 2654435761UL ^ 0xA55A1357UL;
    if (st == 0) st = 0x12345678UL;

    /* 4x unrolled 32-bit word PRBS generation (16 bytes/iter, full arbitrary binary stream) */
    uint32_t *w32 = (uint32_t *)(buf + 8);
    size_t words  = (len - 8U) >> 2;
    size_t w = 0;
    for (; w + 4U <= words; w += 4U) {
        st = lfsr_step(st); w32[w + 0U] = st;
        st = lfsr_step(st); w32[w + 1U] = st;
        st = lfsr_step(st); w32[w + 2U] = st;
        st = lfsr_step(st); w32[w + 3U] = st;
    }
    for (; w < words; w++) {
        st = lfsr_step(st);
        w32[w] = st;
    }
    for (size_t i = 8U + (words << 2); i < len; i++) {
        st = lfsr_step(st);
        buf[i] = (uint8_t)(st & 0xFFU);
    }
}

/* Callback invoked from Core 1 (Rx Task) whenever a verified ordered fragment arrives */
static void on_rx_fragment(const uint8_t *data, size_t len,
                           bool is_msg_start, bool is_msg_end, void *user_ctx)
{
    (void)user_ctx;

    if (s_vfy.mode == RX_MODE_CAPTURE_EXACT) {
        if (is_msg_start) {
            s_vfy.cap_len      = 0;
            s_vfy.cap_overflow = false;
            s_vfy.in_msg       = true;
        }
        if (s_vfy.in_msg) {
            if (s_vfy.cap_len + len <= MAX_TEST_MSG_BYTES) {
                if (len > 0) {
                    memcpy(s_vfy.cap_buf + s_vfy.cap_len, data, len);
                    s_vfy.cap_len += len;
                }
            } else {
                s_vfy.cap_overflow = true;
            }
            if (is_msg_end) {
                s_vfy.in_msg = false;
                xSemaphoreGive(s_vfy.msg_ready_sem);
            }
        }
        return;
    }

    /* Streaming on-the-fly 32-bit word verification (100% bit-exact content + size + order) */
    if (is_msg_start) {
        s_vfy.stream_cur_offset = 0;
        s_vfy.stream_block_bad  = false;
    }

    size_t i = 0;
    /* Parse 8-byte block header (magic + block_id) */
    while (i < len && s_vfy.stream_cur_offset < 8U) {
        size_t pos = s_vfy.stream_cur_offset++;
        s_vfy.stream_hdr_buf[pos] = data[i++];
        if (pos == 7U) {
            uint32_t magic = 0, bid = 0;
            memcpy(&magic, s_vfy.stream_hdr_buf, 4);
            memcpy(&bid, s_vfy.stream_hdr_buf + 4, 4);
            if (magic != STREAM_MAGIC || bid != s_vfy.expected_block_id) {
                s_vfy.stream_block_bad = true;
            }
            uint32_t st = bid * 2654435761UL ^ 0xA55A1357UL;
            if (st == 0) st = 0x12345678UL;
            s_vfy.stream_cur_lfsr = st;
        }
    }

    /* Fast 4x unrolled 32-bit word verification path (checks every single bit of every word) */
    if (i < len && (s_vfy.stream_cur_offset & 3U) == 0U && (((uintptr_t)(data + i) & 3U) == 0U)) {
        size_t words = (len - i) >> 2;
        const uint32_t *w32 = (const uint32_t *)(data + i);
        uint32_t st = s_vfy.stream_cur_lfsr;
        uint32_t diff_acc = 0;
        size_t w = 0;
        for (; w + 4U <= words; w += 4U) {
            st = lfsr_step(st); diff_acc |= (w32[w + 0U] ^ st);
            st = lfsr_step(st); diff_acc |= (w32[w + 1U] ^ st);
            st = lfsr_step(st); diff_acc |= (w32[w + 2U] ^ st);
            st = lfsr_step(st); diff_acc |= (w32[w + 3U] ^ st);
        }
        for (; w < words; w++) {
            st = lfsr_step(st);
            diff_acc |= (w32[w] ^ st);
        }
        s_vfy.stream_cur_lfsr = st;
        if (diff_acc != 0U) {
            s_vfy.stream_block_bad = true;
        }
        i += (words << 2);
        s_vfy.stream_cur_offset += (words << 2);
    }

    /* Exact byte fallback for any non-4-byte-aligned trailing/unaligned fragments */
    while (i < len) {
        uint32_t lane = (uint32_t)(s_vfy.stream_cur_offset & 3U);
        if (lane == 0U) {
            s_vfy.stream_cur_lfsr = lfsr_step(s_vfy.stream_cur_lfsr);
        }
        uint8_t exp = (uint8_t)((s_vfy.stream_cur_lfsr >> (lane * 8U)) & 0xFFU);
        if (data[i] != exp) {
            s_vfy.stream_block_bad = true;
        }
        i++;
        s_vfy.stream_cur_offset++;
    }

    if (is_msg_end) {
        if (!s_vfy.stream_block_bad && s_vfy.stream_cur_offset == STREAM_BLOCK_BYTES) {
            s_vfy.stream_blocks_ok++;
            s_vfy.stream_bytes_verified += s_vfy.stream_cur_offset;
            s_vfy.expected_block_id++;
        } else {
            s_vfy.stream_blocks_bad++;
            ESP_LOGE(TAG, "Stream block verify FAIL! expected_id=%lu len=%u",
                     (unsigned long)s_vfy.expected_block_id, (unsigned)s_vfy.stream_cur_offset);
        }
    }
}

/* ============================================================================
 * Test 1: Arbitrary Binary Data Integrity & Edge-Case Suite
 * ============================================================================ */
static bool run_single_integrity_case(const char *name, const uint8_t *tx_buf, size_t len)
{
    /* Drain semaphore in case of stale signal */
    xSemaphoreTake(s_vfy.msg_ready_sem, 0);

    esp_err_t err = link_tx_send_message(tx_buf, len, 15000U);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "  [FAIL] %-30s | TX error=%s", name, esp_err_to_name(err));
        return false;
    }

    if (xSemaphoreTake(s_vfy.msg_ready_sem, pdMS_TO_TICKS(5000)) != pdTRUE) {
        ESP_LOGE(TAG, "  [FAIL] %-30s | RX delivery timeout", name);
        return false;
    }

    bool ok = (!s_vfy.cap_overflow) && (s_vfy.cap_len == len) &&
              (len == 0 || memcmp(tx_buf, s_vfy.cap_buf, len) == 0);
    if (ok) {
        ESP_LOGI(TAG, "  [PASS] %-30s | len=%5u bytes (content + size + order OK)",
                 name, (unsigned)len);
    } else {
        ESP_LOGE(TAG, "  [FAIL] %-30s | tx_len=%u rx_len=%u overflow=%d",
                 name, (unsigned)len, (unsigned)s_vfy.cap_len, s_vfy.cap_overflow);
    }
    return ok;
}

static bool run_integrity_suite(uint8_t *tx_buf)
{
    ESP_LOGI(TAG, "==================================================================");
    ESP_LOGI(TAG, "TEST 1: Arbitrary Binary Integrity Suite (Content, Size, Order)");
    ESP_LOGI(TAG, "==================================================================");

    s_vfy.mode = RX_MODE_CAPTURE_EXACT;
    int passed = 0, total = 0;

    /* 1. Empty 0-byte message */
    total++;
    passed += run_single_integrity_case("0B empty message", tx_buf, 0) ? 1 : 0;

    /* 2. Single zero byte */
    tx_buf[0] = 0x00;
    total++;
    passed += run_single_integrity_case("1B single 0x00", tx_buf, 1) ? 1 : 0;

    /* 3. Embedded Sync Word (0xA5 0x5A) */
    tx_buf[0] = 0xA5; tx_buf[1] = 0x5A;
    total++;
    passed += run_single_integrity_case("2B embedded Sync 0xA55A", tx_buf, 2) ? 1 : 0;

    /* 4. Unaligned 17B with repeated Sync Words + 0x00 + 0xFF */
    const uint8_t pat17[17] = {
        0xA5, 0x5A, 0x00, 0xFF, 0xA5, 0x5A, 0x5A, 0xA5,
        0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80, 0xFE
    };
    memcpy(tx_buf, pat17, sizeof(pat17));
    total++;
    passed += run_single_integrity_case("17B unaligned + Sync + edges", tx_buf, sizeof(pat17)) ? 1 : 0;

    /* 5. All 256 byte values 0x00..0xFF */
    for (size_t i = 0; i < 256; i++) tx_buf[i] = (uint8_t)i;
    total++;
    passed += run_single_integrity_case("256B full byte alphabet", tx_buf, 256) ? 1 : 0;

    /* 6. 1024B all-0x00 (DC/scrambler stress) */
    memset(tx_buf, 0x00, 1024);
    total++;
    passed += run_single_integrity_case("1024B all 0x00 (DC stress)", tx_buf, 1024) ? 1 : 0;

    /* 7. 1024B all-0xFF (DC/scrambler stress) */
    memset(tx_buf, 0xFF, 1024);
    total++;
    passed += run_single_integrity_case("1024B all 0xFF (DC stress)", tx_buf, 1024) ? 1 : 0;

    /* 8. 1024B max-transition crosstalk pattern */
    for (size_t i = 0; i < 1024; i += 4) {
        tx_buf[i] = 0x55; tx_buf[i + 1] = 0xAA; tx_buf[i + 2] = 0x33; tx_buf[i + 3] = 0xCC;
    }
    total++;
    passed += run_single_integrity_case("1024B crosstalk stress", tx_buf, 1024) ? 1 : 0;

    /* 9. 4099B prime-sized multi-fragment binary blob */
    uint32_t st = 0xCAFEBABEUL;
    for (size_t i = 0; i < 4099; i++) {
        st = lfsr_step(st);
        tx_buf[i] = (uint8_t)(st & 0xFFU);
    }
    total++;
    passed += run_single_integrity_case("4099B multi-frag prime PRBS", tx_buf, 4099) ? 1 : 0;

    /* 10. 32768B (32 KB) large binary payload */
    st = 0xDEADBEEFUL;
    for (size_t i = 0; i < MAX_TEST_MSG_BYTES; i++) {
        st = lfsr_step(st);
        tx_buf[i] = (uint8_t)(st & 0xFFU);
    }
    total++;
    passed += run_single_integrity_case("32768B large binary transfer", tx_buf, MAX_TEST_MSG_BYTES) ? 1 : 0;

    ESP_LOGI(TAG, "Integrity Suite Result: %d / %d PASSED", passed, total);
    return (passed == total);
}

/* ============================================================================
 * Test 2: High-Throughput Goodput Benchmark (5-second continuous verified run)
 * ============================================================================ */
static void run_goodput_benchmark(uint8_t *tx_buf, uint32_t duration_ms)
{
    ESP_LOGI(TAG, "==================================================================");
    ESP_LOGI(TAG, "TEST 2: High-Throughput Goodput Benchmark (%lu ms continuous)",
             (unsigned long)duration_ms);
    ESP_LOGI(TAG, "==================================================================");

    s_vfy.mode                  = RX_MODE_STREAM_VERIFY;
    s_vfy.expected_block_id     = 0;
    s_vfy.stream_blocks_ok      = 0;
    s_vfy.stream_blocks_bad     = 0;
    s_vfy.stream_bytes_verified = 0;

    link_tx_stats_t tx_before, tx_after;
    link_rx_stats_t rx_before, rx_after;
    link_tx_get_stats(&tx_before);
    link_rx_get_stats(&rx_before);

    int64_t t_start = esp_timer_get_time();
    int64_t t_end   = t_start + (int64_t)duration_ms * 1000LL;
    uint32_t block_id = 0;

    while (esp_timer_get_time() < t_end) {
        fill_prbs_block(tx_buf, STREAM_BLOCK_BYTES, block_id);
        if (link_tx_send_message(tx_buf, STREAM_BLOCK_BYTES, 10000U) == ESP_OK) {
            block_id++;
        } else {
            ESP_LOGW(TAG, "Benchmark block %lu timed out (wire disconnected?)",
                     (unsigned long)block_id);
            break;
        }
    }

    int64_t elapsed_us = esp_timer_get_time() - t_start;
    /* Brief settle for final RX callback */
    vTaskDelay(pdMS_TO_TICKS(10));

    link_tx_get_stats(&tx_after);
    link_rx_get_stats(&rx_after);

    double elapsed_s   = (double)elapsed_us / 1e6;
    double goodput_bps = (elapsed_s > 0.0) ? ((double)s_vfy.stream_bytes_verified * 8.0 / elapsed_s) : 0.0;
    const phy_profile_t *prof = link_get_profile(tx_after.active_profile);
    double efficiency  = (prof->raw_bps > 0) ? (goodput_bps * 100.0 / (double)prof->raw_bps) : 0.0;

    ESP_LOGI(TAG, "Benchmark Summary:");
    ESP_LOGI(TAG, "  Active Profile   : %s (raw %.2f Mbps, drv=%s, phase=%u%%, eye=%u%%)",
             prof->name, (double)prof->raw_bps / 1e6,
             link_drive_str(tx_after.active_drive),
             tx_after.rx_phase_pct, tx_after.last_eye_width_pct);
    ESP_LOGI(TAG, "  Verified Data    : %llu bytes (%lu blocks OK, %lu blocks BAD) in %.3f s",
             (unsigned long long)s_vfy.stream_bytes_verified,
             (unsigned long)s_vfy.stream_blocks_ok,
             (unsigned long)s_vfy.stream_blocks_bad,
             elapsed_s);
    ESP_LOGI(TAG, "  GOODPUT          : %.3f Mbps (%.1f KB/s) | Channel Efficiency: %.1f%%",
             goodput_bps / 1e6, goodput_bps / 8192.0, efficiency);
    ESP_LOGI(TAG, "  Link Reliability : frames_acked=%lu retries=%lu nacks=%lu crc_err=%lu hdr_err=%lu",
             (unsigned long)(tx_after.frames_acked - tx_before.frames_acked),
             (unsigned long)(tx_after.frames_retried - tx_before.frames_retried),
             (unsigned long)(tx_after.nacks_received - tx_before.nacks_received),
             (unsigned long)(rx_after.crc_errors - rx_before.crc_errors),
             (unsigned long)(rx_after.hdr_errors - rx_before.hdr_errors));
}

/* ============================================================================
 * Test 3: Continuous Live Streaming Monitor (for Hot-Plug & Wire-Swap Demo)
 * ============================================================================ */
static void live_stats_monitor_task(void *arg)
{
    (void)arg;
    int64_t  last_log_us = esp_timer_get_time();
    uint64_t last_bytes  = s_vfy.stream_bytes_verified;

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(2000));

        int64_t now_us = esp_timer_get_time();
        link_tx_stats_t txs;
        link_rx_stats_t rxs;
        link_tx_get_stats(&txs);
        link_rx_get_stats(&rxs);

        double dt_s = (double)(now_us - last_log_us) / 1e6;
        uint64_t cur_bytes = s_vfy.stream_bytes_verified;
        double mbps = (dt_s > 0.0) ? ((double)(cur_bytes - last_bytes) * 8.0 / (dt_s * 1e6)) : 0.0;
        last_bytes  = cur_bytes;
        last_log_us = now_us;

        const phy_profile_t *prof = link_get_profile(txs.active_profile);
        ESP_LOGI(TAG,
                 "[LIVE] %-9s %-12s drv=%-4s ph=%2u%% eye=%2u%% | goodput=%6.3f Mbps | "
                 "ok=%lu bad=%lu | retry=%lu crc=%lu drop=%lu recov=%lu down=%lu up=%lu",
                 link_state_str(txs.state), prof->name, link_drive_str(txs.active_drive),
                 txs.rx_phase_pct, txs.last_eye_width_pct, mbps,
                 (unsigned long)s_vfy.stream_blocks_ok,
                 (unsigned long)s_vfy.stream_blocks_bad,
                 (unsigned long)txs.frames_retried,
                 (unsigned long)rxs.crc_errors,
                 (unsigned long)txs.link_drops,
                 (unsigned long)txs.link_recoveries,
                 (unsigned long)txs.profile_stepdowns,
                 (unsigned long)txs.profile_upgrades);
    }
}

static void run_live_adapt_monitor(uint8_t *tx_buf)
{
    ESP_LOGI(TAG, "==================================================================");
    ESP_LOGI(TAG, "TEST 3: Continuous Live Stream & Hot-Plug / Wire-Swap Monitor");
    ESP_LOGI(TAG, "  -> Try unplugging/replugging wires or swapping wire lengths LIVE!");
    ESP_LOGI(TAG, "==================================================================");

    s_vfy.mode                  = RX_MODE_STREAM_VERIFY;
    s_vfy.expected_block_id     = 0;
    s_vfy.stream_blocks_ok      = 0;
    s_vfy.stream_blocks_bad     = 0;
    s_vfy.stream_bytes_verified = 0;

    xTaskCreatePinnedToCore(live_stats_monitor_task, "live_mon", 4096, NULL, 1, NULL, 0);

    uint32_t block_id = 0;
    while (true) {
        fill_prbs_block(tx_buf, STREAM_BLOCK_BYTES, block_id);
        /* Long timeout so hot-unplug pauses seamlessly inside SAR/ARQ and resumes
         * at the exact interrupted sequence number with zero dropped/duplicated bytes! */
        esp_err_t err = link_tx_send_message(tx_buf, STREAM_BLOCK_BYTES, 600000U);
        if (err == ESP_OK) {
            block_id++;
        } else {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
}

void app_tests_start(void)
{
    memset(&s_vfy, 0, sizeof(s_vfy));
    s_vfy.msg_ready_sem = xSemaphoreCreateBinary();
    s_vfy.cap_buf       = (uint8_t *)malloc(MAX_TEST_MSG_BYTES);
    uint8_t *tx_buf     = (uint8_t *)malloc(MAX_TEST_MSG_BYTES);

    if (!s_vfy.msg_ready_sem || !s_vfy.cap_buf || !tx_buf) {
        ESP_LOGE(TAG, "Failed to allocate test buffers!");
        return;
    }

    ESP_ERROR_CHECK(link_system_start(on_rx_fragment, NULL));

    ESP_LOGI(TAG, "Waiting for physical 2-wire connection (GPIO%d<->GPIO%d, GPIO%d<->GPIO%d)...",
             LINK_TX_W0_GPIO, LINK_RX_W0_GPIO, LINK_TX_W1_GPIO, LINK_RX_W1_GPIO);

    while (!link_tx_wait_connected(2000U)) {
        ESP_LOGW(TAG, "Still waiting for 2-wire physical connection... Check jumper wires!");
    }

    /* Run Test 1: Arbitrary Binary Integrity Suite */
    run_integrity_suite(tx_buf);

    /* Run Test 2: 5-second High-Throughput Goodput Benchmark */
    run_goodput_benchmark(tx_buf, 5000U);

    /* Run Test 3: Continuous Live Streaming & Hot-Plug Adaptation Demo */
    run_live_adapt_monitor(tx_buf);
}
