#include "phy_layer.h"
#include "phy_fast_io.h"

#include "esp_timer.h"

/* So xung huan luyen 1H truoc xung SFD 3H */
#define PREAMBLE_TRAIN_PULSES   (5U)

/* ============================================================================
 * Tinh thoi gian xa Postamble va uoc tinh thoi gian truyen khung
 * ============================================================================ */
static inline uint32_t calc_post_cycles(const phy_profile_t *prof)
{
    uint32_t c = prof->sym_cycles;
    if (c < 140U) c = 140U;
    /* Day ngan xa nhanh (<= 1.5 us); day dai xa du lau (<= 20 us) truoc khi nha Hi-Z */
    uint32_t max_c = (prof->mod == PHY_MOD_2BIT_PAR) ? 360U : prof->pre_half_cycles;
    if (max_c > 4800U) max_c = 4800U;
    if (c > max_c) c = max_c;
    return c;
}

uint32_t phy_calc_frame_time_us(const phy_profile_t *prof, uint16_t payload_len)
{
    uint32_t syms_per_byte = (prof->mod == PHY_MOD_DIFF_MAJ5) ? 8U : 4U;
    uint32_t total_bytes   = LINK_FRAME_HDR_SIZE;
    uint64_t extra_gap     = 0;

    if (payload_len > 0) {
        total_bytes += payload_len + LINK_FRAME_CRC32_SIZE;
        extra_gap    = prof->hdr_gap_cycles;
    }

    uint64_t pre_cycles  = (uint64_t)(2U * PREAMBLE_TRAIN_PULSES + 5U) * prof->pre_half_cycles;
    uint64_t data_cycles = (uint64_t)total_bytes * syms_per_byte * prof->sym_cycles;
    uint64_t post_cycles = calc_post_cycles(prof);
    uint64_t total_cyc   = pre_cycles + data_cycles + extra_gap + post_cycles;

    return (uint32_t)((total_cyc + LINK_CPU_FREQ_MHZ - 1U) / LINK_CPU_FREQ_MHZ);
}

/* ============================================================================
 * Loc nhieu xung gai tren day sieu dai (doc 3 lan lien tiep giong nhau)
 * ============================================================================ */
static inline IRAM_ATTR uint32_t port_read_debounced(const phy_port_t *p, uint32_t pre_h)
{
    uint32_t v = port_read_2bit(p);
    if (pre_h < 1200U) {
        return v; /* Toc do cao: doc truc tiep 1 lan */
    }
    /* Day dai / sieu dai (P4, P5): yeu cau 3 mau lien tiep khop nhau de chong xung nhieu EMI */
    uint32_t v2 = port_read_2bit(p);
    uint32_t v3 = port_read_2bit(p);
    if (v == v2 && v2 == v3) {
        return v;
    }
    return 0xFFU; /* Dang chuyen muc hoac nhieu gai */
}

/* ============================================================================
 * Phat Preamble (5 xung 1H + 1 xung SFD 3H) va phat gia vi sai cho day dai
 * ============================================================================ */
static IRAM_ATTR __attribute__((optimize("O3")))
uint32_t tx_emit_preamble(const phy_port_t *p, uint32_t pre_h)
{
    /* Giu muc nghi 00 trong 1*H truoc khi bat dau xung dau tien */
    port_write_2bit(p, 0);
    uint32_t t = esp_cpu_get_cycle_count() + pre_h;

    if (p->fast_tx_out1) {
        const uint32_t reg_out1 = GPIO_OUT1_REG;
        /* 5 xung vuong huan luyen: xuat truc tiep khong tre lenh re nhanh (+0 chu ky) */
        for (uint32_t i = 0; i < PREAMBLE_TRAIN_PULSES; i++) {
            wait_until_cycle(t);
            fast_write_reg(reg_out1, 3U);
            t += pre_h;

            wait_until_cycle(t);
            fast_write_reg(reg_out1, 0U);
            t += pre_h;
        }

        /* Xung SFD: 3*H len muc 11, 1*H xuong muc 00 */
        wait_until_cycle(t);
        fast_write_reg(reg_out1, 3U);
        t += 3U * pre_h;

        wait_until_cycle(t);
        fast_write_reg(reg_out1, 0U);
        t += pre_h;
        return t;
    }

    /* 5 xung vuong huan luyen: 1*H len muc 11, 1*H xuong muc 00 */
    for (uint32_t i = 0; i < PREAMBLE_TRAIN_PULSES; i++) {
        wait_until_cycle(t);
        port_write_2bit(p, 3);
        t += pre_h;

        wait_until_cycle(t);
        port_write_2bit(p, 0);
        t += pre_h;
    }

    /* Xung SFD (Start-of-Frame Delimiter): 3*H len muc 11, 1*H xuong muc 00 */
    wait_until_cycle(t);
    port_write_2bit(p, 3);
    t += 3U * pre_h;

    wait_until_cycle(t);
    port_write_2bit(p, 0);
    t += pre_h;

    /* Tra ve dung thoi diem bat dau symbol du lieu so 0 */
    return t;
}

static IRAM_ATTR __attribute__((optimize("O3")))
uint32_t tx_emit_bytes_diff(const phy_port_t *p, const uint8_t *buf, uint16_t len,
                            uint32_t sym_cycles, uint32_t next_t)
{
    /* Gia vi sai: bit 1 -> 01 (W0=1, W1=0), bit 0 -> 10 (W0=0, W1=1) */
    for (uint16_t i = 0; i < len; i++) {
        uint32_t b = buf[i];
        for (uint32_t bit = 0; bit < 8U; bit++) {
            uint32_t sym = (b & 1U) ? 1U : 2U;
            b >>= 1;
            wait_until_cycle(next_t);
            port_write_2bit(p, sym);
            next_t += sym_cycles;
        }
    }
    return next_t;
}

/* ============================================================================
 * Bat dong bo Preamble + SFD phia thu (trung binh nhieu canh len giam jitter)
 * ============================================================================ */
static IRAM_ATTR __attribute__((optimize("O3")))
bool rx_lock_preamble_locked(const phy_port_t *p, uint32_t pre_h,
                             uint32_t first_rise_t, uint32_t *out_data0_t)
{
    uint32_t d_nom     = 2U * pre_h;
    uint32_t max_wait  = 6U * pre_h;
    uint32_t sfd_min_w = 2U * pre_h;
    uint32_t sfd_max_w = 4U * pre_h + pre_h / 2U;
    uint32_t edge_tol  = (pre_h / 2U > 60U) ? (pre_h / 2U) : 60U;

    uint32_t rises[8];
    uint32_t rise_cnt  = 0;
    uint32_t cur_rise  = first_rise_t;
    bool     sfd_found = false;
    uint32_t sfd_rise  = 0;

    for (uint32_t pulse = 0; pulse < (PREAMBLE_TRAIN_PULSES + 3U); pulse++) {
        /* Cho canh xuong (ca 2 day ve 00) */
        uint32_t dl = esp_cpu_get_cycle_count() + max_wait;
        while (port_read_debounced(p, pre_h) != 0U) {
            if ((int32_t)(esp_cpu_get_cycle_count() - dl) >= 0) {
                return false;
            }
        }
        uint32_t cur_fall = esp_cpu_get_cycle_count();
        uint32_t width    = cur_fall - cur_rise;

        if (width >= sfd_min_w && width <= sfd_max_w) {
            sfd_found = true;
            sfd_rise  = cur_rise;
            break;
        }
        if (width > sfd_max_w) {
            return false;
        }

        if (rise_cnt < 8U) {
            rises[rise_cnt++] = cur_rise;
        }

        /* Cho canh len tiep theo (ca 2 day len 11) */
        dl = cur_fall + max_wait;
        uint32_t t_prev = cur_fall;
        uint32_t t_now;
        while (true) {
            t_now = esp_cpu_get_cycle_count();
            if (port_read_debounced(p, pre_h) == 3U) {
                break;
            }
            t_prev = t_now;
            if ((int32_t)(t_now - dl) >= 0) {
                return false;
            }
        }
        cur_rise = t_prev + ((t_now - t_prev) >> 1);
    }

    if (!sfd_found) {
        return false;
    }

    /* Trung binh hoa toi da 3 xung huan luyen gan nhat + xung SFD */
    int32_t  err_sum     = 0;
    uint32_t valid_edges = 1U;
    uint32_t check_max   = (rise_cnt < 3U) ? rise_cnt : 3U;

    for (uint32_t k = 1U; k <= check_max; k++) {
        uint32_t r_prev        = rises[rise_cnt - k];
        uint32_t expected_prev = sfd_rise - k * d_nom;
        int32_t  delta         = (int32_t)(r_prev - expected_prev);
        if (delta >= -(int32_t)edge_tol && delta <= (int32_t)edge_tol) {
            err_sum += delta;
            valid_edges++;
        }
    }

    if (valid_edges < 2U) {
        return false;
    }

    uint32_t sfd_refined = sfd_rise + (uint32_t)(err_sum / (int32_t)valid_edges);
    *out_data0_t = sfd_refined + 4U * pre_h;
    return true;
}

/* ============================================================================
 * Bo thu chong nhieu day dai: Da so 3 mau (MAJ3) & Gia vi sai 5 mau (DIFF_MAJ5)
 * ============================================================================ */
static IRAM_ATTR __attribute__((optimize("O3")))
uint32_t rx_recv_bytes_2bit_maj3(const phy_port_t *p, uint8_t *dst, uint16_t len,
                                 uint32_t sym_cycles, uint32_t next_t)
{
    uint32_t step = sym_cycles / 5U;
    if (step < 32U) step = 32U;

    for (uint16_t i = 0; i < len; i++) {
        uint32_t b = 0;
        for (uint32_t s = 0; s < 4U; s++) {
            wait_until_cycle(next_t - step);
            uint32_t v0 = port_read_2bit(p);

            wait_until_cycle(next_t);
            uint32_t v1 = port_read_2bit(p);

            wait_until_cycle(next_t + step);
            uint32_t v2 = port_read_2bit(p);

            /* Bau chon da so 2/3 tren tung day bit */
            uint32_t maj = (v0 & v1) | (v1 & v2) | (v0 & v2);
            b |= (maj << (s * 2U));
            next_t += sym_cycles;
        }
        dst[i] = (uint8_t)b;
    }
    return next_t;
}

static IRAM_ATTR __attribute__((optimize("O3")))
uint32_t rx_recv_bytes_diff_maj5(const phy_port_t *p, uint8_t *dst, uint16_t len,
                                 uint32_t sym_cycles, uint32_t next_t)
{
    uint32_t step = sym_cycles / 8U;
    if (step < 32U) step = 32U;

    for (uint16_t i = 0; i < len; i++) {
        uint32_t b = 0;
        for (uint32_t bit = 0; bit < 8U; bit++) {
            int32_t score = 0;
            uint32_t ts = next_t - 2U * step;
            for (uint32_t k = 0; k < 5U; k++) {
                wait_until_cycle(ts);
                uint32_t v = port_read_2bit(p);
                if (v == 1U)      score++;
                else if (v == 2U) score--;
                ts += step;
            }
            if (score > 0) {
                b |= (1U << bit);
            }
            next_t += sym_cycles;
        }
        dst[i] = (uint8_t)b;
    }
    return next_t;
}

static inline IRAM_ATTR uint32_t rx_recv_bytes_dispatch(const phy_port_t *p,
                                                        const phy_profile_t *prof,
                                                        uint8_t *dst, uint16_t len,
                                                        uint32_t next_t)
{
    switch (prof->mod) {
        case PHY_MOD_2BIT_PAR:
            return phy_rx_recv_bytes_2bit_par(p, dst, len, prof->sym_cycles, next_t);
        case PHY_MOD_2BIT_MAJ3:
            return rx_recv_bytes_2bit_maj3(p, dst, len, prof->sym_cycles, next_t);
        case PHY_MOD_DIFF_MAJ5:
        default:
            return rx_recv_bytes_diff_maj5(p, dst, len, prof->sym_cycles, next_t);
    }
}

static inline IRAM_ATTR uint32_t tx_emit_bytes_dispatch(const phy_port_t *p,
                                                        const phy_profile_t *prof,
                                                        const uint8_t *src, uint16_t len,
                                                        uint32_t next_t)
{
    if (prof->mod == PHY_MOD_DIFF_MAJ5) {
        return tx_emit_bytes_diff(p, src, len, prof->sym_cycles, next_t);
    }
    return phy_tx_emit_bytes_2bit(p, src, len, prof->sym_cycles, next_t);
}

/* ============================================================================
 * API Phat / Thu khung hoan chinh (Module 2 -> Module 4)
 * ============================================================================ */
void IRAM_ATTR phy_send_frame(phy_port_t *port,
                              const phy_profile_t *prof,
                              const uint8_t *hdr10,
                              const uint8_t *payload_and_crc,
                              uint16_t payload_and_crc_len)
{
    uint32_t post_cycles = calc_post_cycles(prof);

    portENTER_CRITICAL(&port->mux);

    port_enable_output(port);
    uint32_t next_t = tx_emit_preamble(port, prof->pre_half_cycles);
    next_t = tx_emit_bytes_dispatch(port, prof, hdr10, LINK_FRAME_HDR_SIZE, next_t);

    if (payload_and_crc_len > 0 && payload_and_crc != NULL) {
        /* Giu muc 00 trong khoang hdr_gap de Rx kip kiem tra CRC-8 cua Header */
        wait_until_cycle(next_t);
        port_write_2bit(port, 0);
        next_t += prof->hdr_gap_cycles;

        next_t = tx_emit_bytes_dispatch(port, prof, payload_and_crc,
                                        payload_and_crc_len, next_t);
    }

    /* Postamble: keo chu dong ve 00 truoc khi nha Hi-Z */
    wait_until_cycle(next_t);
    port_write_2bit(port, 0);
    wait_until_cycle(next_t + post_cycles);
    port_disable_output(port);

    portEXIT_CRITICAL(&port->mux);
}

phy_status_t IRAM_ATTR phy_recv_frame(phy_port_t *port,
                                      const phy_profile_t *prof,
                                      uint32_t timeout_us,
                                      uint8_t *out_hdr10,
                                      uint8_t *out_payload_and_crc,
                                      uint16_t max_payload_len,
                                      phy_hdr_validator_fn validator,
                                      uint16_t *out_payload_len)
{
    int64_t deadline_us = esp_timer_get_time() + (int64_t)timeout_us;
    uint8_t ph = (port->sample_phase_pct >= 20U && port->sample_phase_pct <= 80U)
                     ? port->sample_phase_pct : 50U;
    uint32_t half_sym_cyc = (prof->sym_cycles * ph) / 100U;
    if (prof->mod == PHY_MOD_2BIT_MAJ3) {
        uint32_t min_p = prof->sym_cycles / 5U + 20U;
        uint32_t max_p = prof->sym_cycles - min_p;
        if (half_sym_cyc < min_p) half_sym_cyc = min_p;
        if (half_sym_cyc > max_p) half_sym_cyc = max_p;
    } else if (prof->mod == PHY_MOD_DIFF_MAJ5) {
        uint32_t min_p = (prof->sym_cycles / 8U) * 2U + 24U;
        uint32_t max_p = prof->sym_cycles - min_p;
        if (half_sym_cyc < min_p) half_sym_cyc = min_p;
        if (half_sym_cyc > max_p) half_sym_cyc = max_p;
    }

    if (out_payload_len) {
        *out_payload_len = 0;
    }

    port_disable_output(port);

    while (true) {
        /* Cho trang thai nghi 00 roi cho canh len dau tien 11 (van mo ngat FreeRTOS) */
        uint32_t poll_iter = 0;
        while (port_read_debounced(port, prof->pre_half_cycles) != 0U) {
            if ((++poll_iter & 0x3FU) == 0U && esp_timer_get_time() >= deadline_us) {
                return PHY_ERR_TIMEOUT;
            }
        }

        uint32_t t_prev = esp_cpu_get_cycle_count();
        uint32_t t_now;
        while (true) {
            t_now = esp_cpu_get_cycle_count();
            if (port_read_debounced(port, prof->pre_half_cycles) == 3U) {
                break;
            }
            t_prev = t_now;
            if ((++poll_iter & 0x3FU) == 0U && esp_timer_get_time() >= deadline_us) {
                return PHY_ERR_TIMEOUT;
            }
        }
        uint32_t dt = t_now - t_prev;
        uint32_t first_rise = (dt < 120U) ? (t_prev + (dt >> 1)) : t_now;

        /* Vao vung critical section cuc bo de bat Preamble va lay mau chinh xac */
        portENTER_CRITICAL(&port->mux);

        uint32_t data0_t = 0;
        if (!rx_lock_preamble_locked(port, prof->pre_half_cycles, first_rise, &data0_t)) {
            portEXIT_CRITICAL(&port->mux);
            if (esp_timer_get_time() >= deadline_us) {
                return PHY_ERR_PREAMBLE;
            }
            continue; /* Xung nhieu gia -> quay lai cho tiep */
        }

        uint32_t next_t = data0_t + half_sym_cyc;
        next_t = rx_recv_bytes_dispatch(port, prof, out_hdr10, LINK_FRAME_HDR_SIZE, next_t);

        /* Kiem tra Header ngay trong khoang hdr_gap */
        uint16_t payload_len = 0;
        bool hdr_ok = validator ? validator(out_hdr10, &payload_len, max_payload_len) : true;
        if (!hdr_ok) {
            portEXIT_CRITICAL(&port->mux);
            return PHY_ERR_HDR_CRC;
        }

        if (payload_len > 0 && out_payload_and_crc != NULL) {
            next_t += prof->hdr_gap_cycles;
            rx_recv_bytes_dispatch(port, prof, out_payload_and_crc,
                                   (uint16_t)(payload_len + LINK_FRAME_CRC32_SIZE), next_t);
        }

        portEXIT_CRITICAL(&port->mux);

        if (out_payload_len) {
            *out_payload_len = payload_len;
        }
        return PHY_OK;
    }
}
