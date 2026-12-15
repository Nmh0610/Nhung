#pragma once

#include "phy_layer.h"
#include "soc/gpio_struct.h"
#include "soc/gpio_reg.h"
#include "esp_cpu.h"
#include "esp_attr.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * Module 1: Ultra-Fast Inline GPIO Primitives & Xtensa LX6 2-Bit Engine
 * (IRAM, memw-free uncached APB accesses, zero function-call overhead)
 * ============================================================================ */

static inline IRAM_ATTR uint32_t fast_read_reg(uint32_t addr)
{
    uint32_t val;
    __asm__ __volatile__("l32i %0, %1, 0" : "=r"(val) : "r"(addr));
    return val;
}

static inline IRAM_ATTR void fast_write_reg(uint32_t addr, uint32_t val)
{
    __asm__ __volatile__("s32i %0, %1, 0" :: "r"(val), "r"(addr));
}

static inline IRAM_ATTR void wait_until_cycle(uint32_t target)
{
    while ((int32_t)(esp_cpu_get_cycle_count() - target) < 0) {
        /* Tight 3-cycle CCOUNT spin */
    }
}

static inline IRAM_ATTR void port_write_2bit(const phy_port_t *p, uint32_t sym)
{
    if (p->fast_tx_out1) {
        /* Single atomic APB write to GPIO_OUT1_REG (no memw stall): bit0=GPIO32, bit1=GPIO33 */
        fast_write_reg(GPIO_OUT1_REG, sym);
        return;
    }
    uint32_t s0 = p->w1ts0_lut[sym];
    uint32_t c0 = p->w1tc0_lut[sym];
    if (s0) GPIO.out_w1ts = s0;
    if (c0) GPIO.out_w1tc = c0;

    if (p->mask_bank1) {
        uint32_t s1 = p->w1ts1_lut[sym];
        uint32_t c1 = p->w1tc1_lut[sym];
        if (s1) GPIO.out1_w1ts.val = s1;
        if (c1) GPIO.out1_w1tc.val = c1;
    }
}

static inline IRAM_ATTR uint32_t port_read_2bit(const phy_port_t *p)
{
#if (CONFIG_LINK_RX_GPIO_W0 < 31) && (CONFIG_LINK_RX_GPIO_W1 == (CONFIG_LINK_RX_GPIO_W0 + 1))
    if (p->fast_rx_adj0 && p->rx_shift0 == (uint8_t)CONFIG_LINK_RX_GPIO_W0) {
        return (fast_read_reg(GPIO_IN_REG) >> CONFIG_LINK_RX_GPIO_W0) & 0x3U;
    }
#endif
    if (p->fast_rx_adj0) {
        return (fast_read_reg(GPIO_IN_REG) >> p->rx_shift0) & 0x3U;
    }
    if (p->fast_tx_out1) {
        return fast_read_reg(GPIO_IN1_REG) & 0x3U;
    }
    uint32_t b0 = (p->pin_w0 < 32)
                    ? ((fast_read_reg(GPIO_IN_REG) >> p->pin_w0) & 1U)
                    : ((fast_read_reg(GPIO_IN1_REG) >> (p->pin_w0 - 32)) & 1U);
    uint32_t b1 = (p->pin_w1 < 32)
                    ? ((fast_read_reg(GPIO_IN_REG) >> p->pin_w1) & 1U)
                    : ((fast_read_reg(GPIO_IN1_REG) >> (p->pin_w1 - 32)) & 1U);
    return b0 | (b1 << 1);
}

static inline IRAM_ATTR void port_enable_output(const phy_port_t *p)
{
    /* Always pre-clear output latches to 00 before turning on drivers */
    port_write_2bit(p, 0);
    __asm__ __volatile__("memw" ::: "memory");
    if (p->mask_bank0) {
        GPIO.enable_w1ts = p->mask_bank0;
    }
    if (p->mask_bank1) {
        GPIO.enable1_w1ts.val = p->mask_bank1;
    }
}

static inline IRAM_ATTR void port_disable_output(const phy_port_t *p)
{
    port_write_2bit(p, 0);
    __asm__ __volatile__("memw" ::: "memory");
    if (p->mask_bank0) {
        GPIO.enable_w1tc = p->mask_bank0;
    }
    if (p->mask_bank1) {
        GPIO.enable1_w1tc.val = p->mask_bank1;
    }
}

/* High-speed 2-bit parallel TX emitter (IRAM, atomic GPIO_OUT1_REG fast path) */
uint32_t phy_tx_emit_bytes_2bit(const phy_port_t *p, const uint8_t *buf, uint16_t len,
                                uint32_t sym_cycles, uint32_t next_t);

/* High-speed 2-bit parallel RX sampler (IRAM, software-pipelined Xtensa LX6 inline asm) */
uint32_t phy_rx_recv_bytes_2bit_par(const phy_port_t *p, uint8_t *dst, uint16_t len,
                                    uint32_t sym_cycles, uint32_t next_t);

#ifdef __cplusplus
}
#endif
