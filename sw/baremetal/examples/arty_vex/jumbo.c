/*
 * axidmaZero - Arty VexRiscv jumbo AXI4-Stream loopback benchmark
 * Author: Leonardo Capossio - bard0 design - hello@bard0.com
 * Copyright (c) 2026 Leonardo Capossio
 * SPDX-License-Identifier: Apache-2.0
 */
#include <stdint.h>

#include "axidmazero.h"

#define UART_BASE 0x40600000u
#define DMA_BASE  0x41e00000u
#define LOG2      8u
#define FRAMES    (1u << LOG2)
#define SLOT      9216u
#define REPEATS   3u
#define MAX_FRAME 9018u
#define MAX_TICKS (2u * AXDZ_VEX_CLK_HZ)
#define SOF_EOF   (AXDZ_CQ_STATUS_SOF_MASK | AXDZ_CQ_STATUS_EOF_MASK)

static uint8_t sq[2][AXDZ_PKT_SQ_SIZE * FRAMES] __attribute__((aligned(4096), section(".dma")));
static uint8_t cq[2][AXDZ_PKT_CQ_SIZE * FRAMES] __attribute__((aligned(4096), section(".dma")));
static uint8_t st[2][AXDZ_STATUS_RECORD_BYTES] __attribute__((aligned(64), section(".dma")));
static uint8_t tx_data[FRAMES][SLOT] __attribute__((aligned(64), section(".dma")));
static uint8_t rx_data[FRAMES][SLOT] __attribute__((aligned(64), section(".dma")));

static volatile uint32_t *reg(uint32_t address) { return (volatile uint32_t *)(uintptr_t)address; }

static void putc_(char c)
{
    while (*reg(UART_BASE + 8u) & (1u << 3)) {
    }
    *reg(UART_BASE + 4u) = (uint8_t)c;
}

static void puts_(const char *s)
{
    while (*s)
        putc_(*s++);
}

static void putu(uint32_t n)
{
    char digits[10];
    unsigned i = 0;
    do {
        digits[i++] = (char)('0' + n % 10u);
        n /= 10u;
    } while (n);
    while (i)
        putc_(digits[--i]);
}

static void fail(const char *message, uint32_t n)
{
    puts_("AXDZ JUMBO FAIL ");
    puts_(message);
    putc_(' ');
    putu(n);
    puts_("\r\n");
    for (;;) {
    }
}

static uint8_t pattern(uint32_t frame, uint32_t offset, uint32_t round)
{
    return (uint8_t)(frame * 17u + (offset ^ (offset >> 8)) * 13u + round);
}

static void configure(axdz_queue_t *q, axdz_dev_t *dev, uint32_t index)
{
    axdz_queue_cfg_t config = {sq[index], cq[index], st[index], LOG2, LOG2, 0x7100u + index, 0, 0};
    if (axdz_queue_init(q, dev, index) || axdz_queue_configure(q, &config) || axdz_queue_enable(q))
        fail("configure", index);
}

static void verify(axdz_queue_t *q, uint32_t len)
{
    for (uint32_t i = 0; i < FRAMES; ++i) {
        axdz_pkt_cq_t c;
        if (axdz_pkt_poll(q, &c) != AXDZ_OK)
            fail("missing completion", i);
        if (c.cookie != i || c.sq_seq != i || c.cq_seq != i || c.status != SOF_EOF ||
            c.actual_bytes != len || c.packet_bytes != len)
            fail("completion fields", c.status);
    }
    axdz_cq_release(q, FRAMES);
}

static void batch(axdz_dev_t *dev, uint32_t len, uint32_t round)
{
    axdz_queue_t tx, rx;
    if (axdz_global_reset(dev, 100000u))
        fail("global reset", round);
    configure(&rx, dev, 1);
    configure(&tx, dev, 0);
    for (uint32_t i = 0; i < FRAMES; ++i) {
        for (uint32_t j = 0; j < len; ++j)
            tx_data[i][j] = pattern(i, j, round);
        /* Use a different byte for every RX lane so a missed write is visible. */
        for (uint32_t j = 0; j < len + 64u; ++j)
            rx_data[i][j] = (uint8_t)~pattern(i, j, round);
        AXDZ_CACHE_CLEAN(tx_data[i], len);
        AXDZ_CACHE_CLEAN(rx_data[i], len + 64u);
        axdz_pkt_sq_t r = {0, AXDZ_VIRT_TO_DMA(rx_data[i]), SLOT, i, AXDZ_OPCODE_PKT, 0};
        axdz_pkt_sq_t t = {AXDZ_VIRT_TO_DMA(tx_data[i]), 0, len, i,
                           AXDZ_OPCODE_PKT | AXDZ_PKT_SQ_CONTROL_SOP_MASK | AXDZ_PKT_SQ_CONTROL_EOP_MASK, 0};
        if (axdz_pkt_submit(&rx, &r) || axdz_pkt_submit(&tx, &t))
            fail("submit", i);
    }
    axdz_doorbell(&rx);

    /* All descriptors are posted before timing. The CPU polls CSRs only. */
    const uint32_t start = *reg(AXDZ_VEX_MTIME);
    axdz_doorbell(&tx);
    uint32_t tx_ticks = 0, rx_ticks = 0;
    const uint32_t tx_prod = DMA_BASE + AXDZ_QUEUE_BASE + AXDZ_QREG_CQ_PRODUCER;
    const uint32_t rx_prod = tx_prod + AXDZ_QUEUE_STRIDE;
    while (!tx_ticks || !rx_ticks) {
        if (!tx_ticks && *reg(tx_prod) == FRAMES)
            tx_ticks = *reg(AXDZ_VEX_MTIME) - start;
        if (!rx_ticks && *reg(rx_prod) == FRAMES)
            rx_ticks = *reg(AXDZ_VEX_MTIME) - start;
        if (*reg(AXDZ_VEX_MTIME) - start > MAX_TICKS)
            fail("timeout status", *reg(DMA_BASE + AXDZ_QUEUE_BASE + AXDZ_QUEUE_STRIDE + AXDZ_QREG_Q_STATUS));
    }

    verify(&tx, len);
    verify(&rx, len);
    for (uint32_t i = 0; i < FRAMES; ++i) {
        AXDZ_CACHE_INVALIDATE(rx_data[i], len + 64u);
        for (uint32_t j = 0; j < len + 64u; ++j) {
            uint8_t expected = pattern(i, j, round);
            if (j >= len)
                expected = (uint8_t)~expected;
            if (rx_data[i][j] != expected)
                fail("payload or guard", i * SLOT + j);
        }
    }
    puts_("AXDZ JUMBO RESULT bytes=");
    putu(len);
    puts_(" frames=");
    putu(FRAMES);
    puts_(" round=");
    putu(round);
    puts_(" tx_ticks=");
    putu(tx_ticks);
    puts_(" rx_ticks=");
    putu(rx_ticks);
    puts_(" hz=");
    putu(AXDZ_VEX_CLK_HZ);
    puts_("\r\n");
}

int main(void)
{
    axdz_dev_t dev;
    static const uint32_t lengths[] = {60u, 1514u, MAX_FRAME};
    puts_("AXDZ JUMBO START\r\n");
    if (axdz_probe(&dev, DMA_BASE))
        fail("probe", 0);
    if (dev.max_len != MAX_FRAME || !(dev.caps0 & AXDZ_CAP_NONHALT))
        fail("expected stage 2 jumbo", dev.max_len);
    for (uint32_t j = 0; j < sizeof lengths / sizeof *lengths; ++j)
        for (uint32_t i = 0; i < REPEATS; ++i)
            batch(&dev, lengths[j], i);
    puts_("AXDZ JUMBO PASS\r\n");
    for (;;) {
    }
}
