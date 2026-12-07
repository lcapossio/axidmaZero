/*
 * axidmaZero - Arty A7 VexRiscv self-test: frames through the PHY loopback
 * Author: Leonardo Capossio - bard0 design - hello@bard0.com
 * Copyright (c) 2026 Leonardo Capossio
 * SPDX-License-Identifier: Apache-2.0
 *
 * For the fpga/arty_a7_vex shell. Queue 0 (TX) sends frames through
 * emacZero and the DP83848, which loops them back (BMCR loopback); queue 1
 * (RX) receives them. Every frame is compared with what was sent, padding
 * included; the result goes to the UART (115200 8N1) as "AXDZ PASS" or
 * "AXDZ FAIL ...". Polling only, no interrupts. Rings and buffers sit in
 * cached DDR, so the driver's cache maintenance is exercised for real.
 */
#include <stddef.h>
#include <stdint.h>

#include "axidmazero.h"

#define UART_BASE   0x40600000u     /* AXI UART Lite */
#define DMA_BASE    0x41E00000u     /* axidmaZero */
#define MAC_BASE    0x44A00000u     /* emacZero */

#define MAC_CTRL    0x04u
#define MAC_STATUS  0x08u
#define MAC_MDIO_CMD 0x14u
#define MAC_MDIO_WDATA 0x18u
#define MAC_MDIO_RDATA 0x1Cu
#define MAC_TX_FRAME 0x28u
#define MAC_RX_FRAME 0x30u
#define MAC_RX_ERR  0x38u

#define FRAMES      200u
#define LOG2        4u
#define SLOT        2048u
#define ETH_MIN     60u
#define ETH_MAX     1514u
#define TAG         0xD5000000u

static volatile uint32_t *reg(uint32_t a) { return (volatile uint32_t *)(uintptr_t)a; }

/* --- UART ----------------------------------------------------------------- */

static void putc_(char c)
{
    while (*reg(UART_BASE + 8u) & (1u << 3)) {   /* STAT.TX_FIFO_FULL */
    }
    *reg(UART_BASE + 4u) = (uint8_t)c;
}

static void puts_(const char *s)
{
    while (*s)
        putc_(*s++);
}

static void putx(uint32_t v)
{
    static const char hex[] = "0123456789abcdef";
    puts_("0x");
    for (int i = 28; i >= 0; i -= 4)
        putc_(hex[(v >> i) & 15u]);
}

static void fail(const char *what, uint32_t a, uint32_t b)
{
    puts_("AXDZ FAIL ");
    puts_(what);
    putc_(' ');
    putx(a);
    putc_(' ');
    putx(b);
    puts_("\r\n");
    for (;;) {
    }
}

/* --- MAC and PHY -------------------------------------------------------- */

static uint32_t mac_rd(uint32_t off) { return *reg(MAC_BASE + off); }
static void mac_wr(uint32_t off, uint32_t v) { *reg(MAC_BASE + off) = v; }

static void mdio_wait(void)
{
    for (uint32_t t = 0; mac_rd(MAC_STATUS) & (1u << 2); t++) {
        if (t > 100000u)
            fail("mdio", mac_rd(MAC_STATUS), 0);
        AXDZ_DELAY_US(1);
    }
}

static uint32_t mdio_rd(uint32_t phy, uint32_t r)
{
    mdio_wait();
    mac_wr(MAC_MDIO_CMD, r | (phy << 5) | (1u << 11));
    mdio_wait();
    return mac_rd(MAC_MDIO_RDATA) & 0xFFFFu;
}

static void mdio_wr(uint32_t phy, uint32_t r, uint32_t v)
{
    mdio_wait();
    mac_wr(MAC_MDIO_WDATA, v);
    mac_wr(MAC_MDIO_CMD, r | (phy << 5) | (1u << 10) | (1u << 11));
    mdio_wait();
}

/* the DP83848 (PHYIDR1 0x2000), wherever it is strapped; -1 if absent */
static int phy_find(void)
{
    for (uint32_t a = 0; a < 32u; a++)
        if (mdio_rd(a, 2) == 0x2000u)
            return (int)a;
    return -1;
}

/* --- DMA memory (cached DDR) --------------------------------------------- */

static uint8_t tx_sq[AXDZ_PKT_SQ_SIZE << LOG2] __attribute__((aligned(4096), section(".dma")));
static uint8_t tx_cq[AXDZ_PKT_CQ_SIZE << LOG2] __attribute__((aligned(4096), section(".dma")));
static uint8_t rx_sq[AXDZ_PKT_SQ_SIZE << LOG2] __attribute__((aligned(4096), section(".dma")));
static uint8_t rx_cq[AXDZ_PKT_CQ_SIZE << LOG2] __attribute__((aligned(4096), section(".dma")));
static uint8_t tx_st[AXDZ_STATUS_RECORD_BYTES] __attribute__((aligned(64), section(".dma")));
static uint8_t rx_st[AXDZ_STATUS_RECORD_BYTES] __attribute__((aligned(64), section(".dma")));
static uint8_t tx_buf[1u << LOG2][SLOT] __attribute__((aligned(64), section(".dma")));
static uint8_t rx_buf[1u << LOG2][SLOT] __attribute__((aligned(64), section(".dma")));

static uint32_t lfsr = 0x1234567u;
static uint32_t rnd(void)
{
    lfsr ^= lfsr << 13;
    lfsr ^= lfsr >> 17;
    lfsr ^= lfsr << 5;
    return lfsr;
}

/* frame i: its tag, a local experimental EtherType, then bytes from i */
static uint32_t frame_len(uint32_t i)
{
    static const uint32_t fixed[] = {14, 59, 60, 61, 64, 1513, ETH_MAX};
    if (i < sizeof fixed / sizeof fixed[0])
        return fixed[i];
    return 14u + rnd() % (ETH_MAX - 13u);
}

static uint8_t frame_byte(uint32_t i, uint32_t k)
{
    if (k < 4)
        return (uint8_t)((TAG | i) >> (8 * k));
    if (k == 12)
        return 0x88;
    if (k == 13)
        return 0xB5;
    return (uint8_t)(i * 7u + k * 13u);
}

static void setup(axdz_queue_t *q, axdz_dev_t *dev, uint32_t index, void *sq, void *cq, void *st, uint32_t q_cfg)
{
    axdz_queue_cfg_t cfg = {sq, cq, st, LOG2, LOG2, 0x100u + index, 0, q_cfg};
    if (axdz_queue_init(q, dev, index) != AXDZ_OK)
        fail("queue_init", index, 0);
    int rc = axdz_queue_configure(q, &cfg);
    if (rc != AXDZ_OK)
        fail("configure", index, (uint32_t)rc);
    rc = axdz_queue_enable(q);
    if (rc != AXDZ_OK)
        fail("enable", index, (uint32_t)rc);
}

static void rx_post(axdz_queue_t *rx)
{
    int any = 0;
    while (axdz_sq_space(rx)) {
        uint32_t s = axdz_ring_slot(rx->sq_producer, LOG2);
        axdz_pkt_sq_t e = {0, AXDZ_VIRT_TO_DMA(rx_buf[s]), SLOT, s, AXDZ_OPCODE_PKT, 0};
        if (axdz_pkt_submit(rx, &e) != AXDZ_OK)
            fail("rx submit", s, 0);
        any = 1;
    }
    if (any)
        axdz_doorbell(rx);
}

int main(void)
{
    static axdz_dev_t dev;
    static axdz_queue_t tx, rx;

    puts_("\r\naxidmaZero Arty self-test\r\n");
    int rc = axdz_probe(&dev, DMA_BASE);
    if (rc != AXDZ_OK)
        fail("probe", (uint32_t)rc, 0);
    puts_("version ");
    putx(dev.version);
    puts_(" caps0 ");
    putx(dev.caps0);
    puts_("\r\n");
    /* queues from an earlier run back to DISABLED, so the image can be
     * reloaded without reprogramming; this also resets the MAC (stream_rst),
     * which is programmed below */
    rc = axdz_global_reset(&dev, 100000u);
    if (rc != AXDZ_OK)
        fail("global reset", (uint32_t)rc, 0);

    /* PHY out of reset (the shell holds it 200 ms), loopback at 100M full duplex */
    AXDZ_DELAY_US(300000);
    int phy = phy_find();
    if (phy < 0)
        fail("no DP83848 on MDIO", 0, 0);
    puts_("BMSR before loopback ");
    (void)mdio_rd((uint32_t)phy, 1);                                  /* link status latches low: read twice */
    putx(mdio_rd((uint32_t)phy, 1));
    puts_(" RX_FRAME ");
    putx(mac_rd(MAC_RX_FRAME));
    puts_("\r\n");
    mdio_wr((uint32_t)phy, 0, (1u << 14) | (1u << 13) | (1u << 8));   /* BMCR: loopback, 100M, FDX */
    AXDZ_DELAY_US(10000);
    if (!(mdio_rd((uint32_t)phy, 0) & (1u << 14)))
        fail("BMCR loopback not set", mdio_rd((uint32_t)phy, 0), 0);
    mac_wr(MAC_CTRL, 1u | 2u | 4u | (1u << 3) | (1u << 5));          /* TX, RX, promisc, 100M, FDX */

    setup(&rx, &dev, 1, rx_sq, rx_cq, rx_st, 0);
    setup(&tx, &dev, 0, tx_sq, tx_cq, tx_st, 0);
    rx_post(&rx);

    uint32_t sent = 0, done = 0, got = 0;
    uint32_t len[1u << LOG2];
    uint32_t want[FRAMES];
    for (uint32_t t = 0; got < FRAMES || done < FRAMES; t++) {
        if (t > 5000000u)
            fail("timeout", done, got);
        int posted = 0;
        /* at most one RX ring of frames in flight: a TX slot frees once its
         * frame is on the wire, before the looped copy is received, and an
         * RX side out of buffers would overflow the MAC's FIFO (a BAD_FRAME) */
        while (sent < FRAMES && sent - got < (1u << LOG2) && axdz_sq_space(&tx)) {
            uint32_t s = axdz_ring_slot(tx.sq_producer, LOG2), n = frame_len(sent);
            for (uint32_t k = 0; k < n; k++)
                tx_buf[s][k] = frame_byte(sent, k);
            AXDZ_CACHE_CLEAN(tx_buf[s], n);
            axdz_pkt_sq_t e = {AXDZ_VIRT_TO_DMA(tx_buf[s]), 0, n, sent,
                               AXDZ_OPCODE_PKT | AXDZ_PKT_SQ_CONTROL_SOP_MASK | AXDZ_PKT_SQ_CONTROL_EOP_MASK, 0};
            if (axdz_pkt_submit(&tx, &e) != AXDZ_OK)
                fail("tx submit", sent, 0);
            len[s] = n;
            want[sent] = n;
            sent++;
            posted = 1;
        }
        if (posted)
            axdz_doorbell(&tx);

        axdz_pkt_cq_t c;
        uint32_t n = 0;
        while (axdz_pkt_poll(&tx, &c) == AXDZ_OK) {
            uint32_t s = axdz_ring_slot(tx.cq_consumer - 1u, LOG2);
            if (c.cookie != done || c.status != (AXDZ_CQ_STATUS_SOF_MASK | AXDZ_CQ_STATUS_EOF_MASK)
                || c.actual_bytes != len[s])
                fail("tx completion", done, c.status);
            done++;
            n++;
        }
        if (n)
            axdz_cq_release(&tx, n);

        n = 0;
        while (axdz_pkt_poll(&rx, &c) == AXDZ_OK) {
            uint32_t s = c.cookie;
            if (got >= FRAMES)
                fail("rx extra frame", got, c.status);
            AXDZ_CACHE_INVALIDATE(rx_buf[s], SLOT);
            const uint8_t *b = rx_buf[s];
            uint32_t w = want[got] < ETH_MIN ? ETH_MIN : want[got];
            if ((c.status & (AXDZ_CQ_STATUS_ERROR_MASK | AXDZ_CQ_STATUS_BAD_FRAME_MASK
                             | AXDZ_CQ_STATUS_TRUNCATED_MASK | AXDZ_CQ_STATUS_ABORTED_MASK)))
                fail("rx status", got, c.status);
            if (c.actual_bytes != w || c.packet_bytes != w)
                fail("rx length", got, c.actual_bytes);
            for (uint32_t k = 0; k < w; k++) {
                uint8_t e = k < want[got] ? frame_byte(got, k) : 0;
                if (b[k] != e)
                    fail("rx data", got, k);
            }
            got++;
            n++;
        }
        if (n) {
            axdz_cq_release(&rx, n);
            rx_post(&rx);
        }
        AXDZ_DELAY_US(1);
    }

    puts_("TX_FRAME ");
    putx(mac_rd(MAC_TX_FRAME));
    puts_(" RX_FRAME ");
    putx(mac_rd(MAC_RX_FRAME));
    puts_(" RX_ERR ");
    putx(mac_rd(MAC_RX_ERR));
    puts_("\r\nAXDZ PASS\r\n");
    for (;;) {
    }
}
