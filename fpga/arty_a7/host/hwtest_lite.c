/*
 * axidmaZero - lite core hardware test on the Arty A7 harness
 * Author: Leonardo Capossio - bard0 design - hello@bard0.com
 * Copyright (c) 2026 Leonardo Capossio
 * SPDX-License-Identifier: Apache-2.0
 *
 * See hwtest_lite.h. Built with AXDZ_PLATFORM_HEADER="hwtest_platform.h"
 * next to the lite driver. Strict C99, no allocation; state is static, so
 * one test run at a time.
 */
#include <setjmp.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "hwtest_lite.h"
#include "axidmazero_lite.h"

/* harness registers (axidmaz_arty_lite_core.v) */
#define HR_ID        0x00u
#define HR_INFO      0x04u
#define HR_MODE      0x08u
#define HR_INJECT    0x0Cu
#define HR_ERR_LO    0x10u
#define HR_ERR_HI    0x14u
#define HR_ERR_RESP  0x18u
#define HR_STATUS    0x1Cu
#define HR_CLEAR     0x20u
#define HR_TX_PKTS   0x28u
#define HR_RX_PKTS   0x2Cu
#define HR_IRQ_EDGES 0x30u
#define HR_TX_FIRST  0x34u
#define HR_RX_LAST   0x38u
#define HR_TX_BYTES  0x3Cu
#define HR_LATENCY   0x40u
#define HR_INFLIGHT  0x44u
#define HR_TX_LAST   0x48u
#define HR_TX_USER   0x4Cu
#define HARNESS_ID   0x41584C48u          /* "AXLH" */

/* emacZero registers (emacZero docs/registers.md) */
#define MAC_CTRL       0x04u
#define MAC_STATUS     0x08u
#define MAC_MDIO_CMD   0x14u
#define MAC_MDIO_WDATA 0x18u
#define MAC_MDIO_RDATA 0x1Cu
#define MAC_TX_FRAME   0x28u
#define MAC_RX_FRAME   0x30u
#define MAC_RX_ERR     0x38u

/* DMA memory layout: rings, then a TX buffer and an RX area per entry */
#define MEM_MAX     (128u * 1024u)
#define TX_RING     0x00000u
#define RX_RING     0x00800u
#define TX_BUF0     0x01000u
#define TX_STRIDE   1536u
#define RX_AREA0    0x0D000u
#define RX_STRIDE   1664u                  /* guard, buffer, guard */
#define RX_GUARD    64u
#define RX_CAP      1536u
#define MAX_ENT     32u
#define GUARD       0xA5u
#define ETH_MIN     60u
#define ETH_MAX     1514u
#define LIMIT       200000u                /* poll iterations, each one bus access or more */

static const axdz_hw_ops_t *g;
static uint32_t sh[MEM_MAX / 4u];          /* host copy of the harness memory */
static uint32_t mem_bytes;
static jmp_buf fail_jb;
static axdz_lite_dev_t dev;
static axdz_lite_chan_t tx, rx;
static uint32_t ne;                        /* entries per channel */
static uint32_t rng;

/* --- logging and checks -------------------------------------------------- */

static void say(const char *fmt, ...)
{
    char line[200];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    g->log(line);
}

static void fail_at(int line, const char *fmt, ...)
{
    char msg[200];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof msg, fmt, ap);
    va_end(ap);
    if (g->abort && *g->abort)
        say("FAIL (line %d, after a bus error): %s", line, msg);
    else
        say("FAIL (line %d): %s", line, msg);
    longjmp(fail_jb, 1);
}

#define CHECK(c, ...) \
    do { \
        if (!(c) || (g->abort && *g->abort)) \
            fail_at(__LINE__, __VA_ARGS__); \
    } while (0)

/* --- platform hooks (hwtest_platform.h) ------------------------------------ */

uint32_t hw_mmio_read32(uintptr_t addr) { return g->rd32((uint32_t)addr); }
void hw_mmio_write32(uintptr_t addr, uint32_t val) { g->wr32((uint32_t)addr, val); }
void hw_delay_us(uint32_t us) { g->delay_us(us); }

static uint32_t off_of(const void *ptr)
{
    const uint8_t *p = (const uint8_t *)ptr, *b = (const uint8_t *)sh;
    if (p < b || p >= b + mem_bytes)
        fail_at(__LINE__, "pointer outside the DMA memory");
    return (uint32_t)(p - b);
}

uint64_t hw_virt_to_dma(const void *ptr) { return HW_MEM_BASE + off_of(ptr); }

static void span(const void *ptr, size_t len, uint32_t *w0, uint32_t *n)
{
    uint32_t a = off_of(ptr) & ~3u, e = (uint32_t)(off_of(ptr) + len + 3u) & ~3u;
    *w0 = a / 4u;
    *n = (e - a) / 4u;
}

void hw_cache_clean(const void *ptr, size_t len)
{
    uint32_t w0, n;
    if (len == 0u)
        return;
    span(ptr, len, &w0, &n);
    g->wr_block(HW_MEM_BASE + 4u * w0, sh + w0, n);
}

void hw_cache_invalidate(const void *ptr, size_t len)
{
    uint32_t w0, n;
    if (len == 0u)
        return;
    span(ptr, len, &w0, &n);
    g->rd_block(HW_MEM_BASE + 4u * w0, sh + w0, n);
}

/* --- helpers -------------------------------------------------------------- */

static uint8_t *mem8(uint32_t off) { return (uint8_t *)sh + off; }
static uint32_t har(uint32_t r) { return g->rd32(HW_HAR_BASE + r); }
static void har_wr(uint32_t r, uint32_t v) { g->wr32(HW_HAR_BASE + r, v); }
static uint32_t mac(uint32_t r) { return g->rd32(HW_MAC_BASE + r); }
static void mac_wr(uint32_t r, uint32_t v) { g->wr32(HW_MAC_BASE + r, v); }
static uint32_t creg(const axdz_lite_chan_t *ch, uint32_t r)
{
    return g->rd32(HW_CSR_BASE + AXDZ_LITE_CHAN_OFFSET(ch->index) + r);
}

static uint32_t rnd(void)
{
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    return rng;
}

/* packet i, byte k: a tag, then a pattern; bytes 12-13 a local EtherType */
static uint8_t pkt_byte(uint32_t i, uint32_t k)
{
    if (k < 4u)
        return (uint8_t)((0xD5000000u | i) >> (8u * k));
    if (k == 12u)
        return 0x88u;
    if (k == 13u)
        return 0xB5u;
    return (uint8_t)(i * 7u + k * 13u);
}

static uint8_t *tx_buf(uint32_t seq) { return mem8(TX_BUF0 + (seq % ne) * TX_STRIDE); }
static uint8_t *rx_area(uint32_t seq) { return mem8(RX_AREA0 + (seq % ne) * RX_STRIDE); }

static int reset_ch(axdz_lite_chan_t *ch)
{
    axdz_lite_cpl_t c;
    int rc;
    uint32_t k;
    /* PENDING: completions to consume first; a poll that cannot consume
     * them (FAULT) would loop forever, so the tries are bounded */
    for (k = 0; (rc = axdz_lite_reset(ch, 20000u)) == AXDZ_E_PENDING && k < 16u; k++)
        while (axdz_lite_poll(ch, &c) == AXDZ_OK) {
        }
    return rc;
}

static void start_ch(axdz_lite_chan_t *ch, uint32_t ring_off)
{
    int rc = axdz_lite_configure(ch, dev.ring ? mem8(ring_off) : 0, 0u);
    CHECK(rc == AXDZ_OK, "configure channel %u: %d", ch->index, rc);
    rc = axdz_lite_enable(ch);
    CHECK(rc == AXDZ_OK, "enable channel %u: %d", ch->index, rc);
}

/* flow(): packets sent with TLAST_TUSER (loopback, TX_USER builds), a bit each */
static uint8_t flow_tuser[256];

/* both channels back to a running, empty state; loopback, no injection */
static void fresh(void)
{
    axdz_lite_chan_t *chs[2] = {&rx, &tx};    /* RX first: it discards while TX drains */
    axdz_lite_cpl_t c;
    uint32_t i;

    memset(flow_tuser, 0, sizeof flow_tuser);    /* also after a failed tlast_tuser */
    har_wr(HR_ERR_LO, 0u);
    har_wr(HR_ERR_HI, 0u);
    har_wr(HR_INJECT, 0u);
    har_wr(HR_MODE, 0u);
    har_wr(HR_LATENCY, 1u << 8);           /* no added latency, one burst at a time */
    har_wr(HR_CLEAR, 1u);
    for (i = 0; i < 2u; i++) {
        uint32_t st = axdz_lite_state(chs[i]);
        if (st == AXDZ_LITE_QSTATE_RUNNING || st == AXDZ_LITE_QSTATE_STOPPING) {
            int rc = axdz_lite_stop(chs[i], 20000u);
            CHECK(rc == AXDZ_OK, "stop channel %u: %d", chs[i]->index, rc);
        }
    }
    for (i = 0; i < 2u; i++) {
        int rc = reset_ch(chs[i]);
        CHECK(rc == AXDZ_OK, "reset channel %u: %d", chs[i]->index, rc);
        while (axdz_lite_reclaim(chs[i], &c) == AXDZ_OK) {
        }
    }
    start_ch(&rx, RX_RING);
    start_ch(&tx, TX_RING);
}

static void rx_post(uint32_t cap)
{
    int any = 0;
    while (axdz_lite_space(&rx) != 0u) {
        uint8_t *a = rx_area(rx.prod);
        int rc;
        memset(a, GUARD, RX_STRIDE);
        AXDZ_CACHE_CLEAN(a, RX_STRIDE);
        rc = axdz_lite_submit(&rx, a + RX_GUARD, cap, 0u, rx.prod);
        CHECK(rc == AXDZ_OK, "RX submit: %d", rc);
        any = 1;
    }
    if (any)
        axdz_lite_doorbell(&rx);
}

static void tx_put(uint32_t i, uint32_t len, uint32_t flags)
{
    uint8_t *b = tx_buf(tx.prod);
    uint32_t k;
    int rc;
    for (k = 0; k < len; k++)
        b[k] = pkt_byte(i, k);
    AXDZ_CACHE_CLEAN(b, len);
    rc = axdz_lite_submit(&tx, b, len, flags, i);
    CHECK(rc == AXDZ_OK, "TX submit %u bytes: %d", len, rc);
}

static void tx_check(const axdz_lite_cpl_t *c, uint32_t i, uint32_t len)
{
    CHECK(c->cookie == i && c->bytes == len && c->flags == 0u && c->cls == AXDZ_LITE_ERRCLASS_NONE,
          "TX packet %u: cookie %u, %u bytes (want %u), flags %#x", i, c->cookie, c->bytes, len, c->flags);
}

/* RX result of packet i, sent with len bytes; mac: padded to 60 */
static void rx_check(const axdz_lite_cpl_t *c, uint32_t i, uint32_t len, uint32_t cap, int mac_path,
                     uint32_t want_flags)
{
    uint8_t *a = rx_area(c->seq), *b = a + RX_GUARD;
    uint32_t on_wire = mac_path && len < ETH_MIN ? ETH_MIN : len;
    uint32_t want = on_wire > cap ? cap : on_wire, k;
    uint32_t flags = want_flags | (on_wire > cap ? AXDZ_LITE_DESC_RESULT_TRUNCATED_MASK : 0u);
    uint32_t cls = (flags & AXDZ_LITE_DESC_RESULT_TRUNCATED_MASK) ? AXDZ_LITE_ERRCLASS_TRUNCATED
                   : (flags & AXDZ_LITE_DESC_RESULT_BAD_MASK) ? AXDZ_LITE_ERRCLASS_BAD_FRAME
                   : AXDZ_LITE_ERRCLASS_NONE;

    CHECK(c->addr == (uint32_t)AXDZ_VIRT_TO_DMA(b), "RX packet %u in the wrong buffer", i);
    AXDZ_CACHE_INVALIDATE(a, RX_STRIDE);
    CHECK(c->bytes == want && c->flags == flags && c->cls == cls,
          "RX packet %u: %u bytes flags %#x class %#x, want %u %#x %#x", i, c->bytes, c->flags, c->cls, want, flags,
          cls);
    for (k = 0; k < want; k++) {
        uint8_t e = k < len ? pkt_byte(i, k) : 0u;
        CHECK(b[k] == e, "RX packet %u byte %u: %#x, want %#x", i, k, b[k], e);
    }
    for (k = 0; k < RX_GUARD; k++)
        CHECK(a[k] == GUARD, "RX packet %u: guard before the buffer overwritten", i);
    for (k = want; k < cap + RX_GUARD; k++)
        CHECK(b[k] == GUARD, "RX packet %u: byte %u past BYTES %u overwritten", i, k, want);
}

typedef uint32_t (*len_fn)(uint32_t i);

/* n packets TX -> RX (loopback or the MAC), in order, nothing lost */
static void flow(uint32_t n, len_fn len_of, uint32_t cap, int mac_path)
{
    uint32_t sent = 0, txd = 0, got = 0, it = 0;
    uint32_t lens[256];
    axdz_lite_cpl_t c;

    CHECK(n <= 256u, "flow of %u packets", n);
    for (it = 0; it < n; it++)
        lens[it] = len_of(it);
    it = 0;
    while (txd < n || got < n) {
        int any = 0;
        CHECK(++it < LIMIT, "flow stalled: sent %u, TX done %u, RX %u of %u (TX state %u, RX state %u)", sent, txd,
              got, n, axdz_lite_state(&tx), axdz_lite_state(&rx));
        rx_post(cap);
        while (sent < n && axdz_lite_space(&tx) != 0u) {
            tx_put(sent, lens[sent], flow_tuser[sent] ? AXDZ_LITE_SUBMIT_TLAST_TUSER : 0u);
            sent++;
            any = 1;
        }
        if (any)
            axdz_lite_doorbell(&tx);
        while (axdz_lite_poll(&tx, &c) == AXDZ_OK) {
            CHECK(txd < sent, "TX completion without a submission");
            tx_check(&c, txd, lens[txd]);
            txd++;
        }
        while (axdz_lite_poll(&rx, &c) == AXDZ_OK) {
            CHECK(got < sent, "RX packet %u before it was sent", got);
            rx_check(&c, got, lens[got], cap, mac_path, flow_tuser[got] ? AXDZ_LITE_DESC_RESULT_BAD_MASK : 0u);
            got++;
        }
    }
}

static const uint32_t fixed_lens[] = {1, 2, 3, 4, 5, 63, 64, 65, 1513, ETH_MAX};
#define N_FIXED (sizeof fixed_lens / sizeof fixed_lens[0])

static uint32_t len_mixed(uint32_t i)
{
    return i < N_FIXED ? fixed_lens[i] : 1u + rnd() % ETH_MAX;
}

static uint32_t len_eth(uint32_t i)
{
    static const uint32_t f[] = {14, 59, 60, 61, 64, 1513, ETH_MAX};
    return i < sizeof f / sizeof f[0] ? f[i] : 14u + rnd() % (ETH_MAX - 13u);
}

static uint32_t len_small(uint32_t i)
{
    return 60u + (i & 3u);
}

/* one packet through an idle loopback, RX result flags checked */
static void one_tx(uint32_t i, uint32_t len, uint32_t cap, uint32_t tx_flags, uint32_t want_flags)
{
    axdz_lite_cpl_t c;
    uint32_t it = 0;
    int t = 0, r = 0;

    rx_post(cap);
    tx_put(i, len, tx_flags);
    axdz_lite_doorbell(&tx);
    while (!t || !r) {
        CHECK(++it < LIMIT, "packet %u stalled", i);
        if (!t && axdz_lite_poll(&tx, &c) == AXDZ_OK) {
            tx_check(&c, i, len);
            t = 1;
        }
        if (!r && axdz_lite_poll(&rx, &c) == AXDZ_OK) {
            rx_check(&c, i, len, cap, 0, want_flags);
            r = 1;
        }
    }
}

static void one(uint32_t i, uint32_t len, uint32_t cap, uint32_t want_flags)
{
    one_tx(i, len, cap, 0u, want_flags);
}

static void wait_state(axdz_lite_chan_t *ch, uint32_t st, const char *what)
{
    uint32_t it = 0;
    while (axdz_lite_state(ch) != st)
        CHECK(++it < LIMIT, "%s: channel %u in state %u", what, ch->index, axdz_lite_state(ch));
}

/* --- tests ---------------------------------------------------------------- */

static void t_probe(void)
{
    uint32_t id = har(HR_ID), info = har(HR_INFO), k, w[64];
    int rc;

    CHECK(id == HARNESS_ID, "harness ID %#x", id);
    mem_bytes = (info >> 8) << 8;
    CHECK(mem_bytes >= RX_AREA0 + MAX_ENT * RX_STRIDE && mem_bytes <= MEM_MAX, "harness memory %u bytes", mem_bytes);
    rc = axdz_lite_detect(HW_CSR_BASE);
    CHECK(rc == AXDZ_PERSONALITY_LITE, "detect: %d", rc);
    rc = axdz_lite_probe(&dev, HW_CSR_BASE);
    CHECK(rc == AXDZ_OK, "probe: %d", rc);
    CHECK(dev.ring == (info & 1u), "tier %u, harness says %u", dev.ring, info & 1u);
    say("  %s tier, version %#x, %u-entry rings, MAX_LEN %u, RX cap %u, burst %u, RX drop %u, memory %u KiB, "
        "%u MHz", dev.ring ? "ring" : "direct", dev.version, dev.ring ? 1u << dev.ring_log2 : 1u, dev.max_len,
        dev.rx_cap_max, dev.max_burst, dev.rx_drop, mem_bytes / 1024u, dev.clk_hz / 1000000u);
    ne = dev.ring ? 1u << dev.ring_log2 : 1u;
    CHECK(ne <= MAX_ENT && (!dev.ring || axdz_lite_ring_bytes(&dev) <= RX_RING), "ring geometry");
    /* the memory, both ends and a burst-sized stretch */
    for (k = 0; k < 64u; k++)
        w[k] = 0x5A000000u ^ (k * 0x01010101u) ^ rng;
    g->wr_block(HW_MEM_BASE, w, 64u);
    g->wr_block(HW_MEM_BASE + mem_bytes - 256u, w, 64u);
    memset(sh, 0, 256);
    g->rd_block(HW_MEM_BASE, sh, 64u);
    CHECK(memcmp(sh, w, 256) == 0, "memory readback at the start");
    g->rd_block(HW_MEM_BASE + mem_bytes - 256u, sh, 64u);
    CHECK(memcmp(sh, w, 256) == 0, "memory readback at the end");
    memset(sh, 0, sizeof sh);
    CHECK(axdz_lite_chan_init(&tx, &dev, AXDZ_LITE_CHAN_TX) == AXDZ_OK, "TX chan_init");
    CHECK(axdz_lite_chan_init(&rx, &dev, AXDZ_LITE_CHAN_RX) == AXDZ_OK, "RX chan_init");
    /* a previous run (or loop) may have left both channels anywhere */
    har_wr(HR_MODE, 0u);
    har_wr(HR_ERR_LO, 0u);
    har_wr(HR_ERR_HI, 0u);
    rc = axdz_lite_adopt(&rx, 20000u);
    CHECK(rc == AXDZ_OK, "RX adopt: %d", rc);
    rc = axdz_lite_adopt(&tx, 20000u);
    CHECK(rc == AXDZ_OK, "TX adopt: %d", rc);
    fresh();
}

static void t_loopback(void)
{
    uint32_t n = dev.ring ? 200u : 40u;
    fresh();
    har_wr(HR_CLEAR, 1u);
    flow(n, len_mixed, RX_CAP, 0);
    CHECK(har(HR_TX_PKTS) == n && har(HR_RX_PKTS) == n, "harness counted %u TX, %u RX packets", har(HR_TX_PKTS),
          har(HR_RX_PKTS));
    say("  %u packets of 1..%u bytes", n, ETH_MAX);
}

static void t_inject(void)
{
    static const uint32_t at[] = {0, 1, 3, 4, 59, 99};
    uint32_t k;
    fresh();
    for (k = 0; k < sizeof at / sizeof at[0]; k++) {
        har_wr(HR_INJECT, 0x80000000u | at[k]);
        one(k, 100u, RX_CAP, AXDZ_LITE_DESC_RESULT_BAD_MASK);
        CHECK(!(har(HR_INJECT) >> 31), "injection still armed");
        one(100u + k, 100u, RX_CAP, 0u);          /* the next one is clean */
    }
    /* TUSER on the last byte of an exact fit (64-byte buffers from here) */
    fresh();
    har_wr(HR_INJECT, 0x80000000u | 63u);
    one(200u, 64u, 64u, AXDZ_LITE_DESC_RESULT_BAD_MASK);
    say("  BAD on bytes 0..99 and on the last byte, clean packets between");
}

/* the harness TUSER counters (cleared by fresh()) against the packets flagged */
static void tx_user_seen(uint32_t bad, const char *what)
{
    uint32_t u = har(HR_TX_USER);
    CHECK((u & 0xFFFFu) == bad && (u >> 16) == 0u, "%s: harness saw TUSER on %u TLAST beats and %u others, "
          "want %u and 0", what, u & 0xFFFFu, u >> 16, bad);
}

/* TLAST_TUSER: TUSER[0] on the TLAST beat only, looped back into RX TUSER, so the
 * flagged packet (and no other) completes BAD */
static void t_tlast_tuser(void)
{
    static const uint32_t lens[] = {1, 2, 3, 4, 5, 63, 64, 65, 100, ETH_MAX};
    uint32_t k, n, bad = 0, total = 0;
    int rc;

    fresh();
    rc = axdz_lite_check(&rx, (uint32_t)AXDZ_VIRT_TO_DMA(rx_area(0) + RX_GUARD), RX_CAP);
    CHECK(rc == AXDZ_OK, "RX check: %d", rc);
    rc = axdz_lite_submit(&rx, rx_area(0) + RX_GUARD, RX_CAP, AXDZ_LITE_SUBMIT_TLAST_TUSER, 0u);
    CHECK(rc == AXDZ_E_INVAL, "RX submit with TLAST_TUSER: %d, want refused", rc);
    if (!dev.tx_user) {
        rc = axdz_lite_submit(&tx, tx_buf(0), 4u, AXDZ_LITE_SUBMIT_TLAST_TUSER, 0u);
        CHECK(rc == AXDZ_E_INVAL, "TX submit with TLAST_TUSER, no TX_USER: %d, want refused", rc);
        say("  not built (LITE_INFO.TX_USER 0): TLAST_TUSER refused");
        return;
    }
    /* 0.8, or 0.9 when ADDR_HI is built too */
    CHECK((dev.version & AXDZ_LITE_VERSION_ABI_MINOR_MASK) >> AXDZ_LITE_VERSION_ABI_MINOR_LSB
              == (dev.addr_bits > 32u ? AXDZ_LITE_ABI_MINOR_ADDR_HI : AXDZ_LITE_ABI_MINOR_TX_USER),
          "TX_USER build reports version %#x", dev.version);
    /* one at a time: every length flagged, then clean */
    for (k = 0; k < sizeof lens / sizeof lens[0]; k++) {
        one_tx(k, lens[k], RX_CAP, AXDZ_LITE_SUBMIT_TLAST_TUSER, AXDZ_LITE_DESC_RESULT_BAD_MASK);
        one_tx(100u + k, lens[k], RX_CAP, 0u, 0u);
    }
    tx_user_seen(k, "single packets");
    total += 2u * k;
    /* flagged and truncated by its buffer (TUSER in the discarded tail): BAD and
     * TRUNCATED; then an exact fit */
    fresh();
    one_tx(200u, 100u, 64u, AXDZ_LITE_SUBMIT_TLAST_TUSER, AXDZ_LITE_DESC_RESULT_BAD_MASK);
    one_tx(201u, 64u, 64u, AXDZ_LITE_SUBMIT_TLAST_TUSER, AXDZ_LITE_DESC_RESULT_BAD_MASK);
    tx_user_seen(2u, "truncated packets");
    total += 2u;
    /* back to back, flags mixed */
    fresh();
    n = dev.ring ? 200u : 40u;
    for (k = 0; k < n; k++) {
        flow_tuser[k] = (uint8_t)(k < 4u ? k & 1u : rnd() & 1u);
        bad += flow_tuser[k];
    }
    flow(n, len_mixed, RX_CAP, 0);
    memset(flow_tuser, 0, sizeof flow_tuser);
    tx_user_seen(bad, "back to back");
    total += n;
    say("  %u packets, %u flagged: BAD exactly on those, TUSER only on TLAST", total,
        (uint32_t)(sizeof lens / sizeof lens[0]) + 2u + bad);
}

static void t_truncate(void)
{
    fresh();
    one(0, 200u, 64u, 0u);
    one(1, 65u, 64u, 0u);
    one(2, 64u, 64u, 0u);
    one(3, 63u, 64u, 0u);
    /* TUSER only in the discarded tail: BAD and TRUNCATED */
    har_wr(HR_INJECT, 0x80000000u | 70u);
    one(4, 80u, 64u, AXDZ_LITE_DESC_RESULT_BAD_MASK);
    say("  64-byte buffers: 200, 65, 64, 63 bytes, BAD in the tail");
}

static void t_fault(void)
{
    axdz_lite_error_t e;
    axdz_lite_cpl_t c;
    uint32_t a, n = 0;

    /* a TX payload read answered SLVERR: TX faults, RX is untouched */
    fresh();
    rx_post(RX_CAP);
    a = (uint32_t)AXDZ_VIRT_TO_DMA(tx_buf(tx.prod)) + 64u;
    har_wr(HR_ERR_RESP, 2u);
    har_wr(HR_ERR_LO, a);
    har_wr(HR_ERR_HI, a + 4u);
    tx_put(0, 300u, 0u);
    axdz_lite_doorbell(&tx);
    wait_state(&tx, AXDZ_LITE_QSTATE_FAULT, "TX read fault");
    axdz_lite_error(&tx, &e);
    CHECK(e.valid && e.cls == AXDZ_LITE_ERRCLASS_AXI_RD_PAYLOAD && e.resp == 2u && e.seq_valid && e.seq == 0u,
          "TX error: class %#x resp %u seq %u", e.cls, e.resp, e.seq);
    CHECK(har(HR_TX_PKTS) == 0u, "a packet left after a read error");
    CHECK(axdz_lite_state(&rx) == AXDZ_LITE_QSTATE_RUNNING, "RX disturbed by the TX fault");
    har_wr(HR_ERR_HI, 0u);
    CHECK(reset_ch(&tx) == AXDZ_OK, "TX reset from FAULT");
    while (axdz_lite_reclaim(&tx, &c) == AXDZ_OK)
        n++;
    CHECK(n == 1u, "TX reclaimed %u", n);
    start_ch(&tx, TX_RING);
    flow(8u, len_small, RX_CAP, 0);

    /* an RX payload write answered SLVERR: RX faults, TX carries on */
    fresh();
    rx_post(RX_CAP);
    a = (uint32_t)AXDZ_VIRT_TO_DMA(rx_area(rx.consumed) + RX_GUARD) + 32u;
    har_wr(HR_ERR_LO, a);
    har_wr(HR_ERR_HI, a + 4u);
    tx_put(0, 300u, 0u);
    axdz_lite_doorbell(&tx);
    wait_state(&rx, AXDZ_LITE_QSTATE_FAULT, "RX write fault");
    axdz_lite_error(&rx, &e);
    CHECK(e.valid && e.cls == AXDZ_LITE_ERRCLASS_AXI_WR_PAYLOAD && e.resp == 2u, "RX error: class %#x resp %u",
          e.cls, e.resp);
    n = 0;
    while (n < LIMIT && axdz_lite_poll(&tx, &c) != AXDZ_OK)
        n++;
    CHECK(n < LIMIT, "TX did not complete with RX in FAULT");
    tx_check(&c, 0, 300u);
    har_wr(HR_ERR_HI, 0u);
    CHECK(reset_ch(&rx) == AXDZ_OK, "RX reset from FAULT");
    while (axdz_lite_reclaim(&rx, &c) == AXDZ_OK) {
    }
    start_ch(&rx, RX_RING);
    flow(8u, len_small, RX_CAP, 0);
    say("  TX read SLVERR and RX write SLVERR: fault, reset, reclaim, traffic again");
}

static void t_irq(void)
{
    axdz_lite_cpl_t c;
    uint32_t k, it, batch = dev.ring ? 4u : 1u;

    fresh();
    rx_post(RX_CAP);
    har_wr(HR_CLEAR, 1u);
    axdz_lite_irq_mask(&tx, AXDZ_LITE_IRQ_STATUS_COMPLETE_MASK);
    axdz_lite_irq_global(&dev, 1);
    axdz_lite_irq_coal(&tx, batch, 255u);
    axdz_lite_irq_arm(&tx);
    CHECK(!(har(HR_STATUS) & 1u), "interrupt before any completion");
    /* Over a slow bus the 255 us age runs out between single packets, so
     * the batch goes in one doorbell: the count is seen, not the wait */
    for (k = 0; g->slow_bus && k + 1u < batch; k++) {
        tx_put(k, 100u, 0u);
        rx_post(RX_CAP);
    }
    for (; k + 1u < batch; k++) {
        tx_put(k, 100u, 0u);
        axdz_lite_doorbell(&tx);
        for (it = 0; (creg(&tx, AXDZ_LITE_CREG_DONE) & 0xFFFFu) != k + 1u; it++)
            CHECK(it < LIMIT, "TX completion %u", k);
        CHECK(!(har(HR_STATUS) & 1u), "interrupt after %u of %u completions", k + 1u, batch);
        rx_post(RX_CAP);
    }
    tx_put(k, 100u, 0u);
    axdz_lite_doorbell(&tx);
    for (it = 0; !(har(HR_STATUS) & 1u); it++)
        CHECK(it < LIMIT, "no interrupt after %u completions", batch);
    CHECK(har(HR_IRQ_EDGES) == 1u, "%u interrupt edges", har(HR_IRQ_EDGES));
    CHECK(axdz_lite_irq_pending(&dev) & 1u, "IRQ_PENDING %#x", axdz_lite_irq_pending(&dev));
    for (k = 0; k < batch; k++) {
        CHECK(axdz_lite_poll(&tx, &c) == AXDZ_OK, "TX completion %u", k);
        tx_check(&c, k, 100u);
    }
    CHECK(axdz_lite_irq_ack(&tx) & AXDZ_LITE_IRQ_STATUS_COMPLETE_MASK, "COMPLETE not set");
    axdz_lite_irq_arm(&tx);
    CHECK(!(har(HR_STATUS) & 1u), "interrupt after the service");
    axdz_lite_irq_global(&dev, 0);
    axdz_lite_irq_mask(&tx, 0u);
    while (axdz_lite_poll(&rx, &c) == AXDZ_OK) {
    }
    say("  COMPLETE after %u completions, line and IRQ_PENDING seen, cleared by ack and arm", batch);
}

static void t_throughput(void)
{
    axdz_lite_cpl_t c;
    uint32_t n = ne, k, it, cyc, bytes;

    fresh();
    rx_post(RX_CAP);
    if (!dev.ring)
        har_wr(HR_CLEAR, 1u);              /* the direct tier starts at its LEN write */
    for (k = 0; k < n; k++)
        tx_put(k, ETH_MAX, 0u);
    if (dev.ring)
        har_wr(HR_CLEAR, 1u);              /* the ring tier at the doorbell */
    axdz_lite_doorbell(&tx);
    for (it = 0; har(HR_RX_PKTS) != n; it++)
        CHECK(it < LIMIT, "%u of %u packets back", har(HR_RX_PKTS), n);
    cyc = har(HR_RX_LAST) - har(HR_TX_FIRST);
    bytes = har(HR_TX_BYTES);
    CHECK(bytes == n * ETH_MAX, "TX_BYTES %u", bytes);
    for (k = 0; k < n; k++) {
        CHECK(axdz_lite_poll(&tx, &c) == AXDZ_OK, "TX completion %u", k);
        tx_check(&c, k, ETH_MAX);
        CHECK(axdz_lite_poll(&rx, &c) == AXDZ_OK, "RX completion %u", k);
        rx_check(&c, k, ETH_MAX, RX_CAP, 0, 0u);
    }
    say("  %u x %u bytes in %u clocks: %u.%02u bytes per clock (%u Mb/s at %u MHz)", n, ETH_MAX, cyc,
        bytes / cyc, (uint32_t)((uint64_t)bytes * 100u / cyc % 100u),
        (uint32_t)((uint64_t)bytes * 8u * (dev.clk_hz / 1000000u) / cyc), dev.clk_hz / 1000000u);
    if (dev.ring)
        CHECK((uint64_t)bytes * 10u >= (uint64_t)cyc * 9u, "below 0.9 bytes per clock");
}

/* 60-byte packets against a memory round trip: the harness gives read
 * data and write responses LAT_CLK clocks late (plus its own one, so the
 * round trip is tests/cosim's latency 64) and takes 1 or 4 bursts in
 * flight. TX alone (the stream sunk) and TX with RX (loopback), every
 * packet posted before one doorbell, so the host does not set the pace and
 * the clock counts equal the Verilated harness's. */
#define LAT_CLK 63u

static uint32_t lat_run(uint32_t depth, int sink, uint32_t *inflight)
{
    axdz_lite_cpl_t c;
    uint32_t n = ne, k, it, cyc, bytes;

    fresh();
    har_wr(HR_LATENCY, depth << 8 | LAT_CLK);
    har_wr(HR_MODE, sink ? 2u : 0u);
    if (!sink)
        rx_post(RX_CAP);
    for (k = 0; k < n; k++)
        tx_put(k, ETH_MIN, 0u);
    har_wr(HR_CLEAR, 1u);
    axdz_lite_doorbell(&tx);
    for (it = 0; har(sink ? HR_TX_PKTS : HR_RX_PKTS) != n; it++)
        CHECK(it < LIMIT, "%u of %u packets", har(sink ? HR_TX_PKTS : HR_RX_PKTS), n);
    cyc = har(sink ? HR_TX_LAST : HR_RX_LAST) - har(HR_TX_FIRST);
    bytes = har(HR_TX_BYTES);
    *inflight = har(HR_INFLIGHT);
    CHECK(bytes == n * ETH_MIN, "TX_BYTES %u", bytes);
    for (k = 0; k < n; k++) {
        for (it = 0; axdz_lite_poll(&tx, &c) != AXDZ_OK; it++)
            CHECK(it < LIMIT, "TX completion %u", k);
        tx_check(&c, k, ETH_MIN);
        if (!sink) {
            for (it = 0; axdz_lite_poll(&rx, &c) != AXDZ_OK; it++)
                CHECK(it < LIMIT, "RX completion %u", k);
            rx_check(&c, k, ETH_MIN, RX_CAP, 0, 0u);
        }
    }
    CHECK((*inflight & 15u) <= depth && (*inflight >> 8 & 15u) <= depth, "INFLIGHT %#x over depth %u", *inflight,
          depth);
    say("  depth %u, %s: %u x %u bytes in %u clocks, %u.%03u bytes per clock; bursts in flight %u read, %u write",
        depth, sink ? "TX alone" : "TX and RX (loopback)", n, ETH_MIN, cyc, bytes / cyc,
        (uint32_t)((uint64_t)bytes * 1000u / cyc % 1000u), *inflight & 15u, *inflight >> 8 & 15u);
    return cyc;
}

static void t_latency(void)
{
    uint32_t outst = har(HR_INFO) >> 4 & 7u, c1, c4, f1, f4, mode;

    if (!dev.ring) {
        say("  ring tier only (the direct tier sends a packet per software round trip)");
        return;
    }
    say("  memory round trip %u clocks (tests/cosim latency %u), core OUTSTANDING %u", LAT_CLK + 1u, LAT_CLK + 1u,
        outst);
    for (mode = 0; mode < 2u; mode++) {
        c1 = lat_run(1u, mode == 0u, &f1);
        c4 = lat_run(4u, mode == 0u, &f4);
        CHECK((f1 & 15u) == 1u, "one burst taken, %u read bursts in flight", f1 & 15u);
        if (outst > 1u) {
            /* the core overlaps round trips once the memory takes them: TX
             * alone at least two reads; with RX too, every read burst the
             * core may have and more than one write */
            CHECK((f4 & 15u) > 1u, "depth 4: %u read bursts in flight", f4 & 15u);
            CHECK(mode == 0u || ((f4 & 15u) == outst && (f4 >> 8 & 15u) > 1u),
                  "depth 4, loopback: %u read and %u write bursts in flight, OUTSTANDING %u", f4 & 15u,
                  f4 >> 8 & 15u, outst);
            CHECK(c4 < c1, "depth 4 not faster: %u clocks against %u", c4, c1);
        } else
            CHECK(c4 == c1 && (f4 & 15u) == 1u, "OUTSTANDING 1 changed with depth: %u against %u clocks", c4, c1);
    }
    fresh();
}

/* MDIO through emacZero */
static void mdio_wait(void)
{
    uint32_t it = 0;
    while (mac(MAC_STATUS) & (1u << 2)) {
        CHECK(++it < 10000u, "MDIO busy");
        g->delay_us(10u);
    }
}

static uint32_t mdio_rd(uint32_t phy, uint32_t r)
{
    mdio_wait();
    mac_wr(MAC_MDIO_CMD, r | (phy << 5) | (1u << 11));
    mdio_wait();
    return mac(MAC_MDIO_RDATA) & 0xFFFFu;
}

static void mdio_wr(uint32_t phy, uint32_t r, uint32_t v)
{
    mdio_wait();
    mac_wr(MAC_MDIO_WDATA, v);
    mac_wr(MAC_MDIO_CMD, r | (phy << 5) | (1u << 10) | (1u << 11));
    mdio_wait();
}

/* frames received before loopback, through the RX channel to nowhere,
 * until 20 ms pass with none */
static uint32_t mac_drain(void)
{
    axdz_lite_cpl_t c;
    uint32_t n = 0, it, got;

    for (it = 0;; it++) {
        rx_post(RX_CAP);
        g->delay_us(20000u);
        for (got = 0; axdz_lite_poll(&rx, &c) == AXDZ_OK; got++) {
        }
        n += got;
        if (got == 0u)
            return n;
        CHECK(it < 64u, "MAC RX still receiving in PHY loopback (%u frames)", n);
    }
}

static void t_mac(void)
{
    uint32_t phy, it, tx0, rx0, err0, stale, n = 60u;

    fresh();
    for (it = 0; !(har(HR_STATUS) & 2u); it++) {
        CHECK(it < 1000u, "PHY still in reset");
        g->delay_us(1000u);
    }
    g->delay_us(20000u);
    for (phy = 0; phy < 32u && mdio_rd(phy, 2u) != 0x2000u; phy++) {
    }
    CHECK(phy < 32u, "no DP83848 on MDIO (PHYIDR1 0x2000)");
    /* emacZero leaves reset with TX and RX on: with a cable on a live
     * network, broadcasts wait in its RX FIFO (mode 0 holds the stream) */
    mac_wr(MAC_CTRL, 0u);
    mdio_wr(phy, 0u, (1u << 14) | (1u << 13) | (1u << 8));     /* BMCR: loopback, 100M, full duplex */
    g->delay_us(10000u);
    CHECK(mdio_rd(phy, 0u) & (1u << 14), "BMCR loopback not set");
    mac_wr(MAC_CTRL, 1u | 2u | 4u | (1u << 3) | (1u << 5));     /* TX, RX, promiscuous, 100M, FDX */
    har_wr(HR_MODE, 1u);
    stale = mac_drain();
    fresh();                                /* channels and counters from zero */
    har_wr(HR_MODE, 1u);
    tx0 = mac(MAC_TX_FRAME);
    rx0 = mac(MAC_RX_FRAME);
    err0 = mac(MAC_RX_ERR);
    flow(n, len_eth, RX_CAP, 1);
    CHECK(mac(MAC_TX_FRAME) - tx0 == n && mac(MAC_RX_FRAME) - rx0 == n && mac(MAC_RX_ERR) == err0,
          "MAC counters: TX %u RX %u errors %u", mac(MAC_TX_FRAME) - tx0, mac(MAC_RX_FRAME) - rx0,
          mac(MAC_RX_ERR) - err0);
    har_wr(HR_MODE, 0u);
    mdio_wr(phy, 0u, (1u << 13) | (1u << 8));
    say("  PHY %u in loopback: %u frames of 14..%u bytes, padded to 60, data checked (%u stale frames drained)",
        phy, n, ETH_MAX, stale);
}

/* --- entry ----------------------------------------------------------------- */

static const struct {
    uint32_t bit;
    const char *name;
    void (*fn)(void);
} tests[] = {
    {HW_T_PROBE, "probe", t_probe},
    {HW_T_LOOPBACK, "loopback", t_loopback},
    {HW_T_INJECT, "inject", t_inject},
    {HW_T_TRUNCATE, "truncate", t_truncate},
    {HW_T_FAULT, "fault", t_fault},
    {HW_T_IRQ, "irq", t_irq},
    {HW_T_THROUGHPUT, "throughput", t_throughput},
    {HW_T_MAC, "mac", t_mac},
    {HW_T_LATENCY, "latency", t_latency},
    {HW_T_TLAST_TUSER, "tlast_tuser", t_tlast_tuser},
};

uint32_t axdz_hwtest_lite_run(const axdz_hw_ops_t *ops, uint32_t sel, uint32_t seed)
{
    volatile uint32_t k;                      /* read after longjmp() */

    g = ops;
    rng = seed ? seed : 1u;
    sel |= HW_T_PROBE;                        /* every test needs the device */
    for (k = 0; k < sizeof tests / sizeof tests[0]; k++) {
        if (!(sel & tests[k].bit))
            continue;
        say("--- %s", tests[k].name);
        if (setjmp(fail_jb))
            return tests[k].bit;
        tests[k].fn();
        say("PASS %s", tests[k].name);
    }
    return 0;
}
