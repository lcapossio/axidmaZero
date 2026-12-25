/*
 * axidmaZero - bare-metal driver, lite personality
 * Author: Leonardo Capossio - bard0 design - hello@bard0.com
 * Copyright (c) 2026 Leonardo Capossio
 * SPDX-License-Identifier: GPL-2.0-only OR Apache-2.0
 *
 * Both tiers of the lite core. The same file runs in the Verilator
 * co-simulation (tests/cosim) and on the board; everything platform
 * specific goes through axidmazero_platform.h. Semantics:
 * docs/abi_lite.md (discovery section 2, register rules section 4,
 * states section 7, rings section 8, direct tier section 9, publication
 * and interrupts section 10, STOP/RESET/faults section 13).
 */
#include "axidmazero_lite.h"

#ifdef __KERNEL__
#include <linux/string.h>
#else
#include <string.h>
#endif

#define CREG(ch, off) ((ch)->dev->base + AXDZ_LITE_CHAN_OFFSET((ch)->index) + (off))
#define SEQ_MASK 0xFFFFu

static uint32_t rd32(uintptr_t addr)
{
    return AXDZ_MMIO_READ32(addr);
}

static void wr32(uintptr_t addr, uint32_t val)
{
    AXDZ_MMIO_WRITE32(addr, val);
}

static uint32_t field(uint32_t v, uint32_t mask, uint32_t lsb)
{
    return (v & mask) >> lsb;
}

static uint32_t c_status(const axdz_lite_chan_t *ch)
{
    return rd32(CREG(ch, AXDZ_LITE_CREG_STATUS));
}

static uint32_t state_of(uint32_t status)
{
    return status & AXDZ_LITE_STATUS_STATE_MASK;
}

/* Issue a channel command; the channel acts on it at once, so one read of
 * STATUS afterwards shows its effect (or CMD_ERR). */
static uint32_t c_cmd(axdz_lite_chan_t *ch, uint32_t cmd)
{
    wr32(CREG(ch, AXDZ_LITE_CREG_CMD), cmd);
    return c_status(ch);
}

static uint8_t *slot_of(const axdz_lite_chan_t *ch, uint32_t seq)
{
    uint32_t n = 1u << ch->dev->ring_log2;
    return ch->ring + ((uintptr_t)(seq & (n - 1u)) << ch->dev->stride_log2);
}

/* The device address of a 32-bit buffer address of the channel: its
 * ADDR_HI window on top. */
static uint64_t dev_addr(const axdz_lite_chan_t *ch, uint32_t lo)
{
    return ((uint64_t)ch->window << 32) | lo;
}

/* Descriptors are little-endian 32-bit words at 4-byte aligned offsets of
 * an aligned slot (memcpy: the slot may be read by hardware, the CPU sees
 * it only through these copies). On a little-endian GCC or Clang build
 * each is one word access: byte accesses would be four bus writes per
 * word through a write-through cache. */
#if defined(__GNUC__) && defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
static uint32_t ld32(const uint8_t *p)
{
    uint32_t v;
    memcpy(&v, __builtin_assume_aligned(p, 4), sizeof(v));
    return v;
}

static void st32(uint8_t *p, uint32_t v)
{
    memcpy(__builtin_assume_aligned(p, 4), &v, sizeof(v));
}
#else
static uint32_t ld32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void st32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}
#endif

/* --- device ------------------------------------------------------------- */

int axdz_lite_detect(uintptr_t base)
{
    if (rd32(base + AXDZ_LITE_REG_ID) != AXDZ_LITE_ID)
        return AXDZ_E_ID;
    return (rd32(base + AXDZ_LITE_REG_CAPS0) & AXDZ_LITE_CAP_LITE) ? AXDZ_PERSONALITY_LITE : AXDZ_PERSONALITY_FULL;
}

int axdz_lite_probe(axdz_lite_dev_t *dev, uintptr_t base)
{
    uint32_t v, minor, info, lim, addr_hi;

    memset(dev, 0, sizeof(*dev));
    dev->base = base;
    if (rd32(base + AXDZ_LITE_REG_ID) != AXDZ_LITE_ID)
        return AXDZ_E_ID;
    v = rd32(base + AXDZ_LITE_REG_VERSION);
    /* Both stream widths share the same software contract; 0.8 (either
     * width) adds TX_USER and 0.9 ADDR_HI, both discovered in LITE_INFO. */
    minor = field(v, AXDZ_LITE_VERSION_ABI_MINOR_MASK, AXDZ_LITE_VERSION_ABI_MINOR_LSB);
    if (field(v, AXDZ_LITE_VERSION_ABI_MAJOR_MASK, AXDZ_LITE_VERSION_ABI_MAJOR_LSB) != AXDZ_LITE_ABI_MAJOR
        || (minor != AXDZ_LITE_ABI_MINOR && minor != AXDZ_LITE_ABI_MINOR_STREAM32
            && minor != AXDZ_LITE_ABI_MINOR_TX_USER && minor != AXDZ_LITE_ABI_MINOR_ADDR_HI))
        return AXDZ_E_ABI;
    dev->version = v;
    dev->caps0 = rd32(base + AXDZ_LITE_REG_CAPS0);
    if (!(dev->caps0 & AXDZ_LITE_CAP_LITE))
        return AXDZ_E_ABI;
    info = rd32(base + AXDZ_LITE_REG_LITE_INFO);
    lim = rd32(base + AXDZ_LITE_REG_LITE_LIMITS);
    dev->lite_info = info;
    dev->max_len = rd32(base + AXDZ_LITE_REG_MAX_LEN);
    dev->clk_hz = rd32(base + AXDZ_LITE_REG_CLK_HZ);
    dev->ring = field(info, AXDZ_LITE_LITE_INFO_DESCRIPTOR_RING_MASK, AXDZ_LITE_LITE_INFO_DESCRIPTOR_RING_LSB);
    dev->ring_log2 = field(info, AXDZ_LITE_LITE_INFO_RING_LOG2_MASK, AXDZ_LITE_LITE_INFO_RING_LOG2_LSB);
    dev->stride_log2 = field(info, AXDZ_LITE_LITE_INFO_STRIDE_LOG2_MASK, AXDZ_LITE_LITE_INFO_STRIDE_LOG2_LSB);
    dev->tx_slots = field(info, AXDZ_LITE_LITE_INFO_TX_SLOTS_MASK, AXDZ_LITE_LITE_INFO_TX_SLOTS_LSB);
    dev->rx_drop = field(info, AXDZ_LITE_LITE_INFO_RX_DROP_MASK, AXDZ_LITE_LITE_INFO_RX_DROP_LSB);
    dev->tx_user = field(info, AXDZ_LITE_LITE_INFO_TX_USER_MASK, AXDZ_LITE_LITE_INFO_TX_USER_LSB);
    addr_hi = field(info, AXDZ_LITE_LITE_INFO_ADDR_HI_MASK, AXDZ_LITE_LITE_INFO_ADDR_HI_LSB);
    dev->addr_bits = field(rd32(base + AXDZ_LITE_REG_BUS_INFO), AXDZ_LITE_BUS_INFO_Q_ADDR_BITS_MASK,
                           AXDZ_LITE_BUS_INFO_Q_ADDR_BITS_LSB);
    /* ADDR_HI is the ABI 0.9 addition: reported exactly by 0.9 cores, which
     * report TX_USER by LITE_INFO alone; before 0.9, TX_USER is reported
     * exactly by 0.8 */
    if (minor == AXDZ_LITE_ABI_MINOR_ADDR_HI) {
        if (!addr_hi || dev->addr_bits <= 32u || dev->addr_bits > AXDZ_LITE_ADDR_BITS_MAX)
            return AXDZ_E_ABI;
    } else if (addr_hi || dev->addr_bits != 32u || dev->tx_user != (minor == AXDZ_LITE_ABI_MINOR_TX_USER)) {
        return AXDZ_E_ABI;
    }
    dev->max_burst = field(lim, AXDZ_LITE_LITE_LIMITS_MAX_BURST_MASK, AXDZ_LITE_LITE_LIMITS_MAX_BURST_LSB);
    dev->rx_fifo_words = field(lim, AXDZ_LITE_LITE_LIMITS_RX_FIFO_WORDS_MASK, AXDZ_LITE_LITE_LIMITS_RX_FIFO_WORDS_LSB);
    dev->rx_cap_max = field(lim, AXDZ_LITE_LITE_LIMITS_RX_CAP_MAX_MASK, AXDZ_LITE_LITE_LIMITS_RX_CAP_MAX_LSB);
    if (field(info, AXDZ_LITE_LITE_INFO_SEQ_BITS_MASK, AXDZ_LITE_LITE_INFO_SEQ_BITS_LSB) != AXDZ_LITE_SEQ_BITS
        || dev->max_len == 0u || dev->rx_cap_max < 4u)
        return AXDZ_E_INVAL;
    if (dev->ring
        && (field(info, AXDZ_LITE_LITE_INFO_DESC_REV_MASK, AXDZ_LITE_LITE_INFO_DESC_REV_LSB) != AXDZ_LITE_DESC_REV
            || dev->ring_log2 < AXDZ_LITE_RING_LOG2_MIN || dev->ring_log2 > AXDZ_LITE_RING_LOG2_MAX
            || (dev->stride_log2 != 4u && dev->stride_log2 != 6u)))
        return AXDZ_E_INVAL;
    return AXDZ_OK;
}

uint32_t axdz_lite_ring_bytes(const axdz_lite_dev_t *dev)
{
    return dev->ring ? 1u << (dev->ring_log2 + dev->stride_log2) : 0u;
}

void axdz_lite_irq_global(axdz_lite_dev_t *dev, int enable)
{
    dev->irq_en = enable ? AXDZ_LITE_GLOBAL_CTRL_IRQ_EN_MASK : 0u;
    wr32(dev->base + AXDZ_LITE_REG_GLOBAL_CTRL, dev->irq_en);
}

uint32_t axdz_lite_irq_pending(const axdz_lite_dev_t *dev)
{
    return rd32(dev->base + AXDZ_LITE_REG_IRQ_PENDING);
}

/* --- channel lifecycle -------------------------------------------------- */

int axdz_lite_chan_init(axdz_lite_chan_t *ch, axdz_lite_dev_t *dev, uint32_t index)
{
    memset(ch, 0, sizeof(*ch));
    if (index >= AXDZ_LITE_NUM_CHANS)
        return AXDZ_E_INVAL;
    ch->dev = dev;
    ch->index = index;
    return AXDZ_OK;
}

/* Forget every sequence: hardware zeroes PROD and DONE on entering DISABLED. */
static void c_forget(axdz_lite_chan_t *ch)
{
    ch->prod = ch->posted = ch->consumed = ch->done_seen = 0u;
}

int axdz_lite_configure(axdz_lite_chan_t *ch, void *ring, uint32_t cfg)
{
    return axdz_lite_configure_dma(ch, ring, ring != 0 ? AXDZ_VIRT_TO_DMA(ring) : 0u, cfg);
}

/* hi fits ADDR_HI: 0 without it, else bits addr_bits-1:32 */
static int window_ok(const axdz_lite_dev_t *dev, uint64_t hi)
{
    return hi == 0u || (dev->addr_bits > 32u && (hi >> (dev->addr_bits - 32u)) == 0u);
}

int axdz_lite_set_window(axdz_lite_chan_t *ch, uint32_t hi)
{
    if (ch->dev->ring || !window_ok(ch->dev, hi))
        return AXDZ_E_INVAL;
    if (state_of(c_status(ch)) != AXDZ_LITE_QSTATE_DISABLED)
        return AXDZ_E_STATE;
    /* reclaim() reports addresses in the window they were submitted in */
    if (ch->prod != ch->consumed)
        return AXDZ_E_PENDING;
    ch->window = hi;
    return AXDZ_OK;
}

int axdz_lite_configure_dma(axdz_lite_chan_t *ch, void *ring, uint64_t base, uint32_t cfg)
{
    const axdz_lite_dev_t *dev = ch->dev;
    uint32_t span = axdz_lite_ring_bytes(dev);
    uint32_t st, window = ch->window;
    uint64_t lo = base & 0xFFFFFFFFu;

    if ((cfg & ~AXDZ_LITE_CFG_DROP_NORES_MASK) != 0u
        || ((cfg & AXDZ_LITE_CFG_DROP_NORES_MASK) && !(dev->rx_drop && ch->index == AXDZ_LITE_CHAN_RX)))
        return AXDZ_E_INVAL;
    if (dev->ring) {
        if (ring == 0)
            return AXDZ_E_INVAL;
        /* the ring's 4 GiB window is the channel's (ADDR_HI); aligned to
         * the span, it then ends inside the window */
        if (!window_ok(dev, base >> 32) || (lo & (span - 1u)) != 0u || lo + span > ((uint64_t)1 << 32))
            return AXDZ_E_INVAL;
        window = (uint32_t)(base >> 32);
        /* the CPU's view too: ld32()/st32() are word accesses */
        if (((uintptr_t)ring & 3u) != 0u)
            return AXDZ_E_INVAL;
    } else if (ring != 0) {
        return AXDZ_E_INVAL;
    }
    if (state_of(c_status(ch)) != AXDZ_LITE_QSTATE_DISABLED)
        return AXDZ_E_STATE;

    if (dev->ring) {
        /* No dirty line of an earlier use may later be evicted over a
         * RESULT hardware has written. */
        memset(ring, 0, span);
        AXDZ_CACHE_CLEAN(ring, span);
        wr32(CREG(ch, AXDZ_LITE_CREG_RING_BASE), (uint32_t)lo);
    }
    /* RWS like RING_BASE; an accepted RESET clears it, so it is written
     * on every CONFIGURE */
    if (dev->addr_bits > 32u)
        wr32(CREG(ch, AXDZ_LITE_CREG_ADDR_HI), window);
    if (dev->rx_drop)
        wr32(CREG(ch, AXDZ_LITE_CREG_CFG), cfg);
    st = c_cmd(ch, AXDZ_LITE_QCMD_CONFIGURE);
    if (state_of(st) != AXDZ_LITE_QSTATE_CONFIGURED) {
        wr32(CREG(ch, AXDZ_LITE_CREG_IRQ_STATUS), AXDZ_LITE_IRQ_STATUS_CMD_ERR_MASK);
        return AXDZ_E_INVAL;
    }
    ch->ring = (uint8_t *)ring;
    ch->window = window;
    c_forget(ch);
    ch->live = 1u;
    return AXDZ_OK;
}

int axdz_lite_enable(axdz_lite_chan_t *ch)
{
    uint32_t st = state_of(c_status(ch));

    if (st == AXDZ_LITE_QSTATE_FAULT)
        return AXDZ_E_FAULT;
    if (st != AXDZ_LITE_QSTATE_CONFIGURED && st != AXDZ_LITE_QSTATE_QUIESCENT)
        return AXDZ_E_STATE;
    return state_of(c_cmd(ch, AXDZ_LITE_QCMD_ENABLE)) == AXDZ_LITE_QSTATE_RUNNING ? AXDZ_OK : AXDZ_E_STATE;
}

/* Wait until (STATUS & mask) == want, checking at least once. A FAULT ends
 * a wait for a state other than FAULT. */
static int wait_status(const axdz_lite_chan_t *ch, uint32_t mask, uint32_t want, uint32_t timeout_us)
{
    for (;;) {
        uint32_t st = c_status(ch);
        if ((st & mask) == want)
            return AXDZ_OK;
        if (mask == AXDZ_LITE_STATUS_STATE_MASK && state_of(st) == AXDZ_LITE_QSTATE_FAULT)
            return AXDZ_E_FAULT;
        if (timeout_us == 0u)
            return AXDZ_E_TIMEOUT;
        AXDZ_DELAY_US(1u);
        timeout_us--;
    }
}

int axdz_lite_stop(axdz_lite_chan_t *ch, uint32_t timeout_us)
{
    uint32_t st = state_of(c_status(ch));

    if (st == AXDZ_LITE_QSTATE_FAULT)
        return AXDZ_E_FAULT;
    if (st == AXDZ_LITE_QSTATE_RUNNING)
        (void)c_cmd(ch, AXDZ_LITE_QCMD_STOP);
    else if (st == AXDZ_LITE_QSTATE_QUIESCENT)
        return AXDZ_OK;   /* a retry after the channel got there */
    else if (st != AXDZ_LITE_QSTATE_STOPPING)
        return AXDZ_E_STATE;
    return wait_status(ch, AXDZ_LITE_STATUS_STATE_MASK, AXDZ_LITE_QSTATE_QUIESCENT, timeout_us);
}

int axdz_lite_reset(axdz_lite_chan_t *ch, uint32_t timeout_us)
{
    uint32_t quiet = AXDZ_LITE_STATUS_MEM_QUIET_MASK;
    uint32_t st = state_of(c_status(ch));
    int rc;

    switch (st) {
    case AXDZ_LITE_QSTATE_DISABLED:
        ch->live = 0u;
        return AXDZ_OK;
    case AXDZ_LITE_QSTATE_CONFIGURED:
    case AXDZ_LITE_QSTATE_QUIESCENT:
        break;
    case AXDZ_LITE_QSTATE_FAULT:
        /* outstanding AXI work retires first; TX also finishes the packet
         * already offered on the stream */
        if (ch->index == AXDZ_LITE_CHAN_TX)
            quiet |= AXDZ_LITE_STATUS_STREAM_QUIET_MASK;
        rc = wait_status(ch, quiet, quiet, timeout_us);
        if (rc != AXDZ_OK)
            return rc;
        break;
    default:
        return AXDZ_E_STATE;
    }
    /* RESET clears DONE: a completion published before it (one that
     * landed during the quiet wait above included) is consumed first */
    if ((rd32(CREG(ch, AXDZ_LITE_CREG_DONE)) & AXDZ_LITE_DONE_SEQ_MASK) != ch->consumed)
        return AXDZ_E_PENDING;
    if (state_of(c_cmd(ch, AXDZ_LITE_QCMD_RESET)) != AXDZ_LITE_QSTATE_DISABLED) {
        wr32(CREG(ch, AXDZ_LITE_CREG_IRQ_STATUS), AXDZ_LITE_IRQ_STATUS_CMD_ERR_MASK);
        return AXDZ_E_STATE;
    }
    /* Entries from consumed to prod are back with software, without
     * results: axdz_lite_reclaim() returns them before the next configure
     * (posted still tells which ones hardware had). The ring, window and
     * sequences stay for it, but the channel takes nothing more: DONE is 0
     * now, which poll() must not read as a completion (it would be one
     * whenever consumed is 0xFFFF), and a submission would land in the old
     * ring. */
    ch->done_seen = ch->consumed;
    ch->live = 0u;
    return AXDZ_OK;
}

int axdz_lite_adopt(axdz_lite_chan_t *ch, uint32_t timeout_us)
{
    uint32_t k, st = state_of(c_status(ch));
    int rc = AXDZ_OK;

    if (st == AXDZ_LITE_QSTATE_RUNNING || st == AXDZ_LITE_QSTATE_STOPPING) {
        ch->posted = ch->prod = ch->consumed;    /* stop() reads nothing else */
        rc = axdz_lite_stop(ch, timeout_us);
        if (rc != AXDZ_OK && rc != AXDZ_E_FAULT)
            return rc;
    }
    /* The earlier owner's completions are nobody's now: take DONE as
     * consumed, with nothing outstanding, and reset. A completion landing
     * in between makes reset() answer PENDING; read DONE again. */
    for (k = 0; k < 4u; k++) {
        ch->consumed = ch->done_seen = ch->posted = ch->prod =
            rd32(CREG(ch, AXDZ_LITE_CREG_DONE)) & AXDZ_LITE_DONE_SEQ_MASK;
        rc = axdz_lite_reset(ch, timeout_us);
        if (rc != AXDZ_E_PENDING)
            break;
    }
    if (rc == AXDZ_OK) {
        ch->ring = 0;
        c_forget(ch);
        ch->live = 0u;
    }
    return rc;
}

uint32_t axdz_lite_state(const axdz_lite_chan_t *ch)
{
    return state_of(c_status(ch));
}

int axdz_lite_reclaim(axdz_lite_chan_t *ch, axdz_lite_cpl_t *out)
{
    if (ch->consumed == ch->prod)
        return AXDZ_E_EMPTY;
    if (state_of(c_status(ch)) != AXDZ_LITE_QSTATE_DISABLED)
        return AXDZ_E_STATE;
    memset(out, 0, sizeof(*out));
    out->seq = ch->consumed;
    /* [consumed, posted) went to hardware, [posted, prod) never did */
    out->posted = axdz_lite_seq_diff(ch->posted, ch->consumed) != 0u
                  && axdz_lite_seq_diff(ch->posted, ch->consumed) <= axdz_lite_seq_diff(ch->prod, ch->consumed);
    if (ch->dev->ring) {
        /* software's own words of the slot: never written by hardware */
        const uint8_t *s = slot_of(ch, ch->consumed);
        out->addr = dev_addr(ch, ld32(s + AXDZ_LITE_DESC_OFF_BUFFER_ADDR));
        out->cookie = ld32(s + AXDZ_LITE_DESC_OFF_SW_COOKIE);
    } else {
        out->addr = dev_addr(ch, ch->d_addr);
        out->cookie = ch->d_cookie;
    }
    ch->consumed = (ch->consumed + 1u) & SEQ_MASK;
    ch->done_seen = ch->consumed;
    return AXDZ_OK;
}

void axdz_lite_error(const axdz_lite_chan_t *ch, axdz_lite_error_t *out)
{
    uint32_t info = rd32(CREG(ch, AXDZ_LITE_CREG_ERROR_INFO));

    out->valid = field(info, AXDZ_LITE_ERROR_INFO_VALID_MASK, AXDZ_LITE_ERROR_INFO_VALID_LSB);
    out->seq_valid = field(info, AXDZ_LITE_ERROR_INFO_SEQ_VALID_MASK, AXDZ_LITE_ERROR_INFO_SEQ_VALID_LSB);
    out->resp = field(info, AXDZ_LITE_ERROR_INFO_RESP_MASK, AXDZ_LITE_ERROR_INFO_RESP_LSB);
    out->cls = field(info, AXDZ_LITE_ERROR_INFO_CLASS_MASK, AXDZ_LITE_ERROR_INFO_CLASS_LSB);
    out->seq = rd32(CREG(ch, AXDZ_LITE_CREG_ERROR_SEQ)) & AXDZ_LITE_ERROR_SEQ_SEQ_MASK;
}

/* --- data path ---------------------------------------------------------- */

uint32_t axdz_lite_space(const axdz_lite_chan_t *ch)
{
    uint32_t cap = ch->dev->ring ? 1u << ch->dev->ring_log2 : 1u;
    /* a slot is reusable once its completion is consumed (section 8) */
    return cap - axdz_lite_seq_diff(ch->prod, ch->consumed);
}

/* The checks the core makes before admitting an entry (sections 11, 12):
 * an entry failing them would fault the channel. */
static int entry_ok(const axdz_lite_chan_t *ch, uint64_t addr, uint32_t len)
{
    const axdz_lite_dev_t *dev = ch->dev;

    uint64_t lo = addr & 0xFFFFFFFFu;

    /* inside the channel's 4 GiB window (ADDR_HI; 0 without it), which
     * the buffer, rounded up to whole words, must not leave (BOUNDS) */
    if ((addr >> 32) != ch->window || (lo & 3u) != 0u
        || lo + (((uint64_t)len + 3u) & ~(uint64_t)3u) > ((uint64_t)1 << 32))
        return 0;
    if (ch->index == AXDZ_LITE_CHAN_TX)
        return len >= 1u && len <= dev->max_len;
    return len >= 4u && (len & 3u) == 0u && len <= dev->rx_cap_max;
}

int axdz_lite_check(const axdz_lite_chan_t *ch, uint64_t addr, uint32_t len)
{
    return entry_ok(ch, addr, len) ? AXDZ_OK : AXDZ_E_INVAL;
}

int axdz_lite_submit(axdz_lite_chan_t *ch, void *buf, uint32_t len, uint32_t flags, uint32_t cookie)
{
    if (buf == 0)
        return AXDZ_E_INVAL;
    return axdz_lite_submit_dma(ch, AXDZ_VIRT_TO_DMA(buf), len, flags, cookie);
}

int axdz_lite_submit_dma(axdz_lite_chan_t *ch, uint64_t addr, uint32_t len, uint32_t flags, uint32_t cookie)
{
    uint32_t control;
    uint32_t allowed = AXDZ_LITE_SUBMIT_FORCE_IRQ;

    if (ch->index == AXDZ_LITE_CHAN_TX && ch->dev->tx_user)
        allowed |= AXDZ_LITE_SUBMIT_TLAST_TUSER;
    if ((flags & ~allowed) != 0u)
        return AXDZ_E_INVAL;
    if (!entry_ok(ch, addr, len))
        return AXDZ_E_INVAL;
    /* not configured since chan_init() or the last RESET */
    if (!ch->live)
        return AXDZ_E_STATE;
    if (axdz_lite_space(ch) == 0u)
        return AXDZ_E_FULL;
    control = len | flags;

    if (ch->dev->ring) {
        uint8_t *s = slot_of(ch, ch->prod);
        st32(s + AXDZ_LITE_DESC_OFF_BUFFER_ADDR, (uint32_t)addr);
        st32(s + AXDZ_LITE_DESC_OFF_CONTROL, control);
        st32(s + AXDZ_LITE_DESC_OFF_SW_COOKIE, cookie);
        st32(s + AXDZ_LITE_DESC_OFF_RESULT, 0u);
    } else {
        uint32_t st = state_of(c_status(ch));
        /* a LEN write in another state is ignored with CMD_ERR */
        if (st == AXDZ_LITE_QSTATE_FAULT)
            return AXDZ_E_FAULT;
        if (st != AXDZ_LITE_QSTATE_CONFIGURED && st != AXDZ_LITE_QSTATE_RUNNING
            && st != AXDZ_LITE_QSTATE_QUIESCENT)
            return AXDZ_E_STATE;
        ch->d_addr = (uint32_t)addr;
        ch->d_cookie = cookie;
        /* the buffer is ready for the device before the LEN write */
        AXDZ_RELEASE_BARRIER();
        wr32(CREG(ch, AXDZ_LITE_CREG_ADDR), (uint32_t)addr);
        wr32(CREG(ch, AXDZ_LITE_CREG_LEN), control);
        ch->posted = (ch->prod + 1u) & SEQ_MASK;
    }
    ch->prod = (ch->prod + 1u) & SEQ_MASK;
    return AXDZ_OK;
}

int axdz_lite_doorbell(axdz_lite_chan_t *ch)
{
    uint32_t seq, st;

    if (!ch->dev->ring || ch->posted == ch->prod)
        return AXDZ_OK;
    if (!ch->live)
        return AXDZ_E_STATE;
    /* a PROD write in another state is ignored with CMD_ERR: the entries
     * stay unposted for a later doorbell */
    st = state_of(c_status(ch));
    if (st == AXDZ_LITE_QSTATE_FAULT)
        return AXDZ_E_FAULT;
    if (st != AXDZ_LITE_QSTATE_CONFIGURED && st != AXDZ_LITE_QSTATE_RUNNING && st != AXDZ_LITE_QSTATE_QUIESCENT)
        return AXDZ_E_STATE;
    for (seq = ch->posted; seq != ch->prod; seq = (seq + 1u) & SEQ_MASK)
        AXDZ_CACHE_CLEAN(slot_of(ch, seq), 1u << ch->dev->stride_log2);
    AXDZ_RELEASE_BARRIER();
    wr32(CREG(ch, AXDZ_LITE_CREG_PROD), ch->prod);
    ch->posted = ch->prod;
    return AXDZ_OK;
}

int axdz_lite_poll(axdz_lite_chan_t *ch, axdz_lite_cpl_t *out)
{
    const axdz_lite_dev_t *dev = ch->dev;

    /* after a RESET, until the next configure: nothing completes */
    if (!ch->live)
        return AXDZ_E_EMPTY;
    if (ch->done_seen == ch->consumed) {
        uint32_t done = rd32(CREG(ch, AXDZ_LITE_CREG_DONE)) & AXDZ_LITE_DONE_SEQ_MASK;
        if (done == ch->consumed)
            return AXDZ_E_EMPTY;
        if (axdz_lite_seq_diff(done, ch->consumed) > axdz_lite_seq_diff(ch->posted, ch->consumed))
            return AXDZ_E_FAULT;   /* not a DONE this channel can reach */
        /* section 10, completing: DONE, acquire, then the results */
        AXDZ_ACQUIRE_BARRIER();
        ch->done_seen = done;
    }
    memset(out, 0, sizeof(*out));
    out->seq = ch->consumed;
    if (dev->ring) {
        const uint8_t *s = slot_of(ch, ch->consumed);
        uint32_t res;
        AXDZ_CACHE_INVALIDATE(s, 1u << dev->stride_log2);
        res = ld32(s + AXDZ_LITE_DESC_OFF_RESULT);
        out->addr = dev_addr(ch, ld32(s + AXDZ_LITE_DESC_OFF_BUFFER_ADDR));
        out->cookie = ld32(s + AXDZ_LITE_DESC_OFF_SW_COOKIE);
        out->bytes = field(res, AXDZ_LITE_DESC_RESULT_BYTES_MASK, AXDZ_LITE_DESC_RESULT_BYTES_LSB);
        out->cls = field(res, AXDZ_LITE_DESC_RESULT_CLASS_MASK, AXDZ_LITE_DESC_RESULT_CLASS_LSB);
        out->flags = res & (AXDZ_LITE_DESC_RESULT_BAD_MASK | AXDZ_LITE_DESC_RESULT_TRUNCATED_MASK
                            | AXDZ_LITE_DESC_RESULT_ABORTED_MASK);
    } else {
        /* the result registers hold the transfer until the next LEN */
        uint32_t st = c_status(ch);
        out->addr = dev_addr(ch, ch->d_addr);
        out->cookie = ch->d_cookie;
        out->bytes = rd32(CREG(ch, AXDZ_LITE_CREG_RESULT_BYTES)) & AXDZ_LITE_RESULT_BYTES_BYTES_MASK;
        out->cls = field(st, AXDZ_LITE_STATUS_RESULT_CLASS_MASK, AXDZ_LITE_STATUS_RESULT_CLASS_LSB);
        if (st & AXDZ_LITE_STATUS_BAD_MASK)
            out->flags |= AXDZ_LITE_DESC_RESULT_BAD_MASK;
        if (st & AXDZ_LITE_STATUS_TRUNCATED_MASK)
            out->flags |= AXDZ_LITE_DESC_RESULT_TRUNCATED_MASK;
        if (st & AXDZ_LITE_STATUS_ABORTED_MASK)
            out->flags |= AXDZ_LITE_DESC_RESULT_ABORTED_MASK;
    }
    ch->consumed = (ch->consumed + 1u) & SEQ_MASK;
    return AXDZ_OK;
}

/* --- interrupts --------------------------------------------------------- */

void axdz_lite_irq_mask(axdz_lite_chan_t *ch, uint32_t mask)
{
    wr32(CREG(ch, AXDZ_LITE_CREG_IRQ_MASK), mask);
}

uint32_t axdz_lite_irq_ack(axdz_lite_chan_t *ch)
{
    uint32_t causes = rd32(CREG(ch, AXDZ_LITE_CREG_IRQ_STATUS));
    if (causes != 0u)
        wr32(CREG(ch, AXDZ_LITE_CREG_IRQ_STATUS), causes);
    return causes;
}

void axdz_lite_irq_arm(axdz_lite_chan_t *ch)
{
    wr32(CREG(ch, AXDZ_LITE_CREG_IRQ_ARM), ch->consumed);
}

void axdz_lite_irq_coal(axdz_lite_chan_t *ch, uint32_t count, uint32_t age_us)
{
    if (count > 255u)
        count = 255u;
    if (age_us > 255u)
        age_us = 255u;
    wr32(CREG(ch, AXDZ_LITE_CREG_IRQ_COAL), (count << AXDZ_LITE_IRQ_COAL_COUNT_LSB)
                                            | (age_us << AXDZ_LITE_IRQ_COAL_AGE_US_LSB));
}
