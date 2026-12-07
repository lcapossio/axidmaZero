/*
 * axidmaZero - bare-metal driver
 * Author: Leonardo Capossio - bard0 design - hello@bard0.com
 * Copyright (c) 2026 Leonardo Capossio
 * SPDX-License-Identifier: Apache-2.0
 *
 * Packet queues (PKT_TX, PKT_RX). The same file runs in the Verilator
 * co-simulation (tests/cosim) and on the board; everything platform
 * specific goes through axidmazero_platform.h. Semantics: docs/abi.md
 * (register rules section 5, rings section 8, descriptors section 9,
 * publication order section 11, states and reclamation section 12).
 */
#include "axidmazero.h"

#include <string.h>

#define QREG(q, off) ((q)->dev->base + AXDZ_QUEUE_OFFSET((q)->index) + (off))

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

static uint32_t q_status(const axdz_queue_t *q)
{
    return rd32(QREG(q, AXDZ_QREG_Q_STATUS));
}

static uint32_t q_state_of(uint32_t status)
{
    return status & AXDZ_Q_STATUS_STATE_MASK;
}

static int aligned(const void *p)
{
    return p != 0 && (AXDZ_VIRT_TO_DMA(p) & (AXDZ_RING_ALIGN - 1u)) == 0u;
}

static void wr64(const axdz_queue_t *q, uint32_t lo_off, const void *p)
{
    uint64_t a = AXDZ_VIRT_TO_DMA(p);
    wr32(QREG(q, lo_off), (uint32_t)a);
    wr32(QREG(q, lo_off + 4u), (uint32_t)(a >> 32));
}

/* Issue a queue command; the queue CSR acts on it at once, so one read
 * of Q_STATUS afterwards shows its effect (or CMD_ERR). */
static uint32_t q_cmd(axdz_queue_t *q, uint32_t cmd)
{
    wr32(QREG(q, AXDZ_QREG_Q_CMD), cmd);
    return q_status(q);
}

/* Clean (or invalidate) SQ/CQ slots [from, to), which may wrap. */
static void ring_cache(void *ring, uint32_t log2, uint32_t esize, uint32_t from, uint32_t to, int clean)
{
    uint32_t n = axdz_seq_diff(to, from);
    while (n != 0u) {
        uint32_t slot = axdz_ring_slot(from, log2);
        uint32_t run = (1u << log2) - slot;
        uint8_t *p = (uint8_t *)ring + (uintptr_t)slot * esize;
        if (run > n)
            run = n;
        if (clean)
            AXDZ_CACHE_CLEAN(p, run * esize);
        else
            AXDZ_CACHE_INVALIDATE(p, run * esize);
        from += run;
        n -= run;
    }
}

/* --- device ------------------------------------------------------------- */

int axdz_probe(axdz_dev_t *dev, uintptr_t base)
{
    uint32_t v, ring;

    memset(dev, 0, sizeof(*dev));
    dev->base = base;
    if (rd32(base + AXDZ_REG_ID) != AXDZ_ID)
        return AXDZ_E_ID;
    v = rd32(base + AXDZ_REG_VERSION);
    /* 0.x: only the exact major/minor this driver was built for */
    if ((v & (AXDZ_VERSION_ABI_MAJOR_MASK | AXDZ_VERSION_ABI_MINOR_MASK))
        != ((AXDZ_ABI_MAJOR << AXDZ_VERSION_ABI_MAJOR_LSB) | (AXDZ_ABI_MINOR << AXDZ_VERSION_ABI_MINOR_LSB)))
        return AXDZ_E_ABI;
    dev->version = v;
    dev->caps0 = rd32(base + AXDZ_REG_CAPS0);
    dev->num_queues = field(rd32(base + AXDZ_REG_QUEUE_INFO), AXDZ_QUEUE_INFO_NUM_QUEUES_MASK,
                            AXDZ_QUEUE_INFO_NUM_QUEUES_LSB);
    dev->max_len = rd32(base + AXDZ_REG_MAX_LEN);
    ring = rd32(base + AXDZ_REG_RING_INFO);
    dev->ring_log2_max = field(ring, AXDZ_RING_INFO_LOG2_MAX_MASK, AXDZ_RING_INFO_LOG2_MAX_LSB);
    if (dev->num_queues == 0u || dev->num_queues > AXDZ_MAX_QUEUES
        || field(ring, AXDZ_RING_INFO_LOG2_MIN_MASK, AXDZ_RING_INFO_LOG2_MIN_LSB) != AXDZ_RING_LOG2_MIN)
        return AXDZ_E_INVAL;
    return AXDZ_OK;
}

/* --- queue lifecycle ---------------------------------------------------- */

int axdz_queue_init(axdz_queue_t *q, axdz_dev_t *dev, uint32_t index)
{
    uint32_t info;

    memset(q, 0, sizeof(*q));
    if (index >= dev->num_queues)
        return AXDZ_E_INVAL;
    q->dev = dev;
    q->index = index;
    info = rd32(QREG(q, AXDZ_QREG_Q_INFO));
    q->type = field(info, AXDZ_Q_INFO_TYPE_MASK, AXDZ_Q_INFO_TYPE_LSB);
    q->log2_max = field(info, AXDZ_Q_INFO_LOG2_MAX_MASK, AXDZ_Q_INFO_LOG2_MAX_LSB);
    if (q->type != AXDZ_QTYPE_PKT_TX && q->type != AXDZ_QTYPE_PKT_RX)
        return AXDZ_E_INVAL;
    return AXDZ_OK;
}

/* Forget every sequence: hardware zeroes its own on entering DISABLED. */
static void q_forget(axdz_queue_t *q)
{
    q->sq_producer = q->sq_posted = q->sq_released = 0u;
    q->cq_consumer = q->cq_released = q->cq_seen = 0u;
}

int axdz_queue_configure(axdz_queue_t *q, const axdz_queue_cfg_t *cfg)
{
    uint32_t st;

    if (cfg->sq_log2 < AXDZ_RING_LOG2_MIN || cfg->sq_log2 > q->log2_max
        || cfg->cq_log2 < AXDZ_RING_LOG2_MIN || cfg->cq_log2 > q->log2_max
        || !aligned(cfg->sq) || !aligned(cfg->cq) || !aligned(cfg->status))
        return AXDZ_E_INVAL;
    /* a facility the core lacks: refused before anything is touched */
    if ((cfg->epoch != 0u && !axdz_has_cap(q->dev, AXDZ_CAP_EPOCH_ECHO))
        || (cfg->max_packet != 0u && cfg->max_packet != q->dev->max_len
            && !axdz_has_cap(q->dev, AXDZ_CAP_MAX_PACKET_RW)))
        return AXDZ_E_UNSUPPORTED;
    if (q_state_of(q_status(q)) != AXDZ_QSTATE_DISABLED)
        return AXDZ_E_STATE;

    /* The status record starts at 0 in the device's view: hardware only
     * writes it on the first publication. The CQ is zeroed and cleaned
     * too, so no dirty line of an earlier use can later be evicted over
     * an entry hardware has written. */
    memset(cfg->status, 0, AXDZ_STATUS_RECORD_BYTES);
    AXDZ_CACHE_CLEAN(cfg->status, AXDZ_STATUS_RECORD_BYTES);
    memset(cfg->cq, 0, (size_t)AXDZ_PKT_CQ_SIZE << cfg->cq_log2);
    AXDZ_CACHE_CLEAN(cfg->cq, (size_t)AXDZ_PKT_CQ_SIZE << cfg->cq_log2);

    wr64(q, AXDZ_QREG_SQ_BASE_LO, cfg->sq);
    wr64(q, AXDZ_QREG_CQ_BASE_LO, cfg->cq);
    wr64(q, AXDZ_QREG_STATUS_ADDR_LO, cfg->status);
    wr32(QREG(q, AXDZ_QREG_RING_SIZE), (cfg->sq_log2 << AXDZ_RING_SIZE_SQ_LOG2_LSB)
                                       | (cfg->cq_log2 << AXDZ_RING_SIZE_CQ_LOG2_LSB));
    if (axdz_has_cap(q->dev, AXDZ_CAP_EPOCH_ECHO))
        wr32(QREG(q, AXDZ_QREG_EPOCH), cfg->epoch);
    if (axdz_has_cap(q->dev, AXDZ_CAP_MAX_PACKET_RW))
        wr32(QREG(q, AXDZ_QREG_MAX_PACKET), cfg->max_packet);
    wr32(QREG(q, AXDZ_QREG_Q_CFG), cfg->q_cfg);

    st = q_cmd(q, AXDZ_QCMD_CONFIGURE);
    if (q_state_of(st) != AXDZ_QSTATE_CONFIGURED) {
        wr32(QREG(q, AXDZ_QREG_IRQ_STATUS), AXDZ_IRQ_STATUS_CMD_ERR_MASK);
        return AXDZ_E_INVAL;
    }
    q->sq = cfg->sq;
    q->cq = cfg->cq;
    q->status = (volatile axdz_status_record_t *)cfg->status;
    q->sq_log2 = cfg->sq_log2;
    q->cq_log2 = cfg->cq_log2;
    q->epoch = cfg->epoch;
    q_forget(q);
    return AXDZ_OK;
}

int axdz_queue_enable(axdz_queue_t *q)
{
    uint32_t st = q_status(q);

    if (q_state_of(st) == AXDZ_QSTATE_FAULT)
        return AXDZ_E_FAULT;
    if (q_state_of(st) != AXDZ_QSTATE_CONFIGURED && q_state_of(st) != AXDZ_QSTATE_QUIESCENT)
        return AXDZ_E_STATE;
    return q_state_of(q_cmd(q, AXDZ_QCMD_ENABLE)) == AXDZ_QSTATE_RUNNING ? AXDZ_OK : AXDZ_E_STATE;
}

/* Wait until (Q_STATUS & mask) == want, checking at least once. */
static int wait_status(axdz_queue_t *q, uint32_t mask, uint32_t want, uint32_t timeout_us, uint32_t *st)
{
    for (;;) {
        *st = q_status(q);
        if ((*st & mask) == want)
            return AXDZ_OK;
        if (q_state_of(*st) == AXDZ_QSTATE_FAULT && want != AXDZ_QSTATE_FAULT && mask == AXDZ_Q_STATUS_STATE_MASK)
            return AXDZ_E_FAULT;
        if (timeout_us == 0u)
            return AXDZ_E_TIMEOUT;
        AXDZ_DELAY_US(1u);
        timeout_us--;
    }
}

int axdz_queue_stop(axdz_queue_t *q, uint32_t timeout_us)
{
    uint32_t st = q_status(q);

    if (q_state_of(st) == AXDZ_QSTATE_FAULT)
        return AXDZ_E_FAULT;
    if (q_state_of(st) == AXDZ_QSTATE_RUNNING)
        (void)q_cmd(q, AXDZ_QCMD_STOP);
    else if (q_state_of(st) == AXDZ_QSTATE_QUIESCENT)
        return AXDZ_OK;   /* a retry after the queue got there */
    else if (q_state_of(st) != AXDZ_QSTATE_STOPPING)
        return AXDZ_E_STATE;
    /* STOPPING needs CQ space for the entries it retires: the caller keeps
     * polling and releasing if this times out, then calls again, a bounded
     * number of times; a stalled sink needs axdz_global_reset(). */
    return wait_status(q, AXDZ_Q_STATUS_STATE_MASK, AXDZ_QSTATE_QUIESCENT, timeout_us, &st);
}

int axdz_queue_reset(axdz_queue_t *q, uint32_t timeout_us)
{
    uint32_t st = q_status(q);
    int rc;

    switch (q_state_of(st)) {
    case AXDZ_QSTATE_DISABLED:
        q_forget(q);
        return AXDZ_OK;
    case AXDZ_QSTATE_CONFIGURED:
    case AXDZ_QSTATE_QUIESCENT:
        break;
    case AXDZ_QSTATE_FAULT:
        /* RESET is accepted only once the owed publication is done, which
         * needs CQ space: the caller polls and releases before this. */
        rc = wait_status(q, AXDZ_Q_STATUS_MEM_QUIESCENT_MASK, AXDZ_Q_STATUS_MEM_QUIESCENT_MASK, timeout_us, &st);
        if (rc != AXDZ_OK)
            return rc;
        break;
    default:
        return AXDZ_E_STATE;
    }
    st = q_cmd(q, AXDZ_QCMD_RESET);
    if (q_state_of(st) != AXDZ_QSTATE_DISABLED) {
        wr32(QREG(q, AXDZ_QREG_IRQ_STATUS), AXDZ_IRQ_STATUS_CMD_ERR_MASK);
        return AXDZ_E_STATE;
    }
    /* Rule (b): every entry without a consumed completion is back with
     * software, uncompleted. The caller's own records account for them. */
    q_forget(q);
    return AXDZ_OK;
}

uint32_t axdz_queue_state(const axdz_queue_t *q)
{
    return q_state_of(q_status(q));
}

/* --- packet data path --------------------------------------------------- */

int axdz_pkt_submit(axdz_queue_t *q, const axdz_pkt_sq_t *entry)
{
    axdz_pkt_sq_t *slot;

    if (q->sq == 0)
        return AXDZ_E_STATE;
    if (axdz_sq_space(q) == 0u)
        return AXDZ_E_FULL;
    slot = (axdz_pkt_sq_t *)q->sq + axdz_ring_slot(q->sq_producer, q->sq_log2);
    *slot = *entry;
    q->sq_producer++;
    return AXDZ_OK;
}

void axdz_doorbell(axdz_queue_t *q)
{
    if (q->sq_posted == q->sq_producer)
        return;
    ring_cache(q->sq, q->sq_log2, AXDZ_PKT_SQ_SIZE, q->sq_posted, q->sq_producer, 1);
    AXDZ_RELEASE_BARRIER();
    wr32(QREG(q, AXDZ_QREG_SQ_PRODUCER), q->sq_producer);
    q->sq_posted = q->sq_producer;
}

int axdz_pkt_poll(axdz_queue_t *q, axdz_pkt_cq_t *out)
{
    const axdz_pkt_cq_t *e;

    if (q->cq == 0)
        return AXDZ_E_STATE;
    if (q->cq_seen == q->cq_consumer) {
        /* Section 11, completing: status record, acquire, CQ entries. */
        uint32_t prod;
        AXDZ_CACHE_INVALIDATE((void *)q->status, AXDZ_STATUS_RECORD_BYTES);
        prod = q->status->cq_producer;
        AXDZ_ACQUIRE_BARRIER();
        if (prod == q->cq_consumer)
            return AXDZ_E_EMPTY;
        uint32_t ready = axdz_seq_diff(prod, q->cq_consumer);
        if (ready > (1u << q->cq_log2) || ready > axdz_seq_diff(q->sq_posted, q->sq_released))
            return AXDZ_E_FAULT;   /* not a producer this queue can publish */
        ring_cache(q->cq, q->cq_log2, AXDZ_PKT_CQ_SIZE, q->cq_seen, prod, 0);
        q->cq_seen = prod;
    }
    e = (const axdz_pkt_cq_t *)q->cq + axdz_ring_slot(q->cq_consumer, q->cq_log2);
    if (q->sq_released == q->sq_posted || e->cq_seq != q->cq_consumer ||
        e->sq_seq != q->sq_released || e->epoch != q->epoch)
        return AXDZ_E_FAULT;
    *out = *e;
    q->cq_consumer++;
    /* One CQ entry per SQ entry, in SQ order: its slot is free again. */
    q->sq_released++;
    return AXDZ_OK;
}

void axdz_cq_release(axdz_queue_t *q, uint32_t n)
{
    if (n == 0u || axdz_seq_diff(q->cq_consumer, q->cq_released) < n)
        return;   /* never return a credit for an entry not yet read */
    q->cq_released += n;
    /* The reads of the released entries complete before hardware may
     * reuse their slots. */
    AXDZ_RELEASE_BARRIER();
    wr32(QREG(q, AXDZ_QREG_CQ_CONSUMER), q->cq_released);
}

void axdz_irq_arm(axdz_queue_t *q)
{
    wr32(QREG(q, AXDZ_QREG_IRQ_ARM), q->cq_consumer);
}

void axdz_queue_irq_mask(axdz_queue_t *q, uint32_t mask)
{
    wr32(QREG(q, AXDZ_QREG_IRQ_MASK), mask);
}

uint32_t axdz_queue_irq_ack(axdz_queue_t *q)
{
    uint32_t causes = rd32(QREG(q, AXDZ_QREG_IRQ_STATUS));
    if (causes != 0u)
        wr32(QREG(q, AXDZ_QREG_IRQ_STATUS), causes);
    return causes;
}

/* --- device-wide -------------------------------------------------------- */

int axdz_has_cap(const axdz_dev_t *dev, uint32_t caps)
{
    return (dev->caps0 & caps) == caps;
}

void axdz_irq_global(axdz_dev_t *dev, int enable)
{
    dev->irq_en = enable ? AXDZ_GLOBAL_CTRL_IRQ_EN_MASK : 0u;
    wr32(dev->base + AXDZ_REG_GLOBAL_CTRL, dev->irq_en);
}

uint32_t axdz_irq_pending(const axdz_dev_t *dev)
{
    return rd32(dev->base + AXDZ_REG_IRQ_PENDING);
}

int axdz_irq_route(const axdz_dev_t *dev, uint32_t queue, uint32_t vector)
{
    uintptr_t addr;
    uint32_t count, shift, routes;

    if (dev == NULL || queue >= dev->num_queues)
        return AXDZ_E_INVAL;
    if (!axdz_has_cap(dev, AXDZ_CAP_IRQ_ROUTING))
        return AXDZ_E_UNSUPPORTED;
    count = field(rd32(dev->base + AXDZ_REG_QUEUE_INFO), AXDZ_QUEUE_INFO_NUM_VECTORS_MASK,
                  AXDZ_QUEUE_INFO_NUM_VECTORS_LSB);
    if (vector >= count || vector >= 16u)
        return AXDZ_E_INVAL;
    addr = dev->base + (queue < 8u ? AXDZ_REG_IRQ_ROUTE0 : AXDZ_REG_IRQ_ROUTE1);
    shift = 4u * (queue % 8u);
    routes = rd32(addr);
    wr32(addr, (routes & ~(0xfu << shift)) | (vector << shift));
    return AXDZ_OK;
}

int axdz_global_reset(axdz_dev_t *dev, uint32_t timeout_us)
{
    wr32(dev->base + AXDZ_REG_GLOBAL_CTRL, dev->irq_en | AXDZ_GLOBAL_CTRL_RESET_MASK);
    for (;;) {
        if (!(rd32(dev->base + AXDZ_REG_GLOBAL_STATUS) & AXDZ_GLOBAL_STATUS_RESET_BUSY_MASK))
            return AXDZ_OK;
        if (timeout_us == 0u)
            return AXDZ_E_TIMEOUT;
        AXDZ_DELAY_US(1u);
        timeout_us--;
    }
}
