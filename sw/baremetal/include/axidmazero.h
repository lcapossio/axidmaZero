/*
 * axidmaZero - bare-metal driver API
 * Author: Leonardo Capossio - bard0 design - hello@bard0.com
 * Copyright (c) 2026 Leonardo Capossio
 * SPDX-License-Identifier: Apache-2.0
 *
 * Packet queues (PKT_TX, PKT_RX). The implementation (src/axidmazero.c)
 * runs unchanged in the Verilator co-simulation (tests/cosim) and on the
 * board. Semantics: docs/abi.md.
 *
 * Not thread-safe: each queue has exactly one owner.
 */
#ifndef AXIDMAZERO_H
#define AXIDMAZERO_H

#include <stdint.h>

#include "axidmazero_abi.h"
#include "axidmazero_err.h"
#include "axidmazero_platform.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct axdz_dev {
    uintptr_t base;          /* CSR window */
    uint32_t  version;
    uint32_t  caps0;
    uint32_t  num_queues;
    uint32_t  max_len;
    uint32_t  ring_log2_max;
    uint32_t  irq_en;        /* GLOBAL_CTRL.IRQ_EN as last written */
} axdz_dev_t;

typedef struct axdz_queue_cfg {
    void     *sq;            /* 2^sq_log2 entries, AXDZ_RING_ALIGN aligned */
    void     *cq;            /* 2^cq_log2 entries, AXDZ_RING_ALIGN aligned */
    void     *status;        /* AXDZ_STATUS_RECORD_BYTES, AXDZ_RING_ALIGN aligned */
    uint32_t  sq_log2;
    uint32_t  cq_log2;
    uint32_t  epoch;         /* 0 without CAPS0.EPOCH_ECHO */
    uint32_t  max_packet;    /* 0 = MAX_LEN; MAX_LEN or 0 without CAPS0.MAX_PACKET_RW */
    uint32_t  q_cfg;         /* Q_CFG value */
} axdz_queue_cfg_t;

typedef struct axdz_queue {
    axdz_dev_t *dev;
    uint32_t    index;
    uint32_t    type;        /* AXDZ_QTYPE_* */
    uint32_t    log2_max;    /* Q_INFO.LOG2_MAX */
    void       *sq;
    void       *cq;
    volatile axdz_status_record_t *status;
    uint32_t    sq_log2;
    uint32_t    cq_log2;
    uint32_t    sq_producer; /* next SQ sequence to fill */
    uint32_t    sq_posted;   /* SQ_PRODUCER as last written (doorbell) */
    uint32_t    sq_released; /* oldest SQ sequence whose completion is not consumed */
    uint32_t    cq_consumer; /* next CQ sequence to read */
    uint32_t    cq_released; /* CQ_CONSUMER as last written (credits returned) */
    uint32_t    cq_seen;     /* CQ producer as last read from the status record */
    uint32_t    epoch;
} axdz_queue_t;

/* --- device ------------------------------------------------------------- */
int  axdz_probe(axdz_dev_t *dev, uintptr_t base);
/* Non-zero if CAPS0 has every bit of caps (AXDZ_CAP_*). */
int  axdz_has_cap(const axdz_dev_t *dev, uint32_t caps);
/* GLOBAL_CTRL.IRQ_EN: the interrupt line for every queue's enabled causes. */
void axdz_irq_global(axdz_dev_t *dev, int enable);
/* IRQ_PENDING: one bit per queue with an enabled cause pending. */
uint32_t axdz_irq_pending(const axdz_dev_t *dev);
/* Route one queue to a level vector. Serialize calls on the same device. */
int  axdz_irq_route(const axdz_dev_t *dev, uint32_t queue, uint32_t vector);
/* GLOBAL_CTRL.RESET, then wait for RESET_BUSY to clear: every queue is
 * DISABLED and every entry without a consumed completion is back with
 * software (abi.md section 12, rule (b)). The caller re-inits its queues. */
int  axdz_global_reset(axdz_dev_t *dev, uint32_t timeout_us);

/* --- queue lifecycle ---------------------------------------------------- */
int  axdz_queue_init(axdz_queue_t *q, axdz_dev_t *dev, uint32_t index);
/* DISABLED -> CONFIGURED. Zeroes the status record (CPU view, then clean). */
int  axdz_queue_configure(axdz_queue_t *q, const axdz_queue_cfg_t *cfg);
int  axdz_queue_enable(axdz_queue_t *q);
/* STOP, then wait for QUIESCENT. STOPPING retires entries into the CQ, so
 * on AXDZ_E_TIMEOUT the caller polls and releases, then calls again. A
 * TX queue whose sink stopped taking data never gets there (with
 * CAPS0.WATCHDOG it faults instead): after a bounded number of retries
 * the caller recovers with axdz_global_reset() and initialises its queues
 * again (abi.md section 12). */
int  axdz_queue_stop(axdz_queue_t *q, uint32_t timeout_us);
/* RESET from CONFIGURED, QUIESCENT or FAULT (FAULT waits for
 * MEM_QUIESCENT, which needs CQ space: poll and release first). Entries
 * without a consumed completion are back with software, uncompleted. */
int  axdz_queue_reset(axdz_queue_t *q, uint32_t timeout_us);
uint32_t axdz_queue_state(const axdz_queue_t *q);

/* --- packet data path --------------------------------------------------- */
/* Copy one entry into the SQ (no doorbell). */
int  axdz_pkt_submit(axdz_queue_t *q, const axdz_pkt_sq_t *entry);
/* Cache clean of new SQ entries, release barrier, SQ_PRODUCER write. */
void axdz_doorbell(axdz_queue_t *q);
/* Read the next published CQ entry into *out (status record, acquire, CQ). */
int  axdz_pkt_poll(axdz_queue_t *q, axdz_pkt_cq_t *out);
/* Return n consumed CQ entries to hardware (CQ_CONSUMER write). */
void axdz_cq_release(axdz_queue_t *q, uint32_t n);
/* Arm the completion interrupt with the current CQ consumer. */
void axdz_irq_arm(axdz_queue_t *q);
/* IRQ_MASK: the queue's interrupt causes (AXDZ_IRQ_STATUS_*_MASK). */
void axdz_queue_irq_mask(axdz_queue_t *q, uint32_t mask);
/* Read IRQ_STATUS and clear the causes found; returns them. */
uint32_t axdz_queue_irq_ack(axdz_queue_t *q);

/* --- ring arithmetic (docs/abi.md section 8) --------------------------- */
static inline uint32_t axdz_seq_diff(uint32_t a, uint32_t b)
{
    return a - b;   /* modulo 2^32 */
}

static inline uint32_t axdz_ring_slot(uint32_t seq, uint32_t log2_entries)
{
    return seq & ((1u << log2_entries) - 1u);
}

/* Free SQ slots: whole ring usable, a slot is reusable once its completion is consumed. */
static inline uint32_t axdz_sq_space(const axdz_queue_t *q)
{
    return (1u << q->sq_log2) - axdz_seq_diff(q->sq_producer, q->sq_released);
}

#ifdef __cplusplus
}
#endif

#endif /* AXIDMAZERO_H */
