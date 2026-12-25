/*
 * axidmaZero - bare-metal driver API, lite personality
 * Author: Leonardo Capossio - bard0 design - hello@bard0.com
 * Copyright (c) 2026 Leonardo Capossio
 * SPDX-License-Identifier: GPL-2.0-only OR Apache-2.0
 *
 * The lite core (docs/abi_lite.md): one TX and one RX channel, either
 * descriptor rings (ring tier) or one register-submitted transfer per
 * channel (direct tier). One API covers both tiers: the direct tier is a
 * ring of one entry. The implementation (src/axidmazero_lite.c) runs
 * unchanged in the Verilator co-simulation (tests/cosim) and on the board.
 * The full driver (axidmazero.h) refuses a lite core, and this one a full
 * core; axdz_lite_detect() tells them apart.
 *
 * Buffer cache maintenance is the caller's, as in the full driver: clean a
 * TX buffer (LEN rounded up to 4 bytes) and clean or invalidate an RX
 * buffer before submitting it, and invalidate an RX buffer after its
 * completion before reading it (docs/abi_lite.md section 10); a reclaimed
 * RX buffer may have been written anywhere up to its capacity. On a
 * non-coherent system an RX buffer owns its cache lines: no other data
 * may share a line with it. Completions carry the cookie and device
 * address given at submission; the caller maps them back to its buffers.
 * The driver maintains the ring.
 *
 * Not thread-safe: each channel has exactly one owner.
 */
#ifndef AXIDMAZERO_LITE_H
#define AXIDMAZERO_LITE_H

#ifdef __KERNEL__
#include <linux/types.h>
#else
#include <stdint.h>
#endif

#include "axidmazero_lite_abi.h"
#include "axidmazero_err.h"
#include "axidmazero_platform.h"

#ifdef __cplusplus
extern "C" {
#endif

/* axdz_lite_detect() results */
#define AXDZ_PERSONALITY_FULL 0
#define AXDZ_PERSONALITY_LITE 1

/* axdz_lite_submit() flags */
#define AXDZ_LITE_SUBMIT_FORCE_IRQ AXDZ_LITE_DESC_CONTROL_FORCE_IRQ_MASK
/* TX only, needs dev->tx_user: TUSER[0] high on the packet's TLAST beat
 * (its meaning is the peer's, such as a SpaceWire EEP) */
#define AXDZ_LITE_SUBMIT_TLAST_TUSER AXDZ_LITE_DESC_CONTROL_TLAST_TUSER_MASK

typedef struct axdz_lite_dev {
    uintptr_t base;          /* CSR window */
    uint32_t  version;
    uint32_t  caps0;
    uint32_t  lite_info;     /* LITE_INFO */
    uint32_t  max_len;       /* TX packet limit */
    uint32_t  clk_hz;
    uint32_t  ring;          /* 1 ring tier, 0 direct tier */
    uint32_t  ring_log2;     /* ring tier */
    uint32_t  stride_log2;   /* ring tier: descriptor slot bytes, log2 */
    uint32_t  tx_slots;
    uint32_t  rx_drop;       /* CFG.DROP_NORES is built */
    uint32_t  tx_user;       /* TX TUSER is built: AXDZ_LITE_SUBMIT_TLAST_TUSER (ABI 0.8 or 0.9) */
    uint32_t  addr_bits;     /* AXI address width: 32, or 33..64 with per-channel ADDR_HI
                              * windows (ABI 0.9) */
    uint32_t  max_burst;     /* beats */
    uint32_t  rx_fifo_words;
    uint32_t  rx_cap_max;    /* RX capacity limit, bytes */
    uint32_t  irq_en;        /* GLOBAL_CTRL.IRQ_EN as last written */
} axdz_lite_dev_t;

typedef struct axdz_lite_chan {
    axdz_lite_dev_t *dev;
    uint32_t  index;         /* AXDZ_LITE_CHAN_TX / _RX */
    uint8_t  *ring;          /* ring tier: 2^ring_log2 slots of 2^stride_log2 bytes */
    uint32_t  prod;          /* next sequence to fill (16-bit arithmetic) */
    uint32_t  posted;        /* PROD as last written */
    uint32_t  consumed;      /* next sequence whose completion is not consumed */
    uint32_t  done_seen;     /* DONE as last read */
    uint32_t  window;        /* device address bits 63:32 of every access (ADDR_HI;
                              * 0 without it): the ring's, or axdz_lite_set_window() */
    uint32_t  live;          /* configured since chan_init() or the last RESET */
    /* direct tier: the one outstanding transfer */
    uint32_t  d_cookie;
    uint32_t  d_addr;
} axdz_lite_chan_t;

typedef struct axdz_lite_cpl {
    uint32_t  seq;           /* sequence of the entry */
    uint32_t  cookie;        /* as submitted */
    uint64_t  addr;          /* buffer device address as submitted */
    uint32_t  bytes;         /* TX: sent; RX: written */
    uint32_t  cls;           /* AXDZ_LITE_ERRCLASS_NONE, BAD_FRAME, TRUNCATED or ABORTED */
    uint32_t  flags;         /* AXDZ_LITE_DESC_RESULT_{BAD,TRUNCATED,ABORTED}_MASK */
    uint32_t  posted;        /* reclaimed entries: 1 if hardware had it (a TX packet may
                              * have been sent), 0 if it was never posted */
} axdz_lite_cpl_t;

typedef struct axdz_lite_error {
    uint32_t  valid;         /* a fatal error is recorded */
    uint32_t  seq_valid;     /* seq names the operation */
    uint32_t  cls;           /* AXDZ_LITE_ERRCLASS_* */
    uint32_t  resp;          /* AXI response of an AXI fault */
    uint32_t  seq;
} axdz_lite_error_t;

/* --- device ------------------------------------------------------------- */
/* AXDZ_PERSONALITY_FULL or _LITE, or AXDZ_E_ID if the ID is not "AXDZ". */
int  axdz_lite_detect(uintptr_t base);
/* Check ID, VERSION (Lite ABI 0.6, 0.7, 0.8 with TX_USER, or 0.9 with ADDR_BITS
 * above 32), and CAPS0.LITE, then read the build. */
int  axdz_lite_probe(axdz_lite_dev_t *dev, uintptr_t base);
/* Ring bytes the ring tier needs per channel: 2^ring_log2 * 2^stride_log2,
 * also the alignment of the ring's device address. 0 in the direct tier. */
uint32_t axdz_lite_ring_bytes(const axdz_lite_dev_t *dev);
/* GLOBAL_CTRL.IRQ_EN: the interrupt line for both channels' enabled causes. */
void axdz_lite_irq_global(axdz_lite_dev_t *dev, int enable);
/* IRQ_PENDING: bit 0 TX, bit 1 RX. */
uint32_t axdz_lite_irq_pending(const axdz_lite_dev_t *dev);

/* --- channel lifecycle -------------------------------------------------- */
int  axdz_lite_chan_init(axdz_lite_chan_t *ch, axdz_lite_dev_t *dev, uint32_t index);
/* DISABLED -> CONFIGURED. Ring tier: ring is axdz_lite_ring_bytes() of DMA
 * memory aligned to that size (zeroed and cleaned here); direct tier: ring
 * must be 0. cfg is the CFG value (CFG.DROP_NORES needs dev->rx_drop).
 * Forgets every sequence, including entries not yet reclaimed. */
int  axdz_lite_configure(axdz_lite_chan_t *ch, void *ring, uint32_t cfg);
/* The same with the ring's device address given, for a port whose CPU and
 * device addresses do not map through AXDZ_VIRT_TO_DMA (Linux:
 * dma_alloc_coherent). ring_dma is ignored in the direct tier. With
 * ADDR_HI (dev->addr_bits above 32) the channel works in one 4 GiB window
 * of device addresses: ring tier, the ring's (bits 63:32 of ring_dma);
 * direct tier, the one axdz_lite_set_window() chose (0 by default). Without
 * it the window is 0, the low 4 GiB. */
int  axdz_lite_configure_dma(axdz_lite_chan_t *ch, void *ring, uint64_t ring_dma, uint32_t cfg);
/* Direct tier with ADDR_HI: the window (device address bits 63:32) the next
 * configure applies, in DISABLED with every entry reclaimed. AXDZ_E_INVAL
 * in the ring tier, or for a window above dev->addr_bits (any window but 0
 * without ADDR_HI); AXDZ_E_STATE outside DISABLED; AXDZ_E_PENDING while
 * entries wait for axdz_lite_reclaim(). */
int  axdz_lite_set_window(axdz_lite_chan_t *ch, uint32_t hi);
/* CONFIGURED or QUIESCENT -> RUNNING. */
int  axdz_lite_enable(axdz_lite_chan_t *ch);
/* STOP, then wait for QUIESCENT. Unadmitted entries stay pending and resume
 * on axdz_lite_enable(). TX needs the stream sink to take the packets
 * already admitted; on AXDZ_E_TIMEOUT the caller may call again. */
int  axdz_lite_stop(axdz_lite_chan_t *ch, uint32_t timeout_us);
/* RESET from CONFIGURED, QUIESCENT, or FAULT (waits for MEM_QUIET, TX also
 * STREAM_QUIET). AXDZ_E_PENDING, without a RESET, while completions up to
 * DONE are not consumed (one may land during the wait): axdz_lite_poll()
 * until empty and call again. Afterwards every entry submitted but not
 * completed is reclaimed without a result: axdz_lite_reclaim() hands them
 * back. */
int  axdz_lite_reset(axdz_lite_chan_t *ch, uint32_t timeout_us);
/* Take over a channel in whatever state an earlier owner left it (a
 * previous program, a boot loader, a driver unloaded without a reset):
 * STOP if running, then RESET to DISABLED. The earlier owner's entries and
 * completions are dropped, not reclaimed; its buffers are not touched, but
 * TX may finish a packet it had started. Call after chan_init(), before
 * configure(). AXDZ_E_TIMEOUT if TX cannot stop (its stream sink must take
 * the packets already admitted); the caller may call again. */
int  axdz_lite_adopt(axdz_lite_chan_t *ch, uint32_t timeout_us);
uint32_t axdz_lite_state(const axdz_lite_chan_t *ch);
/* After an accepted RESET (DISABLED): the next reclaimed entry, oldest
 * first (seq, cookie, addr and posted set, bytes 0); AXDZ_E_EMPTY when
 * none is left. A posted TX entry may already have been sent. */
int  axdz_lite_reclaim(axdz_lite_chan_t *ch, axdz_lite_cpl_t *out);
/* ERROR_INFO and ERROR_SEQ. */
void axdz_lite_error(const axdz_lite_chan_t *ch, axdz_lite_error_t *out);

/* --- data path ---------------------------------------------------------- */
/* Free entries: ring slots whose completion is consumed, or 1/0 direct. */
uint32_t axdz_lite_space(const axdz_lite_chan_t *ch);
/* Queue one buffer: TX, len bytes (1..max_len) from buf; RX, a buffer of
 * len bytes capacity (a multiple of 4, 4..rx_cap_max). buf's device address
 * is 4-byte aligned and the buffer, rounded up to whole words, stays inside
 * the channel's 4 GiB window (the low 4 GiB without ADDR_HI). flags: AXDZ_LITE_SUBMIT_FORCE_IRQ, and on TX with dev->tx_user
 * AXDZ_LITE_SUBMIT_TLAST_TUSER. Accepted in CONFIGURED,
 * RUNNING and QUIESCENT. An entry the core would fault on is refused with
 * AXDZ_E_INVAL instead. Ring tier: written to the ring, posted by
 * axdz_lite_doorbell(). Direct tier: submitted at once (the LEN write).
 * AXDZ_E_STATE, touching nothing, before the first configure and from a
 * RESET to the next configure. */
int  axdz_lite_submit(axdz_lite_chan_t *ch, void *buf, uint32_t len, uint32_t flags, uint32_t cookie);
/* The same with the buffer's device address (Linux: a mapped dma_addr_t);
 * the completion's addr is this address. */
int  axdz_lite_submit_dma(axdz_lite_chan_t *ch, uint64_t addr, uint32_t len, uint32_t flags, uint32_t cookie);
/* The checks axdz_lite_submit_dma() applies to an entry, without queuing
 * it: AXDZ_OK, or AXDZ_E_INVAL for an entry it would refuse. */
int  axdz_lite_check(const axdz_lite_chan_t *ch, uint64_t addr, uint32_t len);
/* Ring tier: slot cache clean, release barrier, PROD write, in CONFIGURED,
 * RUNNING or QUIESCENT; otherwise AXDZ_E_STATE (STOPPING: call again once
 * QUIESCENT) or AXDZ_E_FAULT, and the entries stay unposted. No-op direct. */
int  axdz_lite_doorbell(axdz_lite_chan_t *ch);
/* The next completion, in order; AXDZ_E_EMPTY if none, and always from a
 * RESET to the next configure (the remaining entries are reclaimed). */
int  axdz_lite_poll(axdz_lite_chan_t *ch, axdz_lite_cpl_t *out);

/* --- interrupts --------------------------------------------------------- */
/* IRQ_MASK: AXDZ_LITE_IRQ_STATUS_*_MASK causes. */
void axdz_lite_irq_mask(axdz_lite_chan_t *ch, uint32_t mask);
/* Read IRQ_STATUS and clear the causes found; returns them. */
uint32_t axdz_lite_irq_ack(axdz_lite_chan_t *ch);
/* IRQ_ARM with the first unconsumed sequence: COMPLETE at once if DONE is
 * already past it. Service order: poll until empty, ack, then arm. */
void axdz_lite_irq_arm(axdz_lite_chan_t *ch);
/* IRQ_COAL: COMPLETE after count completions (0 acts as 1) or age_us
 * microseconds after the first, whichever comes first. */
void axdz_lite_irq_coal(axdz_lite_chan_t *ch, uint32_t count, uint32_t age_us);

/* 16-bit sequence arithmetic (docs/abi_lite.md section 8) */
static inline uint32_t axdz_lite_seq_diff(uint32_t a, uint32_t b)
{
    return (a - b) & 0xFFFFu;
}

#ifdef __cplusplus
}
#endif

#endif /* AXIDMAZERO_LITE_H */
