/*
 * axidmaZero - bare-metal platform hooks
 * Author: Leonardo Capossio - bard0 design - hello@bard0.com
 * Copyright (c) 2026 Leonardo Capossio
 * SPDX-License-Identifier: GPL-2.0-only OR Apache-2.0
 *
 * A port defines any of these before including axidmazero.h (or in a
 * header named by AXDZ_PLATFORM_HEADER). The defaults suit a CPU whose
 * peripheral space is uncached and strongly ordered.
 *
 * Cache maintenance has no default on purpose: define AXDZ_CACHE_CLEAN and
 * AXDZ_CACHE_INVALIDATE, or define AXDZ_COHERENT when DMA is cache-coherent
 * (or all DMA memory is uncached). Silent no-ops corrupt data on
 * non-coherent systems, so a missing choice is a compile error.
 */
#ifndef AXIDMAZERO_PLATFORM_H
#define AXIDMAZERO_PLATFORM_H

#ifdef __KERNEL__
#include <linux/types.h>
#else
#include <stdint.h>
#endif

#ifdef AXDZ_PLATFORM_HEADER
#include AXDZ_PLATFORM_HEADER
#endif

/* 32-bit MMIO access to the CSR window */
#ifndef AXDZ_MMIO_READ32
#define AXDZ_MMIO_READ32(addr) (*(volatile const uint32_t *)(uintptr_t)(addr))
#endif
#ifndef AXDZ_MMIO_WRITE32
#define AXDZ_MMIO_WRITE32(addr, val) (*(volatile uint32_t *)(uintptr_t)(addr) = (uint32_t)(val))
#endif

/*
 * Release barrier: memory accesses before it complete before the MMIO
 * doorbell write after it: writes (payload, SQ entries) are visible to the
 * device, and reads (CQ entries being released) have their data.
 * Acquire barrier: the status record read before it is ordered before the
 * CQ entry and payload reads after it.
 */
#ifndef AXDZ_RELEASE_BARRIER
#if defined(__GNUC__) || defined(__clang__)
#define AXDZ_RELEASE_BARRIER() __sync_synchronize()
#else
#error "axidmaZero: define AXDZ_RELEASE_BARRIER for this compiler"
#endif
#endif
#ifndef AXDZ_ACQUIRE_BARRIER
#if defined(__GNUC__) || defined(__clang__)
#define AXDZ_ACQUIRE_BARRIER() __sync_synchronize()
#else
#error "axidmaZero: define AXDZ_ACQUIRE_BARRIER for this compiler"
#endif
#endif

/* Cache maintenance on [ptr, ptr + len) */
#if defined(AXDZ_COHERENT)
#ifndef AXDZ_CACHE_CLEAN
#define AXDZ_CACHE_CLEAN(ptr, len) ((void)(ptr), (void)(len))
#endif
#ifndef AXDZ_CACHE_INVALIDATE
#define AXDZ_CACHE_INVALIDATE(ptr, len) ((void)(ptr), (void)(len))
#endif
#elif !defined(AXDZ_CACHE_CLEAN) || !defined(AXDZ_CACHE_INVALIDATE)
#error "axidmaZero: define AXDZ_CACHE_CLEAN and AXDZ_CACHE_INVALIDATE, or AXDZ_COHERENT"
#endif

/* CPU pointer -> device (bus) address. Identity unless the port overrides it. */
#ifndef AXDZ_VIRT_TO_DMA
#define AXDZ_VIRT_TO_DMA(ptr) ((uint64_t)(uintptr_t)(ptr))
#endif

/* Microsecond delay used by bounded polling loops (stop/reset waits). */
#ifndef AXDZ_DELAY_US
#define AXDZ_DELAY_US(us) axdz_platform_delay_us(us)
/* C linkage, so a C++ port (e.g. the simulation harness) can implement it */
#ifdef __cplusplus
extern "C" {
#endif
void axdz_platform_delay_us(uint32_t us);
#ifdef __cplusplus
}
#endif
#endif

#endif /* AXIDMAZERO_PLATFORM_H */
