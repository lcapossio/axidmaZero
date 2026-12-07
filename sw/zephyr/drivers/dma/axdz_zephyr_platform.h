/*
 * axidmaZero - Zephyr platform hooks of the lite driver (AXDZ_PLATFORM_HEADER)
 * Author: Leonardo Capossio - bard0 design - hello@bard0.com
 * Copyright (c) 2026 Leonardo Capossio
 * SPDX-License-Identifier: Apache-2.0
 *
 * sys_read32/sys_write32 for the CSRs, full fences as barriers, k_busy_wait
 * for the bounded waits, sys_cache for the rings when the driver does cache
 * maintenance (Kconfig DMA_AXIDMAZERO_LITE_MANUAL_CACHE_COHERENCY), else
 * coherent. Device addresses equal CPU addresses: the soft CPUs and the R5
 * this targets map memory 1:1.
 */
#ifndef AXDZ_ZEPHYR_PLATFORM_H
#define AXDZ_ZEPHYR_PLATFORM_H

#include <zephyr/kernel.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/cache.h>

#define AXDZ_MMIO_READ32(addr)       sys_read32((mem_addr_t)(addr))
#define AXDZ_MMIO_WRITE32(addr, val) sys_write32((uint32_t)(val), (mem_addr_t)(addr))
#define AXDZ_RELEASE_BARRIER()       barrier_dmem_fence_full()
#define AXDZ_ACQUIRE_BARRIER()       barrier_dmem_fence_full()
#define AXDZ_DELAY_US(us)            k_busy_wait(us)

#if (defined(AXDZ_ZEPHYR_QUEUE_SERVICE) && defined(CONFIG_AXIDMAZERO_QUEUE_MANUAL_CACHE_COHERENCY)) || \
    (!defined(AXDZ_ZEPHYR_QUEUE_SERVICE) && defined(CONFIG_DMA_AXIDMAZERO_LITE_MANUAL_CACHE_COHERENCY))
#define AXDZ_CACHE_CLEAN(ptr, len)      ((void)sys_cache_data_flush_range((void *)(ptr), (len)))
#define AXDZ_CACHE_INVALIDATE(ptr, len) ((void)sys_cache_data_invd_range((void *)(ptr), (len)))
#else
#define AXDZ_COHERENT 1
#endif

#endif /* AXDZ_ZEPHYR_PLATFORM_H */
