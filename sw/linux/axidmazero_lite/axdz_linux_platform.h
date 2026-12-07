/* SPDX-License-Identifier: GPL-2.0-only OR Apache-2.0 */
/*
 * axidmaZero - Linux platform hooks of the lite driver (AXDZ_PLATFORM_HEADER)
 * Author: Leonardo Capossio - bard0 design - hello@bard0.com
 * Copyright (c) 2026 Leonardo Capossio
 *
 * readl/writel for the CSRs (base is the ioremap()ed window), full
 * barriers, udelay for the bounded waits. The rings are
 * dma_alloc_coherent() memory and the buffers are mapped by the client
 * (dma_map_single and friends), so the driver does no cache maintenance;
 * device addresses go in through axdz_lite_configure_dma() and
 * axdz_lite_submit_dma(), never through AXDZ_VIRT_TO_DMA.
 */
#ifndef AXDZ_LINUX_PLATFORM_H
#define AXDZ_LINUX_PLATFORM_H

#include <linux/delay.h>
#include <linux/io.h>
#include <asm/barrier.h>

#define AXDZ_MMIO_READ32(addr)          readl((const void __iomem *)(uintptr_t)(addr))
#define AXDZ_MMIO_WRITE32(addr, val)    writel((u32)(val), (void __iomem *)(uintptr_t)(addr))
#define AXDZ_RELEASE_BARRIER()          mb()
#define AXDZ_ACQUIRE_BARRIER()          mb()
#define AXDZ_DELAY_US(us)               udelay(us)
/* coherent rings, client-mapped buffers: nothing to maintain here */
#define AXDZ_CACHE_CLEAN(ptr, len)      ((void)(ptr), (void)(len))
#define AXDZ_CACHE_INVALIDATE(ptr, len) ((void)(ptr), (void)(len))

#endif /* AXDZ_LINUX_PLATFORM_H */
