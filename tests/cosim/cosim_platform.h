/*
 * axidmaZero - platform hooks of the C driver co-simulation
 * Author: Leonardo Capossio - bard0 design - hello@bard0.com
 * Copyright (c) 2026 Leonardo Capossio
 * SPDX-License-Identifier: Apache-2.0
 *
 * Named by AXDZ_PLATFORM_HEADER when the driver is built for the harness
 * (cosim.cpp). MMIO becomes AXI4-Lite transactions on the simulated core,
 * DMA addresses are synthetic (above 4 GiB) and map to the harness's
 * device memory, never to host pointers, and the CPU and device views of
 * DMA memory are separate: cache clean copies CPU lines to the device
 * view, invalidate copies device lines back, so a missing maintenance
 * call shows up as stale data.
 */
#ifndef COSIM_PLATFORM_H
#define COSIM_PLATFORM_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
uint32_t cosim_mmio_read32(uintptr_t addr);
void     cosim_mmio_write32(uintptr_t addr, uint32_t val);
uint64_t cosim_virt_to_dma(const void *ptr);
void     cosim_cache_clean(const void *ptr, size_t len);
void     cosim_cache_invalidate(const void *ptr, size_t len);
#ifdef __cplusplus
}
#endif

#define AXDZ_MMIO_READ32(addr)          cosim_mmio_read32(addr)
#define AXDZ_MMIO_WRITE32(addr, val)    cosim_mmio_write32((addr), (val))
#define AXDZ_VIRT_TO_DMA(ptr)           cosim_virt_to_dma(ptr)
#define AXDZ_CACHE_CLEAN(ptr, len)      cosim_cache_clean((ptr), (len))
#define AXDZ_CACHE_INVALIDATE(ptr, len) cosim_cache_invalidate((ptr), (len))

#endif /* COSIM_PLATFORM_H */
