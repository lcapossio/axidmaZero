/*
 * axidmaZero - platform hooks of the lite hardware test (AXDZ_PLATFORM_HEADER)
 * Author: Leonardo Capossio - bard0 design - hello@bard0.com
 * Copyright (c) 2026 Leonardo Capossio
 * SPDX-License-Identifier: Apache-2.0
 *
 * MMIO goes over the host's bus; DMA memory is the harness memory, of
 * which the driver sees a host copy: clean writes a range of the copy to
 * the harness, invalidate reads it back (hwtest_lite.c).
 */
#ifndef HWTEST_PLATFORM_H
#define HWTEST_PLATFORM_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
uint32_t hw_mmio_read32(uintptr_t addr);
void     hw_mmio_write32(uintptr_t addr, uint32_t val);
uint64_t hw_virt_to_dma(const void *ptr);
void     hw_cache_clean(const void *ptr, size_t len);
void     hw_cache_invalidate(const void *ptr, size_t len);
void     hw_delay_us(uint32_t us);
#ifdef __cplusplus
}
#endif

#define AXDZ_MMIO_READ32(addr)          hw_mmio_read32(addr)
#define AXDZ_MMIO_WRITE32(addr, val)    hw_mmio_write32((addr), (val))
#define AXDZ_VIRT_TO_DMA(ptr)           hw_virt_to_dma(ptr)
#define AXDZ_CACHE_CLEAN(ptr, len)      hw_cache_clean((ptr), (len))
#define AXDZ_CACHE_INVALIDATE(ptr, len) hw_cache_invalidate((ptr), (len))
#define AXDZ_DELAY_US(us)               hw_delay_us(us)

#endif /* HWTEST_PLATFORM_H */
