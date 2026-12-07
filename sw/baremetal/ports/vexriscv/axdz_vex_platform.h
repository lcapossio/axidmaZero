/*
 * axidmaZero - platform hooks for the VexRiscv-full shells (Arty A7 Vex)
 * Author: Leonardo Capossio - bard0 design - hello@bard0.com
 * Copyright (c) 2026 Leonardo Capossio
 * SPDX-License-Identifier: Apache-2.0
 *
 * Build the driver with -DAXDZ_PLATFORM_HEADER="axdz_vex_platform.h".
 *
 * The VexRiscv data cache (32-byte lines, cached window 0x9000_0000 -
 * 0x97FF_FFFF) is write-through without write allocate: memory always
 * holds what the CPU wrote once the stores have left the D-bus. The D-bus
 * bridge holds every uncached read until all outstanding writes are
 * acknowledged, so one uncached read (mtime: no side effects) cleans
 * everything; FENCE decodes as a no-op in this configuration and cannot.
 * Invalidate is the core's MISC-MEM line-invalidate instruction (funct3
 * 101, rd x0, imm 0), which drops the line at the index bits of rs1; a
 * dropped unrelated line costs a refill and never data (write-through).
 * Same scheme as emacz_zephyr soc/bard0/vexriscv_axi/cache.c.
 *
 * MMIO is uncached and in order, so the barriers only have to stop the
 * compiler and drain the posted stores: release = drain (payload and SQ
 * entries reach memory before the doorbell write), acquire = compiler
 * barrier (the CPU issues loads in order and does not speculate them).
 */
#ifndef AXDZ_VEX_PLATFORM_H
#define AXDZ_VEX_PLATFORM_H

#include <stddef.h>
#include <stdint.h>

#define AXDZ_VEX_MTIME      0x02000000u   /* riscv_mtimer: mtime.lo, mtime.hi */
#define AXDZ_VEX_CLK_HZ     100000000u
#define AXDZ_VEX_LINE       32u

static inline void axdz_vex_drain(void)
{
    __asm__ volatile("" ::: "memory");   /* earlier stores are issued before the read */
    (void)*(volatile const uint32_t *)(uintptr_t)AXDZ_VEX_MTIME;
    __asm__ volatile("" ::: "memory");
}

static inline void axdz_vex_invalidate(const void *ptr, size_t len)
{
    uintptr_t a = (uintptr_t)ptr & ~(uintptr_t)(AXDZ_VEX_LINE - 1u);
    uintptr_t end = (uintptr_t)ptr + len;
    for (; a < end; a += AXDZ_VEX_LINE)
        __asm__ volatile(".insn i 0x0f, 5, x0, %0, 0" : : "r"(a) : "memory");
}

static inline void axdz_vex_delay_us(uint32_t us)
{
    volatile const uint32_t *mtime = (volatile const uint32_t *)(uintptr_t)AXDZ_VEX_MTIME;
    uint32_t t0 = *mtime, n = us * (AXDZ_VEX_CLK_HZ / 1000000u);
    while ((uint32_t)(*mtime - t0) < n) {
    }
}

#define AXDZ_CACHE_CLEAN(ptr, len)      ((void)(ptr), (void)(len), axdz_vex_drain())
#define AXDZ_CACHE_INVALIDATE(ptr, len) axdz_vex_invalidate((ptr), (len))
#define AXDZ_RELEASE_BARRIER()          axdz_vex_drain()
#define AXDZ_ACQUIRE_BARRIER()          __asm__ volatile("" ::: "memory")
#define AXDZ_DELAY_US(us)               axdz_vex_delay_us(us)

#endif /* AXDZ_VEX_PLATFORM_H */
