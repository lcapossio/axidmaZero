/* SPDX-License-Identifier: Apache-2.0 */
/* Author: Leonardo Capossio - bard0 design - hello@bard0.com */
/* Copyright (c) 2026 Leonardo Capossio */
#ifndef AXDZ_QUEUE_TEST_PLATFORM_H
#define AXDZ_QUEUE_TEST_PLATFORM_H

uint32_t test_mmio_read32(uintptr_t addr);
void test_mmio_write32(uintptr_t addr, uint32_t value);

#define AXDZ_COHERENT 1
#define AXDZ_MMIO_READ32(addr) test_mmio_read32(addr)
#define AXDZ_MMIO_WRITE32(addr, val) test_mmio_write32(addr, val)
#define AXDZ_DELAY_US(us) ((void)(us))

#endif
