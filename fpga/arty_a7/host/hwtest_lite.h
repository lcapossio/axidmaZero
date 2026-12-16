/*
 * axidmaZero - lite core hardware test on the Arty A7 harness
 * Author: Leonardo Capossio - bard0 design - hello@bard0.com
 * Copyright (c) 2026 Leonardo Capossio
 * SPDX-License-Identifier: Apache-2.0
 *
 * The lite C driver (sw/baremetal/src/axidmazero_lite.c), run by a host
 * against fpga/arty_a7/rtl/axidmaz_arty_lite_core.v. The host supplies the
 * bus: on the board the fcapz JTAG-to-AXI bridge (hw_test_lite.py, through
 * ctypes), in simulation the Verilated harness (tests/cosim, variant
 * "lite_arty"). DMA memory sits in the harness; the driver works on a host
 * copy of it, and its cache hooks move bytes between the two (clean writes
 * the copy to the harness, invalidate reads it back).
 */
#ifndef HWTEST_LITE_H
#define HWTEST_LITE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* harness address map (axidmaz_arty_lite_core.v) */
#define HW_CSR_BASE   0x00000000u
#define HW_MAC_BASE   0x00010000u
#define HW_HAR_BASE   0x00020000u
#define HW_MEM_BASE   0x10000000u

/* tests, a bit each */
#define HW_T_PROBE      (1u << 0)   /* IDs, harness memory */
#define HW_T_LOOPBACK   (1u << 1)   /* TX -> internal loopback -> RX, data checked */
#define HW_T_INJECT     (1u << 2)   /* TUSER on a chosen byte: BAD */
#define HW_T_TRUNCATE   (1u << 3)   /* a packet longer than its buffer */
#define HW_T_FAULT      (1u << 4)   /* TX read and RX write errors, reset, reclaim, recovery */
#define HW_T_IRQ        (1u << 5)   /* completion interrupt with coalescing, the line seen */
#define HW_T_THROUGHPUT (1u << 6)   /* back-to-back packets timed by the harness */
#define HW_T_MAC        (1u << 7)   /* through emacZero and the PHY in loopback */
#define HW_T_LATENCY    (1u << 8)   /* 60-byte packets with a memory round trip, 1 and 4 bursts taken */
#define HW_T_TLAST_TUSER (1u << 9)   /* TLAST_TUSER -> TX TUSER on TLAST -> loopback -> RX BAD (TX_USER builds) */
#define HW_T_ALL        0x3FFu

typedef struct axdz_hw_ops {
    uint32_t (*rd32)(uint32_t addr);
    void     (*wr32)(uint32_t addr, uint32_t val);
    /* words at addr (4-byte aligned), any count; the host splits bursts */
    void     (*rd_block)(uint32_t addr, uint32_t *buf, uint32_t words);
    void     (*wr_block)(uint32_t addr, const uint32_t *buf, uint32_t words);
    void     (*delay_us)(uint32_t us);
    void     (*log)(const char *line);
    /* set by the host on a bus error; the test stops at its next check */
    volatile int32_t *abort;
    /* nonzero when bus round trips may exceed the 255 us interrupt
     * coalescing age (JTAG): the test then avoids timing-dependent checks */
    int32_t slow_bus;
} axdz_hw_ops_t;

/* Runs the selected tests in order; 0 when all pass, else the bit of the
 * first failing test (the reason went to ops->log). Can be called again,
 * also after a failed or interrupted run: the probe adopts both channels. */
uint32_t axdz_hwtest_lite_run(const axdz_hw_ops_t *ops, uint32_t tests, uint32_t seed);

#ifdef __cplusplus
}
#endif

#endif /* HWTEST_LITE_H */
