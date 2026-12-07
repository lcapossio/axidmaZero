/*
 * axidmaZero - lite DMA driver, non-standard functions (Zephyr)
 * Author: Leonardo Capossio - bard0 design - hello@bard0.com
 * Copyright (c) 2026 Leonardo Capossio
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef ZEPHYR_DRIVERS_DMA_DMA_AXIDMAZERO_LITE_H_
#define ZEPHYR_DRIVERS_DMA_DMA_AXIDMAZERO_LITE_H_

#include <stdint.h>
#include <zephyr/device.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Channel numbers, as the Xilinx AXI DMA driver numbers them */
#define AXIDMAZERO_LITE_TX_CHANNEL 0
#define AXIDMAZERO_LITE_RX_CHANNEL 1

/* Result flags of a completion */
#define AXIDMAZERO_LITE_RESULT_BAD       0x1u   /* RX: the stream marked the packet bad */
#define AXIDMAZERO_LITE_RESULT_TRUNCATED 0x2u   /* RX: longer than the buffer, the rest dropped */
#define AXIDMAZERO_LITE_RESULT_ABORTED   0x4u   /* cut short by a fault or a STOP */

/*
 * The completion whose callback is running on this channel (call it from
 * the callback): bytes sent or written, and AXIDMAZERO_LITE_RESULT_* flags.
 * A completion with flags set is reported with status -EBADMSG: the packet
 * is bad, the channel keeps running and the buffer is back with the
 * caller. A channel fault is reported once with -EIO; the channel then
 * needs dma_stop() and dma_config(). Replaces
 * dma_xilinx_axi_dma_last_received_frame_length().
 */
int dma_axidmazero_lite_last_result(const struct device *dev, uint32_t channel, uint32_t *bytes,
				    uint32_t *flags);

/*
 * RX packets the core dropped whole for want of a buffer
 * (DMA_AXIDMAZERO_LITE_RX_DROP_NORES), since init: the DROP_NORES register
 * carried across the channel resets of dma_config(). It wraps at 2^32 and
 * stops while the register saturates. A packet dropped between the read
 * before a reset and the reset itself is not counted. -ENOTSUP if the core was built
 * without RX_DROP.
 */
int dma_axidmazero_lite_rx_dropped(const struct device *dev, uint32_t *count);

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_DRIVERS_DMA_DMA_AXIDMAZERO_LITE_H_ */
