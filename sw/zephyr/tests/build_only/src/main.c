/*
 * axidmaZero - Zephyr build check of the lite DMA driver: every API call
 * an Ethernet client makes, as eth_emaczero.c makes them on the AXI DMA.
 * Author: Leonardo Capossio - bard0 design - hello@bard0.com
 * Copyright (c) 2026 Leonardo Capossio
 * SPDX-License-Identifier: Apache-2.0
 */
#include <zephyr/device.h>
#include <zephyr/drivers/dma.h>
#include <zephyr/drivers/dma/dma_axidmazero_lite.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

static const struct device *const dma = DEVICE_DT_GET(DT_NODELABEL(dma_lite0));
static uint8_t rx_buf[1536] __aligned(64);
static uint8_t tx_buf[64] __aligned(64);
static K_SEM_DEFINE(done, 0, 2);

static void cb(const struct device *dev, void *user_data, uint32_t channel, int status)
{
	uint32_t bytes = 0, flags = 0;

	ARG_UNUSED(user_data);
	(void)dma_axidmazero_lite_last_result(dev, channel, &bytes, &flags);
	printk("channel %u: status %d, %u bytes, flags %#x\n", channel, status, bytes, flags);
	k_sem_give(&done);
}

int main(void)
{
	struct dma_block_config rx_block = {.dest_address = (uintptr_t)rx_buf,
					    .block_size = sizeof(rx_buf)};
	struct dma_block_config tx_block = {.source_address = (uintptr_t)tx_buf,
					    .block_size = sizeof(tx_buf)};
	struct dma_config rx_cfg = {.channel_direction = PERIPHERAL_TO_MEMORY,
				    .block_count = 1,
				    .head_block = &rx_block,
				    .dma_callback = cb};
	struct dma_config tx_cfg = {.channel_direction = MEMORY_TO_PERIPHERAL,
				    .block_count = 1,
				    .head_block = &tx_block,
				    .dma_callback = cb};
	struct dma_status st;

	if (!device_is_ready(dma)) {
		printk("lite DMA not ready\n");
		return 0;
	}
	if (dma_config(dma, AXIDMAZERO_LITE_RX_CHANNEL, &rx_cfg) != 0 ||
	    dma_start(dma, AXIDMAZERO_LITE_RX_CHANNEL) != 0 ||
	    dma_config(dma, AXIDMAZERO_LITE_TX_CHANNEL, &tx_cfg) != 0 ||
	    dma_start(dma, AXIDMAZERO_LITE_TX_CHANNEL) != 0) {
		printk("lite DMA setup failed\n");
		return 0;
	}
	(void)k_sem_take(&done, K_MSEC(100));
	(void)dma_reload(dma, AXIDMAZERO_LITE_TX_CHANNEL, (uintptr_t)tx_buf, 0, 60);
	(void)dma_start(dma, AXIDMAZERO_LITE_TX_CHANNEL);
	(void)dma_stop(dma, AXIDMAZERO_LITE_TX_CHANNEL);
	(void)dma_get_status(dma, AXIDMAZERO_LITE_TX_CHANNEL, &st);
	printk("TX busy %d\n", st.busy);
	return 0;
}
