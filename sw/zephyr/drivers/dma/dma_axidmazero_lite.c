/*
 * axidmaZero - lite core DMA API driver (Zephyr)
 * Author: Leonardo Capossio - bard0 design - hello@bard0.com
 * Copyright (c) 2026 Leonardo Capossio
 * SPDX-License-Identifier: Apache-2.0
 *
 * The Zephyr DMA API on the bare-metal lite driver (axidmazero_lite.c),
 * shaped like the Xilinx AXI DMA driver so that a client of that one
 * (emacZero's eth_emaczero.c) changes little:
 *
 *   channel 0 TX (MEMORY_TO_PERIPHERAL), channel 1 RX (PERIPHERAL_TO_MEMORY)
 *   dma_config()  first use, or after dma_stop(): stop, reset and configure
 *                 the channel (DISABLED -> CONFIGURED); otherwise only the
 *                 callback changes. Then the head block chain is queued,
 *                 one packet per block (no gather). linked_channel is
 *                 ignored (no checksum offload).
 *   dma_reload()  queue one packet (TX) or buffer (RX); -EBUSY when full
 *   dma_start()   enable (CONFIGURED or QUIESCENT -> RUNNING), post the
 *                 queued entries (ring doorbell), arm the interrupt
 *   dma_stop()    request STOP and return; get_status() is busy until the
 *                 channel has stopped
 *   callback      one per completion, in order, from the interrupt:
 *                 DMA_STATUS_COMPLETE, or -EBADMSG for a bad, truncated or
 *                 aborted packet (the channel keeps running); then -EIO
 *                 once if the channel faulted, after every completion
 *                 published before the fault, and nothing more until the
 *                 next dma_config(). dma_axidmazero_lite_last_result()
 *                 gives the length and flags inside the callback.
 *
 * Cache maintenance of buffers is done here, like the Xilinx driver's
 * (Kconfig DMA_AXIDMAZERO_LITE_MANUAL_CACHE_COHERENCY). One interrupt line
 * serves both channels.
 */

#define DT_DRV_COMPAT bard0_axidmazero_lite

#include <errno.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/dma.h>
#include <zephyr/drivers/dma/dma_axidmazero_lite.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/linker/devicetree_regions.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>

#include "axidmazero_lite.h"

LOG_MODULE_REGISTER(dma_axidmazero_lite, CONFIG_DMA_LOG_LEVEL);

#define AXDZ_Z_NUM_CHANNELS 2
#define AXDZ_Z_TIMEOUT_US   CONFIG_DMA_AXIDMAZERO_LITE_STOP_TIMEOUT_US
#define AXDZ_Z_RING_BYTES   CONFIG_DMA_AXIDMAZERO_LITE_RING_BYTES
/* a faulted channel's AXI transactions already offered retire within
 * memory latency; one that does not answer by then needs a system reset */
#define AXDZ_Z_FAULT_QUIET_US 100u
/* entry cookie: call back on its good completion; the last block of its
 * list (DMA_STATUS_COMPLETE, else DMA_STATUS_BLOCK) */
#define AXDZ_Z_COOKIE_NOTIFY 1u
#define AXDZ_Z_COOKIE_LAST   2u

BUILD_ASSERT(IS_POWER_OF_TWO(AXDZ_Z_RING_BYTES), "DMA_AXIDMAZERO_LITE_RING_BYTES must be a power of two");
BUILD_ASSERT(AXIDMAZERO_LITE_TX_CHANNEL == AXDZ_LITE_CHAN_TX &&
	     AXIDMAZERO_LITE_RX_CHANNEL == AXDZ_LITE_CHAN_RX);
BUILD_ASSERT(AXIDMAZERO_LITE_RESULT_BAD == (AXDZ_LITE_DESC_RESULT_BAD_MASK >> AXDZ_LITE_DESC_RESULT_BAD_LSB) &&
	     AXIDMAZERO_LITE_RESULT_TRUNCATED ==
		     (AXDZ_LITE_DESC_RESULT_TRUNCATED_MASK >> AXDZ_LITE_DESC_RESULT_BAD_LSB) &&
	     AXIDMAZERO_LITE_RESULT_ABORTED ==
		     (AXDZ_LITE_DESC_RESULT_ABORTED_MASK >> AXDZ_LITE_DESC_RESULT_BAD_LSB));

struct axdz_z_chan {
	axdz_lite_chan_t ch;
	uint8_t *ring;               /* ring tier storage */
	dma_callback_t cb;
	void *user_data;
	bool error_cb_dis;
	bool configured;             /* configure() done since the last reset */
	bool stop_req;               /* dma_stop(): the next dma_config() resets */
	bool cfg_busy;               /* dma_config() resetting: the ISR keeps off */
	bool fault_reported;
	uint32_t last_bytes;
	uint32_t last_flags;
	uint32_t drop_base;          /* DROP_NORES cleared by earlier resets */
	uint32_t drop_last;          /* the total last read */
};

struct axdz_z_data {
	struct dma_context ctx;      /* first, as the DMA API requires */
	struct k_spinlock lock;
	axdz_lite_dev_t dev;
	struct axdz_z_chan chan[AXDZ_Z_NUM_CHANNELS];
};

struct axdz_z_config {
	uintptr_t base;
	uint8_t *rings[AXDZ_Z_NUM_CHANNELS];
	bool rings_in_region; /* memory-region given: rings taken as uncached */
	void (*irq_configure)(void);
};

static int axdz_z_errno(int rc)
{
	switch (rc) {
	case AXDZ_OK:
		return 0;
	case AXDZ_E_FULL:
		return -EBUSY;
	case AXDZ_E_INVAL:
		return -EINVAL;
	case AXDZ_E_TIMEOUT:
		return -ETIMEDOUT;
	case AXDZ_E_STATE:
	case AXDZ_E_PENDING:
		return -EBUSY;
	default:
		return -EIO;
	}
}

static uint32_t axdz_z_flags(uint32_t res_flags)
{
	return res_flags >> AXDZ_LITE_DESC_RESULT_BAD_LSB;
}

/* buffer cache maintenance before a submission */
static int axdz_z_prepare(uint32_t channel, void *buf, size_t len)
{
#ifdef CONFIG_DMA_AXIDMAZERO_LITE_MANUAL_CACHE_COHERENCY
	if (channel == AXDZ_LITE_CHAN_TX) {
		sys_cache_data_flush_range(buf, len);
	} else {
		/* no dirty line may be written back over the DMA's data */
		sys_cache_data_invd_range(buf, len);
	}
#else
	ARG_UNUSED(channel);
	ARG_UNUSED(buf);
	ARG_UNUSED(len);
#endif
	return 0;
}

/* an entry the channel would take, and its posted length; touches nothing */
static int axdz_z_check(struct axdz_z_chan *c, uint32_t channel, uint64_t addr, size_t size,
			uint32_t *len_out)
{
	uint32_t len;

	/* as axdz_lite_submit(), which also refuses a null buffer; an address
	 * no pointer holds (CONFIG_DMA_64BIT on a 32-bit CPU) is refused, not
	 * truncated into the low 4 GiB */
	if (addr == 0 || (uint64_t)(uintptr_t)addr != addr || size == 0 || size > UINT32_MAX) {
		return -EINVAL;
	}
	len = (uint32_t)size;
	if (channel == AXDZ_LITE_CHAN_RX) {
		len &= ~3u;             /* RX capacity: whole words */
	}
	if (axdz_lite_check(&c->ch, AXDZ_VIRT_TO_DMA((void *)(uintptr_t)addr), len) != AXDZ_OK) {
		LOG_ERR("channel %u: unsupported buffer %#lx, %u bytes", channel,
			(unsigned long)addr, len);
		return -EINVAL;
	}
#ifdef CONFIG_DMA_AXIDMAZERO_LITE_MANUAL_CACHE_COHERENCY
	if (channel == AXDZ_LITE_CHAN_RX) {
		size_t line = sys_cache_data_line_size_get();

		if (line != 0 && ((addr | len) & (line - 1)) != 0) {
			LOG_ERR("RX buffer %#lx, %u bytes: not cache-line aligned",
				(unsigned long)addr, len);
			return -EINVAL;
		}
	}
#endif
	*len_out = len;
	return 0;
}

/* CFG at CONFIGURE: RX drops packets with no submission if asked and built */
static uint32_t axdz_z_chan_cfg(const axdz_lite_dev_t *dev, uint32_t channel)
{
	if (IS_ENABLED(CONFIG_DMA_AXIDMAZERO_LITE_RX_DROP_NORES) && dev->rx_drop &&
	    channel == AXDZ_LITE_CHAN_RX) {
		return AXDZ_LITE_CFG_DROP_NORES_MASK;
	}
	return 0u;
}

/* queue one entry; cookie AXDZ_Z_COOKIE_*; called with the lock held */
static int axdz_z_submit(struct axdz_z_chan *c, uint32_t channel, uint64_t addr, size_t size,
			 uint32_t cookie)
{
	uint32_t len;
	int ret;

	ret = axdz_z_check(c, channel, addr, size, &len);
	if (ret == 0) {
		ret = axdz_z_prepare(channel, (void *)(uintptr_t)addr, len);
	}
	if (ret != 0) {
		return ret;
	}
	return axdz_z_errno(axdz_lite_submit(&c->ch, (void *)(uintptr_t)addr, len, 0u, cookie));
}

static uint64_t axdz_z_block_addr(uint32_t channel, const struct dma_block_config *b)
{
	return channel == AXDZ_LITE_CHAN_TX ? b->source_address : b->dest_address;
}

static int axdz_z_validate(uint32_t channel, const struct dma_config *cfg)
{
	if (channel >= AXDZ_Z_NUM_CHANNELS || cfg->head_block == NULL) {
		return -EINVAL;
	}
	if (channel == AXDZ_LITE_CHAN_TX && cfg->channel_direction != MEMORY_TO_PERIPHERAL) {
		LOG_ERR("channel 0 is TX: MEMORY_TO_PERIPHERAL");
		return -ENOTSUP;
	}
	if (channel == AXDZ_LITE_CHAN_RX && cfg->channel_direction != PERIPHERAL_TO_MEMORY) {
		LOG_ERR("channel 1 is RX: PERIPHERAL_TO_MEMORY");
		return -ENOTSUP;
	}
	for (const struct dma_block_config *b = cfg->head_block; b != NULL; b = b->next_block) {
		uint16_t adj = channel == AXDZ_LITE_CHAN_TX ? b->source_addr_adj : b->dest_addr_adj;

		if (adj != DMA_ADDR_ADJ_INCREMENT) {
			return -ENOTSUP;
		}
	}
	return 0;
}

/* the RX channel's DROP_NORES register; 0 without RX_DROP */
static uint32_t axdz_z_drop_hw(const struct axdz_z_data *data, uint32_t channel)
{
	if (!data->dev.rx_drop || channel != AXDZ_LITE_CHAN_RX) {
		return 0u;
	}
	return sys_read32(data->dev.base + AXDZ_LITE_CHAN_OFFSET(channel) +
			  AXDZ_LITE_CREG_DROP_NORES);
}

/* stop, drop what the channel still has, reset and configure it; the ISR
 * keeps off the channel meanwhile (cfg_busy) */
static int axdz_z_rebuild(const struct device *dev, uint32_t channel)
{
	const struct axdz_z_config *cfg = dev->config;
	struct axdz_z_data *data = dev->data;
	struct axdz_z_chan *c = &data->chan[channel];
	axdz_lite_cpl_t cpl;
	uint32_t st, k, drops;
	int rc;

	st = axdz_lite_state(&c->ch);
	if (st == AXDZ_LITE_QSTATE_RUNNING || st == AXDZ_LITE_QSTATE_STOPPING) {
		rc = axdz_lite_stop(&c->ch, AXDZ_Z_TIMEOUT_US);
		if (rc != AXDZ_OK && rc != AXDZ_E_FAULT) {
			LOG_ERR("channel %u: STOP: %d", channel, rc);
			return axdz_z_errno(rc);
		}
	}
	/* the reset clears DROP_NORES: kept in drop_base once it is accepted
	 * (a packet dropped between this read and the reset is not counted) */
	drops = axdz_z_drop_hw(data, channel);
	/* the client takes back its own buffers (as after an AXI DMA soft
	 * reset): completions and reclaimed entries are dropped */
	for (k = 0;; k++) {
		while (axdz_lite_poll(&c->ch, &cpl) == AXDZ_OK) {
		}
		rc = axdz_lite_reset(&c->ch, AXDZ_Z_TIMEOUT_US);
		if (rc != AXDZ_E_PENDING || k == 16u) {
			break;
		}
	}
	if (rc == AXDZ_E_PENDING) {
		/* DONE the channel struct cannot reach: take it over */
		rc = axdz_lite_adopt(&c->ch, AXDZ_Z_TIMEOUT_US);
	}
	if (rc != AXDZ_OK) {
		LOG_ERR("channel %u: RESET: %d", channel, rc);
		return axdz_z_errno(rc);
	}
	c->drop_base += drops;
	while (axdz_lite_reclaim(&c->ch, &cpl) == AXDZ_OK) {
	}
	rc = axdz_lite_configure(&c->ch, data->dev.ring ? cfg->rings[channel] : NULL,
				 axdz_z_chan_cfg(&data->dev, channel));
	if (rc != AXDZ_OK) {
		LOG_ERR("channel %u: CONFIGURE: %d", channel, rc);
		return axdz_z_errno(rc);
	}
	return 0;
}

static int axdz_z_config(const struct device *dev, uint32_t channel, struct dma_config *dma_cfg)
{
	struct axdz_z_data *data = dev->data;
	struct axdz_z_chan *c;
	k_spinlock_key_t key;
	bool rebuild;
	int ret;

	ret = axdz_z_validate(channel, dma_cfg);
	if (ret != 0) {
		return ret;
	}
	c = &data->chan[channel];

	key = k_spin_lock(&data->lock);
	rebuild = !c->configured || c->stop_req ||
		  axdz_lite_state(&c->ch) == AXDZ_LITE_QSTATE_FAULT;
	if (rebuild) {
		c->cfg_busy = true;
		c->configured = false;
		axdz_lite_irq_mask(&c->ch, 0u);
	}
	k_spin_unlock(&data->lock, key);

	if (rebuild) {
		ret = axdz_z_rebuild(dev, channel);
	}

	key = k_spin_lock(&data->lock);
	if (rebuild) {
		c->cfg_busy = false;
		if (ret == 0) {
			c->configured = true;
			c->stop_req = false;
			c->fault_reported = false;
			/* the reset returned IRQ_COAL to 1 completion, no age */
			axdz_lite_irq_coal(&c->ch, CONFIG_DMA_AXIDMAZERO_LITE_IRQ_COAL_COUNT,
					   CONFIG_DMA_AXIDMAZERO_LITE_IRQ_COAL_AGE_US);
			(void)axdz_lite_irq_ack(&c->ch);
			axdz_lite_irq_mask(&c->ch, AXDZ_LITE_IRQ_STATUS_COMPLETE_MASK |
						   AXDZ_LITE_IRQ_STATUS_FAULT_MASK);
		}
	}
	if (ret == 0) {
		/* the whole chain is checked first: a refused block queues nothing */
		uint32_t n = 0, len;

		for (const struct dma_block_config *b = dma_cfg->head_block; b != NULL && ret == 0;
		     b = b->next_block, n++) {
			ret = axdz_z_check(c, channel, axdz_z_block_addr(channel, b), b->block_size,
					   &len);
		}
		if (ret == 0 && n > axdz_lite_space(&c->ch)) {
			ret = -EBUSY;
		}
	}
	if (ret == 0) {
		c->cb = dma_cfg->dma_callback;
		c->user_data = dma_cfg->user_data;
		c->error_cb_dis = dma_cfg->error_callback_dis;
		/* complete_callback_en: every block (BLOCK, then COMPLETE for
		 * the last); otherwise the last only */
		for (const struct dma_block_config *b = dma_cfg->head_block; b != NULL && ret == 0;
		     b = b->next_block) {
			uint32_t cookie = b->next_block == NULL
						  ? AXDZ_Z_COOKIE_NOTIFY | AXDZ_Z_COOKIE_LAST
					  : dma_cfg->complete_callback_en ? AXDZ_Z_COOKIE_NOTIFY
									  : 0u;

			ret = axdz_z_submit(c, channel, axdz_z_block_addr(channel, b), b->block_size,
					    cookie);
		}
	}
	k_spin_unlock(&data->lock, key);
	return ret;
}

#ifdef CONFIG_DMA_64BIT
static int axdz_z_reload(const struct device *dev, uint32_t channel, uint64_t src, uint64_t dst,
			 size_t size)
#else
static int axdz_z_reload(const struct device *dev, uint32_t channel, uint32_t src, uint32_t dst,
			 size_t size)
#endif
{
	struct axdz_z_data *data = dev->data;
	k_spinlock_key_t key;
	int ret;

	if (channel >= AXDZ_Z_NUM_CHANNELS) {
		return -EINVAL;
	}
	key = k_spin_lock(&data->lock);
	if (!data->chan[channel].configured) {
		ret = -EINVAL;
	} else {
		/* a reload is a one-block list: always called back */
		ret = axdz_z_submit(&data->chan[channel], channel,
				    (uint64_t)(channel == AXDZ_LITE_CHAN_TX ? src : dst), size,
				    AXDZ_Z_COOKIE_NOTIFY | AXDZ_Z_COOKIE_LAST);
	}
	k_spin_unlock(&data->lock, key);
	return ret;
}

static int axdz_z_start(const struct device *dev, uint32_t channel)
{
	struct axdz_z_data *data = dev->data;
	struct axdz_z_chan *c;
	k_spinlock_key_t key;
	uint32_t st;
	int ret = 0;

	if (channel >= AXDZ_Z_NUM_CHANNELS) {
		return -EINVAL;
	}
	c = &data->chan[channel];
	key = k_spin_lock(&data->lock);
	if (!c->configured || c->stop_req) {
		ret = -EINVAL;
		goto out;
	}
	st = axdz_lite_state(&c->ch);
	if (st == AXDZ_LITE_QSTATE_CONFIGURED || st == AXDZ_LITE_QSTATE_QUIESCENT) {
		ret = axdz_z_errno(axdz_lite_enable(&c->ch));
	}
	if (ret == 0) {
		ret = axdz_z_errno(axdz_lite_doorbell(&c->ch));
	}
	if (ret == 0) {
		axdz_lite_irq_arm(&c->ch);
	}
out:
	k_spin_unlock(&data->lock, key);
	return ret;
}

static int axdz_z_stop(const struct device *dev, uint32_t channel)
{
	struct axdz_z_data *data = dev->data;
	struct axdz_z_chan *c;
	k_spinlock_key_t key;
	int rc;

	if (channel >= AXDZ_Z_NUM_CHANNELS) {
		return -EINVAL;
	}
	c = &data->chan[channel];
	key = k_spin_lock(&data->lock);
	c->stop_req = true;
	/* only the request: get_status() is busy until QUIESCENT */
	rc = axdz_lite_stop(&c->ch, 0u);
	k_spin_unlock(&data->lock, key);
	return rc == AXDZ_E_TIMEOUT || rc == AXDZ_E_FAULT || rc == AXDZ_E_STATE ? 0 : axdz_z_errno(rc);
}

static int axdz_z_get_status(const struct device *dev, uint32_t channel, struct dma_status *stat)
{
	struct axdz_z_data *data = dev->data;
	struct axdz_z_chan *c;
	k_spinlock_key_t key;
	uint32_t st, done, status, quiet;

	if (channel >= AXDZ_Z_NUM_CHANNELS) {
		return -EINVAL;
	}
	c = &data->chan[channel];
	memset(stat, 0, sizeof(*stat));
	stat->dir = channel == AXDZ_LITE_CHAN_TX ? MEMORY_TO_PERIPHERAL : PERIPHERAL_TO_MEMORY;
	key = k_spin_lock(&data->lock);
	st = axdz_lite_state(&c->ch);
	status = sys_read32(data->dev.base + AXDZ_LITE_CHAN_OFFSET(channel) + AXDZ_LITE_CREG_STATUS);
	done = sys_read32(data->dev.base + AXDZ_LITE_CHAN_OFFSET(channel) + AXDZ_LITE_CREG_DONE) &
	       AXDZ_LITE_DONE_SEQ_MASK;
	quiet = AXDZ_LITE_STATUS_MEM_QUIET_MASK |
		(channel == AXDZ_LITE_CHAN_TX ? AXDZ_LITE_STATUS_STREAM_QUIET_MASK : 0u);
	/* as the AXI DMA's: not idle and not halted. A faulted channel stays
	 * busy until its outstanding AXI work has retired, so a client that
	 * waits for !busy before taking its buffers back is safe */
	stat->busy = st == AXDZ_LITE_QSTATE_STOPPING ||
		     (st == AXDZ_LITE_QSTATE_RUNNING && axdz_lite_seq_diff(c->ch.posted, done) != 0) ||
		     (st == AXDZ_LITE_QSTATE_FAULT && (status & quiet) != quiet);
	stat->free = c->configured ? axdz_lite_space(&c->ch) : 0;
	k_spin_unlock(&data->lock, key);
	return 0;
}

static bool axdz_z_chan_filter(const struct device *dev, int channel, void *filter_param)
{
	const char *name = filter_param;

	ARG_UNUSED(dev);
	if (name == NULL) {
		return false;
	}
	return (strcmp(name, "tx") == 0 && channel == AXDZ_LITE_CHAN_TX) ||
	       (strcmp(name, "rx") == 0 && channel == AXDZ_LITE_CHAN_RX);
}

int dma_axidmazero_lite_last_result(const struct device *dev, uint32_t channel, uint32_t *bytes,
				    uint32_t *flags)
{
	struct axdz_z_data *data = dev->data;

	if (channel >= AXDZ_Z_NUM_CHANNELS) {
		return -EINVAL;
	}
	if (bytes != NULL) {
		*bytes = data->chan[channel].last_bytes;
	}
	if (flags != NULL) {
		*flags = data->chan[channel].last_flags;
	}
	return 0;
}

int dma_axidmazero_lite_rx_dropped(const struct device *dev, uint32_t *count)
{
	struct axdz_z_data *data = dev->data;
	struct axdz_z_chan *c = &data->chan[AXDZ_LITE_CHAN_RX];
	k_spinlock_key_t key;

	if (count == NULL) {
		return -EINVAL;
	}
	if (!data->dev.rx_drop) {
		return -ENOTSUP;
	}
	key = k_spin_lock(&data->lock);
	/* during a rebuild the register may be cleared before drop_base has it */
	if (!c->cfg_busy) {
		c->drop_last = c->drop_base + axdz_z_drop_hw(data, AXDZ_LITE_CHAN_RX);
	}
	*count = c->drop_last;
	k_spin_unlock(&data->lock, key);
	return 0;
}

/* MEM_QUIET on a faulted channel: every AXI transaction it had offered has
 * retired, so DONE moves no more (no interrupt cause marks it) */
static void axdz_z_fault_quiet(const struct axdz_z_data *data, uint32_t channel)
{
	mem_addr_t status = data->dev.base + AXDZ_LITE_CHAN_OFFSET(channel) + AXDZ_LITE_CREG_STATUS;

	for (uint32_t us = 0; us < AXDZ_Z_FAULT_QUIET_US; us++) {
		if ((sys_read32(status) & AXDZ_LITE_STATUS_MEM_QUIET_MASK) != 0u) {
			return;
		}
		k_busy_wait(1);
	}
	LOG_ERR("channel %u: no MEM_QUIET %u us after its fault", channel, AXDZ_Z_FAULT_QUIET_US);
}

/* completions in order, one callback each, the lock dropped around it (a
 * callback may queue the next buffer); then ack, arm, and a fault once.
 * A result write offered before the fault may still land and advance DONE
 * (docs/abi_lite.md section 13): the fault waits for MEM_QUIET and the
 * completions up to DONE, and nothing is called back after its -EIO. */
static void axdz_z_service(const struct device *dev, uint32_t channel)
{
	struct axdz_z_data *data = dev->data;
	struct axdz_z_chan *c = &data->chan[channel];
	axdz_lite_cpl_t cpl;
	k_spinlock_key_t key;
	dma_callback_t cb = NULL;
	void *user_data = NULL;
	bool report_fault = false, quiet = false, wait_quiet;
	int rc;

	do {
		for (;;) {
			bool notify;

			key = k_spin_lock(&data->lock);
			if (!c->configured || c->cfg_busy) {
				(void)axdz_lite_irq_ack(&c->ch);
				k_spin_unlock(&data->lock, key);
				return;
			}
			rc = axdz_lite_poll(&c->ch, &cpl);
			notify = rc == AXDZ_OK && !c->fault_reported && c->cb != NULL;
			if (notify) {
				c->last_bytes = cpl.bytes;
				c->last_flags = axdz_z_flags(cpl.flags);
				cb = c->cb;
				user_data = c->user_data;
			}
			k_spin_unlock(&data->lock, key);
			if (rc != AXDZ_OK) {
				break;
			}
			if (!notify) {
				continue;
			}
#ifdef CONFIG_DMA_AXIDMAZERO_LITE_MANUAL_CACHE_COHERENCY
			if (channel == AXDZ_LITE_CHAN_RX && cpl.bytes != 0u) {
				sys_cache_data_invd_range((void *)(uintptr_t)cpl.addr, cpl.bytes);
			}
#endif
			/* a flagged packet always; a good one if its block asked */
			if (cpl.flags != 0u) {
				cb(dev, user_data, channel, -EBADMSG);
			} else if ((cpl.cookie & AXDZ_Z_COOKIE_NOTIFY) != 0u) {
				cb(dev, user_data, channel,
				   (cpl.cookie & AXDZ_Z_COOKIE_LAST) != 0u ? DMA_STATUS_COMPLETE
									   : DMA_STATUS_BLOCK);
			}
		}

		wait_quiet = false;
		key = k_spin_lock(&data->lock);
		if (c->configured && !c->cfg_busy) {
			(void)axdz_lite_irq_ack(&c->ch);
			axdz_lite_irq_arm(&c->ch);
			if (axdz_lite_state(&c->ch) == AXDZ_LITE_QSTATE_FAULT && !c->fault_reported) {
				if (!quiet) {
					/* then the completions again, up to the last DONE */
					wait_quiet = true;
				} else {
					axdz_lite_error_t err;

					axdz_lite_error(&c->ch, &err);
					LOG_ERR("channel %u fault: class %#x resp %u seq %u", channel,
						err.cls, err.resp, err.seq);
					c->fault_reported = true;
					report_fault = !c->error_cb_dis;
					cb = c->cb;
					user_data = c->user_data;
				}
			}
		}
		k_spin_unlock(&data->lock, key);
		if (wait_quiet) {
			axdz_z_fault_quiet(data, channel);
			quiet = true;
		}
	} while (wait_quiet);
	if (report_fault && cb != NULL) {
		cb(dev, user_data, channel, -EIO);
	}
}

static void axdz_z_isr(const struct device *dev)
{
	struct axdz_z_data *data = dev->data;
	uint32_t pending = axdz_lite_irq_pending(&data->dev);

	if (pending & AXDZ_LITE_IRQ_PENDING_TX_MASK) {
		axdz_z_service(dev, AXDZ_LITE_CHAN_TX);
	}
	if (pending & AXDZ_LITE_IRQ_PENDING_RX_MASK) {
		axdz_z_service(dev, AXDZ_LITE_CHAN_RX);
	}
}

static int axdz_z_init(const struct device *dev)
{
	const struct axdz_z_config *cfg = dev->config;
	struct axdz_z_data *data = dev->data;
	int rc;

	rc = axdz_lite_probe(&data->dev, cfg->base);
	if (rc != AXDZ_OK) {
		LOG_ERR("no lite core at %#lx: %d", (unsigned long)cfg->base, rc);
		return -ENODEV;
	}
	if (data->dev.ring && axdz_lite_ring_bytes(&data->dev) > AXDZ_Z_RING_BYTES) {
		LOG_ERR("rings need %u bytes, DMA_AXIDMAZERO_LITE_RING_BYTES is %u",
			axdz_lite_ring_bytes(&data->dev), AXDZ_Z_RING_BYTES);
		return -ENOMEM;
	}
	/* the ring tier takes a channel's window from its ring: keep both in
	 * window 0 with the buffers (a 64-bit target may place RAM higher) */
	for (uint32_t i = 0; data->dev.ring && i < AXDZ_Z_NUM_CHANNELS; i++) {
		uint64_t r = AXDZ_VIRT_TO_DMA(cfg->rings[i]);

		if (r > (uint64_t)UINT32_MAX - (AXDZ_Z_RING_BYTES - 1u)) {
			LOG_ERR("channel %u ring at 0x%08x%08x: not in the low 4 GiB", i,
				(uint32_t)(r >> 32), (uint32_t)r);
			return -EINVAL;
		}
	}
#ifdef CONFIG_DMA_AXIDMAZERO_LITE_MANUAL_CACHE_COHERENCY
	/* cleaning one slot must not write back a neighbour the core owns */
	if (data->dev.ring && !cfg->rings_in_region &&
	    (1u << data->dev.stride_log2) < sys_cache_data_line_size_get()) {
		LOG_ERR("%u-byte ring slots share cache lines: give the node an uncached "
			"memory-region",
			1u << data->dev.stride_log2);
		return -EINVAL;
	}
#endif
	for (uint32_t i = 0; i < AXDZ_Z_NUM_CHANNELS; i++) {
		struct axdz_z_chan *c = &data->chan[i];

		(void)axdz_lite_chan_init(&c->ch, &data->dev, i);
		/* a boot loader or an earlier image may have left it running */
		rc = axdz_lite_adopt(&c->ch, AXDZ_Z_TIMEOUT_US);
		if (rc != AXDZ_OK) {
			LOG_ERR("channel %u: adopt: %d", i, rc);
			return -EIO;
		}
		axdz_lite_irq_mask(&c->ch, 0u);
		(void)axdz_lite_irq_ack(&c->ch);
	}
	axdz_lite_irq_global(&data->dev, 1);
	cfg->irq_configure();
	LOG_INF("lite core %s tier, version %#x, %u TX slots, RX cap %u",
		data->dev.ring ? "ring" : "direct", data->dev.version, data->dev.tx_slots,
		data->dev.rx_cap_max);
	return 0;
}

static DEVICE_API(dma, axdz_z_api) = {
	.config = axdz_z_config,
	.reload = axdz_z_reload,
	.start = axdz_z_start,
	.stop = axdz_z_stop,
	.get_status = axdz_z_get_status,
	.chan_filter = axdz_z_chan_filter,
};

/* rings in the instance's memory-region when it has one (e.g. uncached) */
#define AXDZ_Z_RING_SECTION(inst)                                                                  \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, memory_region),                                    \
		    (Z_GENERIC_SECTION(                                                            \
			    LINKER_DT_NODE_REGION_NAME(DT_INST_PHANDLE(inst, memory_region)))),    \
		    ())

#define AXDZ_Z_INIT(inst)                                                                          \
	BUILD_ASSERT(DT_INST_PROP_OR(inst, dma_channels, 2) == AXDZ_Z_NUM_CHANNELS,                \
		     "axidmaZero lite has two channels");                                          \
	static uint8_t axdz_z_rings_##inst[AXDZ_Z_NUM_CHANNELS][AXDZ_Z_RING_BYTES]                 \
		AXDZ_Z_RING_SECTION(inst) __aligned(AXDZ_Z_RING_BYTES);                            \
	static void axdz_z_irq_configure_##inst(void)                                              \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(inst), DT_INST_IRQ(inst, priority), axdz_z_isr,           \
			    DEVICE_DT_INST_GET(inst), 0);                                          \
		irq_enable(DT_INST_IRQN(inst));                                                    \
	}                                                                                          \
	static const struct axdz_z_config axdz_z_config_##inst = {                                 \
		.base = DT_INST_REG_ADDR(inst),                                                    \
		.rings = {axdz_z_rings_##inst[0], axdz_z_rings_##inst[1]},                         \
		.rings_in_region = DT_INST_NODE_HAS_PROP(inst, memory_region),                     \
		.irq_configure = axdz_z_irq_configure_##inst,                                      \
	};                                                                                         \
	static ATOMIC_DEFINE(axdz_z_atomic_##inst, AXDZ_Z_NUM_CHANNELS);                          \
	static struct axdz_z_data axdz_z_data_##inst = {                                           \
		.ctx = {.magic = DMA_MAGIC,                                                        \
			.dma_channels = AXDZ_Z_NUM_CHANNELS,                                       \
			.atomic = axdz_z_atomic_##inst},                                           \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(inst, axdz_z_init, NULL, &axdz_z_data_##inst, &axdz_z_config_##inst, \
			      POST_KERNEL, CONFIG_DMA_INIT_PRIORITY, &axdz_z_api);

DT_INST_FOREACH_STATUS_OKAY(AXDZ_Z_INIT)
