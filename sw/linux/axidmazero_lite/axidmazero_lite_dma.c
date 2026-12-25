// SPDX-License-Identifier: GPL-2.0-only OR Apache-2.0
/*
 * axidmaZero - lite core dmaengine provider
 * Author: Leonardo Capossio - bard0 design - hello@bard0.com
 * Copyright (c) 2026 Leonardo Capossio
 *
 * A slave dmaengine provider on the bare-metal lite driver
 * (axidmazero_lite.c, built in through axidmazero_lite_core.c), shaped for
 * the clients of xilinx_dma's AXI DMA (emacZero's netdev):
 *
 *   channel 0 TX (DMA_MEM_TO_DEV), channel 1 RX (DMA_DEV_TO_MEM); a client
 *   names them "tx" and "rx" through dmas = <&dma 0>, <&dma 1>.
 *   One descriptor is one packet (TX) or one buffer (RX): prep_slave_sg
 *   takes a single segment (the core has no gather), 4-byte aligned, TX
 *   1..MAX_LEN bytes, RX a multiple of 4 up to RX_CAP_MAX.
 *   Completions run in a tasklet, in order, through callback_result:
 *   residue = requested length - bytes, so an RX client gets the frame
 *   length. result DMA_TRANS_NOERROR, DMA_TRANS_ABORTED for a bad,
 *   truncated or aborted packet (the channel keeps running),
 *   DMA_TRANS_READ_FAILED or DMA_TRANS_WRITE_FAILED for every descriptor
 *   on a channel that faulted, including ones submitted later; prep fails
 *   until terminate_all(). If the faulted channel cannot be reset, the
 *   hardware may still own its buffers: no descriptor completes, and
 *   terminate_all() returns -EIO until a reset succeeds.
 *   terminate_all() stops and resets the channel, drops every descriptor
 *   without a callback and leaves the channel running and empty.
 *
 * One interrupt line serves both channels. The rings are coherent memory;
 * buffers are the client's to map. Device addresses are 32 bits.
 */

#include <linux/bitfield.h>
#include <linux/dmaengine.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_dma.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/version.h>

#include "axidmazero_lite.h"

#define AXDZ_L_NUM_CHANS  2
#define AXDZ_L_TIMEOUT_US 5000
#define AXDZ_L_IRQ_COUNT  16
#define AXDZ_L_IRQ_AGE_US 10

/*
 * Completion interrupt moderation (IRQ_COAL, both channels): an interrupt
 * after irq_count completions, or irq_age_us microseconds after the first
 * one, whichever comes first (each 0..255; count 0 acts as 1, age 0
 * interrupts at the first completion). One interrupt per packet costs a
 * core at line rate in both directions; the age bounds the added latency.
 */
static unsigned int irq_count = AXDZ_L_IRQ_COUNT;
module_param(irq_count, uint, 0444);
MODULE_PARM_DESC(irq_count, "completions per interrupt, 0..255 (default " __stringify(AXDZ_L_IRQ_COUNT) ")");
static unsigned int irq_age_us = AXDZ_L_IRQ_AGE_US;
module_param(irq_age_us, uint, 0444);
MODULE_PARM_DESC(irq_age_us, "max microseconds from a completion to its interrupt, 0..255 (default "
		 __stringify(AXDZ_L_IRQ_AGE_US) ")");

struct axdz_l_desc {
	struct dma_async_tx_descriptor tx;
	struct list_head node;
	dma_addr_t addr;
	u32 len;                         /* posted: RX rounded down to words */
	u32 req;                         /* requested, for the residue */
	struct dmaengine_result res;
};

struct axdz_l_chan {
	struct dma_chan chan;
	struct axdz_l_dev *ad;
	axdz_lite_chan_t lc;
	spinlock_t lock;                 /* lc and the lists */
	struct list_head submitted;      /* tx_submit()ted, not on hardware */
	struct list_head active;         /* on hardware, in completion order */
	struct list_head done;           /* completed, callbacks pending */
	void *ring;
	dma_addr_t ring_dma;
	bool running;                    /* resources allocated, configured */
	bool failed;                     /* faulted: nothing new until terminate */
	bool wedged;                     /* reset failed: hardware may own buffers */
	bool removed;                    /* unbound: no hardware access, no tasklet */
	struct tasklet_struct tasklet;
};

struct axdz_l_dev {
	struct dma_device dd;
	struct device *dev;
	void __iomem *base;
	int irq;
	axdz_lite_dev_t lite;
	struct axdz_l_chan ch[AXDZ_L_NUM_CHANS];
};

static struct axdz_l_chan *to_ac(struct dma_chan *chan)
{
	return container_of(chan, struct axdz_l_chan, chan);
}

static struct axdz_l_desc *to_ad(struct dma_async_tx_descriptor *tx)
{
	return container_of(tx, struct axdz_l_desc, tx);
}

static bool axdz_l_is_rx(const struct axdz_l_chan *c)
{
	return c->lc.index == AXDZ_LITE_CHAN_RX;
}

/* --- descriptors ------------------------------------------------------ */

static void axdz_l_fail(struct axdz_l_chan *c, struct axdz_l_desc *d);

static dma_cookie_t axdz_l_tx_submit(struct dma_async_tx_descriptor *tx)
{
	struct axdz_l_chan *c = to_ac(tx->chan);
	unsigned long flags;
	dma_cookie_t cookie;

	spin_lock_irqsave(&c->lock, flags);
	cookie = c->chan.cookie + 1;
	if (cookie < DMA_MIN_COOKIE)
		cookie = DMA_MIN_COOKIE;
	tx->cookie = c->chan.cookie = cookie;
	list_add_tail(&to_ad(tx)->node, &c->submitted);
	if (c->failed && !c->wedged) {
		/* prepared before the fault: fails in order behind the others */
		axdz_l_fail(c, to_ad(tx));
		if (!c->removed)             /* after remove(): freed at release */
			tasklet_schedule(&c->tasklet);
	}
	spin_unlock_irqrestore(&c->lock, flags);
	return cookie;
}

static struct dma_async_tx_descriptor *
axdz_l_prep_slave_sg(struct dma_chan *chan, struct scatterlist *sgl, unsigned int sg_len,
		     enum dma_transfer_direction dir, unsigned long flags, void *context)
{
	struct axdz_l_chan *c = to_ac(chan);
	const axdz_lite_dev_t *lite = &c->ad->lite;
	struct axdz_l_desc *d;
	dma_addr_t addr;
	u32 len, req;

	if (sg_len != 1 || dir != (axdz_l_is_rx(c) ? DMA_DEV_TO_MEM : DMA_MEM_TO_DEV))
		return NULL;
	if (READ_ONCE(c->failed))
		return NULL;
	addr = sg_dma_address(sgl);
	req = len = sg_dma_len(sgl);
	if (axdz_l_is_rx(c))
		len &= ~3u;              /* RX capacity: whole words */
	if ((addr & 3) || (u64)addr + ALIGN(len, 4) > BIT_ULL(32) || len == 0 ||
	    len > (axdz_l_is_rx(c) ? lite->rx_cap_max : lite->max_len)) {
		dev_dbg(c->ad->dev, "chan %u: unsupported buffer %pad + %u\n", c->lc.index, &addr, len);
		return NULL;
	}
	d = kzalloc(sizeof(*d), GFP_NOWAIT);
	if (!d)
		return NULL;
	dma_async_tx_descriptor_init(&d->tx, chan);
	d->tx.flags = flags;
	d->tx.tx_submit = axdz_l_tx_submit;
	d->addr = addr;
	d->len = len;
	d->req = req;
	INIT_LIST_HEAD(&d->node);
	return &d->tx;
}

static void axdz_l_free_list(struct list_head *list)
{
	struct axdz_l_desc *d, *n;

	list_for_each_entry_safe(d, n, list, node) {
		list_del(&d->node);
		kfree(d);
	}
}

/* --- hardware --------------------------------------------------------- */

/* submitted -> hardware while there is space; lock held */
static void axdz_l_push(struct axdz_l_chan *c)
{
	struct axdz_l_desc *d, *n;
	bool any = false;

	if (!c->running || c->failed)
		return;
	list_for_each_entry_safe(d, n, &c->submitted, node) {
		int rc;

		if (axdz_lite_space(&c->lc) == 0)
			break;
		rc = axdz_lite_submit_dma(&c->lc, d->addr, d->len, 0, 0);
		if (rc != AXDZ_OK) {
			dev_err(c->ad->dev, "chan %u: submit: %d\n", c->lc.index, rc);
			break;
		}
		list_move_tail(&d->node, &c->active);
		any = true;
	}
	if (any) {
		int rc = axdz_lite_doorbell(&c->lc);

		if (rc != AXDZ_OK)
			dev_err(c->ad->dev, "chan %u: doorbell: %d\n", c->lc.index, rc);
	}
}

/* DISABLED -> RUNNING with interrupts on; lock held or channel unused */
static int axdz_l_start(struct axdz_l_chan *c)
{
	int rc;

	rc = axdz_lite_configure_dma(&c->lc, c->ring, c->ring_dma, 0);
	if (rc == AXDZ_OK)
		rc = axdz_lite_enable(&c->lc);
	if (rc != AXDZ_OK) {
		dev_err(c->ad->dev, "chan %u: configure/enable: %d\n", c->lc.index, rc);
		return -EIO;
	}
	/* a channel RESET returns IRQ_COAL to one interrupt per completion */
	axdz_lite_irq_coal(&c->lc, min(irq_count, 255u), min(irq_age_us, 255u));
	(void)axdz_lite_irq_ack(&c->lc);
	axdz_lite_irq_mask(&c->lc, AXDZ_LITE_IRQ_STATUS_COMPLETE_MASK | AXDZ_LITE_IRQ_STATUS_FAULT_MASK);
	axdz_lite_irq_arm(&c->lc);
	return 0;
}

/*
 * Stop and reset the channel (DISABLED); completions not yet consumed and
 * reclaimed entries are dropped: the caller owns every descriptor still
 * listed. Lock held.
 */
static int axdz_l_halt(struct axdz_l_chan *c)
{
	axdz_lite_cpl_t cpl;
	unsigned int k;
	u32 st;
	int rc;

	axdz_lite_irq_mask(&c->lc, 0);
	st = axdz_lite_state(&c->lc);
	if (st == AXDZ_LITE_QSTATE_RUNNING || st == AXDZ_LITE_QSTATE_STOPPING) {
		rc = axdz_lite_stop(&c->lc, AXDZ_L_TIMEOUT_US);
		if (rc != AXDZ_OK && rc != AXDZ_E_FAULT)
			dev_warn(c->ad->dev, "chan %u: stop: %d\n", c->lc.index, rc);
	}
	for (k = 0;; k++) {
		while (axdz_lite_poll(&c->lc, &cpl) == AXDZ_OK)
			;
		rc = axdz_lite_reset(&c->lc, AXDZ_L_TIMEOUT_US);
		if (rc != AXDZ_E_PENDING || k == 16)
			break;
	}
	if (rc != AXDZ_OK)
		rc = axdz_lite_adopt(&c->lc, AXDZ_L_TIMEOUT_US);
	while (axdz_lite_reclaim(&c->lc, &cpl) == AXDZ_OK)
		;
	(void)axdz_lite_irq_ack(&c->lc);
	if (rc != AXDZ_OK) {
		dev_err(c->ad->dev, "chan %u: reset: %d\n", c->lc.index, rc);
		return -EIO;
	}
	return 0;
}

/* --- completion ------------------------------------------------------- */

static void axdz_l_complete(struct axdz_l_chan *c, struct axdz_l_desc *d, enum dmaengine_tx_result r,
			    u32 bytes)
{
	d->res.result = r;
	d->res.residue = d->req - min(bytes, d->req);
	c->chan.completed_cookie = d->tx.cookie;
	d->tx.cookie = 0;
	list_move_tail(&d->node, &c->done);
}

/* a descriptor on a faulted, reset channel; lock held */
static void axdz_l_fail(struct axdz_l_chan *c, struct axdz_l_desc *d)
{
	axdz_l_complete(c, d, axdz_l_is_rx(c) ? DMA_TRANS_WRITE_FAILED : DMA_TRANS_READ_FAILED, 0);
}

static void axdz_l_tasklet(struct tasklet_struct *t)
{
	struct axdz_l_chan *c = from_tasklet(c, t, tasklet);
	struct axdz_l_desc *d, *n;
	axdz_lite_cpl_t cpl;
	unsigned long flags;
	LIST_HEAD(done);

	spin_lock_irqsave(&c->lock, flags);
	if (c->running && !c->failed) {
		while (!list_empty(&c->active) && axdz_lite_poll(&c->lc, &cpl) == AXDZ_OK) {
			d = list_first_entry(&c->active, struct axdz_l_desc, node);
			axdz_l_complete(c, d, cpl.flags ? DMA_TRANS_ABORTED : DMA_TRANS_NOERROR, cpl.bytes);
		}
		if (axdz_lite_state(&c->lc) == AXDZ_LITE_QSTATE_FAULT) {
			axdz_lite_error_t err;

			axdz_lite_error(&c->lc, &err);
			dev_err(c->ad->dev, "chan %u fault: class %#x resp %u seq %u\n", c->lc.index,
				err.cls, err.resp, err.seq);
			c->failed = true;
			/* quiet and reset before any buffer goes back */
			if (axdz_l_halt(c) == 0) {
				list_for_each_entry_safe(d, n, &c->active, node)
					axdz_l_fail(c, d);
				list_for_each_entry_safe(d, n, &c->submitted, node)
					axdz_l_fail(c, d);
			} else {
				c->wedged = true;
				dev_err(c->ad->dev, "chan %u: not reset, buffers kept\n", c->lc.index);
			}
		} else {
			axdz_l_push(c);
			axdz_lite_irq_arm(&c->lc);
		}
	}
	list_splice_tail_init(&c->done, &done);
	spin_unlock_irqrestore(&c->lock, flags);

	list_for_each_entry_safe(d, n, &done, node) {
		struct dma_async_tx_descriptor *tx = &d->tx;

		list_del(&d->node);
		if (tx->callback_result)
			tx->callback_result(tx->callback_param, &d->res);
		else if (tx->callback)
			tx->callback(tx->callback_param);
		kfree(d);
	}
}

static irqreturn_t axdz_l_irq(int irq, void *data)
{
	struct axdz_l_dev *ad = data;
	u32 pending = axdz_lite_irq_pending(&ad->lite);
	unsigned int i;

	if (!pending)
		return IRQ_NONE;
	/* ack drops the line; the tasklet polls and then arms, which raises
	 * COMPLETE again at once for anything that landed meanwhile */
	for (i = 0; i < AXDZ_L_NUM_CHANS; i++) {
		if (pending & BIT(i)) {
			(void)axdz_lite_irq_ack(&ad->ch[i].lc);
			tasklet_schedule(&ad->ch[i].tasklet);
		}
	}
	return IRQ_HANDLED;
}

/* --- dmaengine callbacks ---------------------------------------------- */

static void axdz_l_issue_pending(struct dma_chan *chan)
{
	struct axdz_l_chan *c = to_ac(chan);
	unsigned long flags;

	spin_lock_irqsave(&c->lock, flags);
	axdz_l_push(c);
	spin_unlock_irqrestore(&c->lock, flags);
}

static enum dma_status axdz_l_tx_status(struct dma_chan *chan, dma_cookie_t cookie,
					struct dma_tx_state *state)
{
	struct axdz_l_chan *c = to_ac(chan);
	struct axdz_l_desc *d;
	unsigned long flags;
	enum dma_status ret;
	u32 residue = 0;

	spin_lock_irqsave(&c->lock, flags);
	ret = dma_async_is_complete(cookie, chan->completed_cookie, chan->cookie);
	if (ret != DMA_COMPLETE) {
		/* descriptor granularity: an unfinished one has it all left */
		list_for_each_entry(d, &c->active, node)
			if (d->tx.cookie == cookie)
				residue = d->req;
		list_for_each_entry(d, &c->submitted, node)
			if (d->tx.cookie == cookie)
				residue = d->req;
		if (c->failed)
			ret = DMA_ERROR;
	}
	if (state) {
		state->last = chan->completed_cookie;
		state->used = chan->cookie;
		state->residue = residue;
	}
	spin_unlock_irqrestore(&c->lock, flags);
	return ret;
}

static int axdz_l_slave_config(struct dma_chan *chan, struct dma_slave_config *cfg)
{
	/* a stream endpoint: no device address, widths or bursts to set */
	return 0;
}

static int axdz_l_terminate_all(struct dma_chan *chan)
{
	struct axdz_l_chan *c = to_ac(chan);
	unsigned long flags;
	LIST_HEAD(drop);
	int ret = 0;

	spin_lock_irqsave(&c->lock, flags);
	if (c->running) {
		ret = axdz_l_halt(c);
		c->wedged = ret != 0;
		if (ret == 0 && !c->removed)
			ret = axdz_l_start(c);
	} else if (c->wedged) {
		ret = -EIO;                  /* an earlier halt failed (fault or remove) */
	}
	/* on -EIO the client must keep its buffers: the core may own them */
	c->failed = ret != 0 || c->removed;
	list_splice_tail_init(&c->active, &drop);
	list_splice_tail_init(&c->submitted, &drop);
	list_splice_tail_init(&c->done, &drop);
	spin_unlock_irqrestore(&c->lock, flags);
	axdz_l_free_list(&drop);
	return ret;
}

static void axdz_l_synchronize(struct dma_chan *chan)
{
	tasklet_kill(&to_ac(chan)->tasklet);
}

static int axdz_l_alloc_chan_resources(struct dma_chan *chan)
{
	struct axdz_l_chan *c = to_ac(chan);
	struct axdz_l_dev *ad = c->ad;
	u32 bytes = axdz_lite_ring_bytes(&ad->lite);
	unsigned long flags;
	int ret;

	if (READ_ONCE(c->removed))
		return -ENODEV;
	if (bytes) {
		/* coherent allocations are aligned to their power-of-two size */
		c->ring = dma_alloc_coherent(ad->dev, bytes, &c->ring_dma, GFP_KERNEL);
		if (!c->ring)
			return -ENOMEM;
	}
	spin_lock_irqsave(&c->lock, flags);
	c->chan.cookie = DMA_MIN_COOKIE;
	c->chan.completed_cookie = DMA_MIN_COOKIE;
	if (c->removed)                  /* remove() ran since the check above */
		ret = -ENODEV;
	else
		ret = axdz_lite_adopt(&c->lc, AXDZ_L_TIMEOUT_US) == AXDZ_OK ? axdz_l_start(c) : -EIO;
	c->running = ret == 0;
	c->failed = false;
	c->wedged = false;
	spin_unlock_irqrestore(&c->lock, flags);
	if (ret && c->ring) {
		dma_free_coherent(ad->dev, bytes, c->ring, c->ring_dma);
		c->ring = NULL;
	}
	return ret ? ret : 1;
}

static void axdz_l_free_chan_resources(struct dma_chan *chan)
{
	struct axdz_l_chan *c = to_ac(chan);
	struct axdz_l_dev *ad = c->ad;
	unsigned long flags;
	bool quiet;
	LIST_HEAD(drop);

	spin_lock_irqsave(&c->lock, flags);
	/* remove() may have halted it already, or failed to */
	if (c->running)
		c->wedged = axdz_l_halt(c) != 0;
	quiet = !c->wedged;
	c->running = false;
	list_splice_tail_init(&c->active, &drop);
	list_splice_tail_init(&c->submitted, &drop);
	list_splice_tail_init(&c->done, &drop);
	spin_unlock_irqrestore(&c->lock, flags);
	tasklet_kill(&c->tasklet);
	axdz_l_free_list(&drop);
	if (c->ring) {
		/* a channel that would not reset may still fetch from its ring */
		if (quiet)
			dma_free_coherent(ad->dev, axdz_lite_ring_bytes(&ad->lite), c->ring,
					  c->ring_dma);
		else
			dev_err(ad->dev, "chan %u: not reset, ring leaked\n", c->lc.index);
		c->ring = NULL;
	}
}

/* --- probe ------------------------------------------------------------ */

/* the last reference to the dmaengine device is gone (after unregister) */
static void axdz_l_release(struct dma_device *dd)
{
	kfree(container_of(dd, struct axdz_l_dev, dd));
}

/*
 * Before the device is unregistered (remove, or a probe failure after
 * registration): the IRQ freed (which waits for a running handler), each
 * channel marked removed (nothing schedules its tasklet any more) and
 * halted, the tasklet joined. From here on no path touches the hardware:
 * running is false and alloc is refused.
 */
static void axdz_l_shutdown(struct axdz_l_dev *ad)
{
	unsigned int i;

	axdz_lite_irq_global(&ad->lite, 0);
	devm_free_irq(ad->dev, ad->irq, ad);
	for (i = 0; i < AXDZ_L_NUM_CHANS; i++) {
		struct axdz_l_chan *c = &ad->ch[i];
		unsigned long flags;

		spin_lock_irqsave(&c->lock, flags);
		c->removed = true;
		if (c->running && axdz_l_halt(c) != 0)
			c->wedged = true;    /* terminate fails, release leaks the ring */
		c->running = false;
		c->failed = true;            /* prep refuses */
		spin_unlock_irqrestore(&c->lock, flags);
		tasklet_kill(&c->tasklet);
	}
}

static int axdz_l_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct axdz_l_dev *ad;
	enum dma_slave_buswidth stream_width;
	unsigned int i;
	u32 bus_info;
	int irq, ret;

	/* not devm: a client may hold a channel past unbind; freed by
	 * axdz_l_release() once the last reference goes */
	ad = kzalloc(sizeof(*ad), GFP_KERNEL);
	if (!ad)
		return -ENOMEM;
	ad->dev = dev;
	ad->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(ad->base)) {
		ret = PTR_ERR(ad->base);
		goto err_free;
	}
	irq = platform_get_irq(pdev, 0);
	if (irq < 0) {
		ret = irq;
		goto err_free;
	}
	ad->irq = irq;
	ret = axdz_lite_probe(&ad->lite, (uintptr_t)ad->base);
	if (ret != AXDZ_OK) {
		ret = dev_err_probe(dev, -ENODEV, "no lite core: %d\n", ret);
		goto err_free;
	}
	/* every buffer and ring below 4 GiB: window 0 on an ADDR_HI build */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		goto err_free;

	dma_cap_set(DMA_SLAVE, ad->dd.cap_mask);
	dma_cap_set(DMA_PRIVATE, ad->dd.cap_mask);
	INIT_LIST_HEAD(&ad->dd.channels);
	for (i = 0; i < AXDZ_L_NUM_CHANS; i++) {
		struct axdz_l_chan *c = &ad->ch[i];

		c->ad = ad;
		(void)axdz_lite_chan_init(&c->lc, &ad->lite, i);
		/* a boot loader or an earlier driver may have left it running */
		ret = axdz_lite_adopt(&c->lc, AXDZ_L_TIMEOUT_US);
		if (ret != AXDZ_OK) {
			ret = dev_err_probe(dev, -EIO, "chan %u: adopt: %d\n", i, ret);
			goto err_free;
		}
		axdz_lite_irq_mask(&c->lc, 0);
		(void)axdz_lite_irq_ack(&c->lc);
		spin_lock_init(&c->lock);
		INIT_LIST_HEAD(&c->submitted);
		INIT_LIST_HEAD(&c->active);
		INIT_LIST_HEAD(&c->done);
		tasklet_setup(&c->tasklet, axdz_l_tasklet);
		c->chan.device = &ad->dd;
		list_add_tail(&c->chan.device_node, &ad->dd.channels);
	}

	bus_info = readl(ad->base + AXDZ_LITE_REG_BUS_INFO);
	stream_width = FIELD_GET(AXDZ_LITE_BUS_INFO_ST_BYTES_LOG2_MASK, bus_info) == 2
		       ? DMA_SLAVE_BUSWIDTH_4_BYTES : DMA_SLAVE_BUSWIDTH_1_BYTE;
	ad->dd.dev = dev;
	ad->dd.directions = BIT(DMA_MEM_TO_DEV) | BIT(DMA_DEV_TO_MEM);
	ad->dd.src_addr_widths = BIT(stream_width);
	ad->dd.dst_addr_widths = BIT(stream_width);
	ad->dd.residue_granularity = DMA_RESIDUE_GRANULARITY_DESCRIPTOR;
	ad->dd.max_sg_burst = 1;
	ad->dd.device_alloc_chan_resources = axdz_l_alloc_chan_resources;
	ad->dd.device_free_chan_resources = axdz_l_free_chan_resources;
	ad->dd.device_prep_slave_sg = axdz_l_prep_slave_sg;
	ad->dd.device_config = axdz_l_slave_config;
	ad->dd.device_terminate_all = axdz_l_terminate_all;
	ad->dd.device_synchronize = axdz_l_synchronize;
	ad->dd.device_tx_status = axdz_l_tx_status;
	ad->dd.device_issue_pending = axdz_l_issue_pending;
	ad->dd.device_release = axdz_l_release;

	ret = devm_request_irq(dev, irq, axdz_l_irq, 0, dev_name(dev), ad);
	if (ret)
		goto err_free;
	axdz_lite_irq_global(&ad->lite, 1);

	ret = dma_async_device_register(&ad->dd);
	if (ret) {
		axdz_l_shutdown(ad);
		goto err_free;
	}
	ret = of_dma_controller_register(dev->of_node, of_dma_xlate_by_chan_id, &ad->dd);
	if (ret) {
		axdz_l_shutdown(ad);
		dma_async_device_unregister(&ad->dd);    /* frees ad through release */
		return ret;
	}
	platform_set_drvdata(pdev, ad);
	dev_info(dev, "lite core, %s tier, version %#x, MAX_LEN %u, RX cap %u\n",
		 ad->lite.ring ? "ring" : "direct", ad->lite.version, ad->lite.max_len,
		 ad->lite.rx_cap_max);
	return 0;

err_free:
	kfree(ad);
	return ret;
}

/*
 * Bind attributes are suppressed, so this runs at module unload, which a
 * held channel blocks (each channel pins the module), or when the
 * platform device itself goes. The dmaengine core (6.8) cannot release
 * a channel held across that last case: it touches the channel and
 * chan->dev after unregister has freed them.
 */
static void axdz_l_remove(struct platform_device *pdev)
{
	struct axdz_l_dev *ad = platform_get_drvdata(pdev);

	of_dma_controller_free(pdev->dev.of_node);
	axdz_l_shutdown(ad);
	dma_async_device_unregister(&ad->dd);
}

static const struct of_device_id axdz_l_of_match[] = {
	{ .compatible = "bard0,axidmazero-lite" },
	{ }
};
MODULE_DEVICE_TABLE(of, axdz_l_of_match);

static struct platform_driver axdz_l_driver = {
	.driver = {
		.name = "axidmazero-lite",
		.of_match_table = axdz_l_of_match,
		/* no sysfs unbind: dmaengine cannot unbind under a client */
		.suppress_bind_attrs = true,
	},
	.probe = axdz_l_probe,
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 11, 0)
	.remove = axdz_l_remove,
#else
	.remove_new = axdz_l_remove,
#endif
};
module_platform_driver(axdz_l_driver);

MODULE_AUTHOR("Leonardo Capossio <hello@bard0.com>");
MODULE_DESCRIPTION("axidmaZero lite DMA engine");
/* GPL-2.0-only OR Apache-2.0; "GPL" is the kernel's tag for the GPL-2.0 option */
MODULE_LICENSE("GPL");
