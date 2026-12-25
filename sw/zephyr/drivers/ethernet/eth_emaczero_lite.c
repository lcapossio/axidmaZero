/*
 * Copyright (c) 2026 Leonardo Capossio - bard0 design
 * SPDX-License-Identifier: Apache-2.0
 *
 * emacZero Ethernet driver on the axidmaZero lite DMA: the emacZero Zephyr
 * driver (drivers/ethernet/eth_emaczero.c, emacz_zephyr patches 0004-0011)
 * with the changes of docs/lite_os_drivers.md section 3.1. Its Kconfig
 * symbols are ETH_EMACZERO_LITE_*, so it builds beside a tree that carries
 * the original. Differences from the original:
 *   - the lite DMA's channel numbers and dma_axidmazero_lite_last_result()
 *     for the frame length;
 *   - a completion reported -EBADMSG (bad, truncated or aborted frame) is
 *     that frame only: counted, its buffer reposted, no recovery;
 *   - no build-time check against the AXI DMA ring sizes: the lite ring is
 *     the core's, and a full ring (-EBUSY from dma_reload) waits for a
 *     completion;
 *   - linked_channel left 0 (no checksum offload).
 */

#define DT_DRV_COMPAT bard0_emaczero

#include <errno.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/dma.h>
#include <zephyr/kernel.h>
#include <zephyr/linker/devicetree_regions.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/ethernet.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_pkt.h>
#include <zephyr/net/phy.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>
#include <ethernet/eth_stats.h>

#include <zephyr/drivers/dma/dma_axidmazero_lite.h>

/* both would take every bard0,emaczero node */
#if defined(CONFIG_ETH_EMACZERO)
#error "ETH_EMACZERO and ETH_EMACZERO_LITE drive the same nodes: enable one"
#endif

LOG_MODULE_REGISTER(eth_emaczero_lite, CONFIG_ETHERNET_LOG_LEVEL);

#define EMZ_REG_VERSION         0x00
#define EMZ_REG_CTRL            0x04
#define EMZ_REG_MAC_LO          0x0c
#define EMZ_REG_MAC_HI          0x10
#define EMZ_REG_IRQ_EN          0x20
#define EMZ_REG_IRQ_STATUS      0x24
#define EMZ_REG_TX_FRAME        0x28
#define EMZ_REG_TX_BYTE         0x2c
#define EMZ_REG_RX_FRAME        0x30
#define EMZ_REG_RX_BYTE         0x34
#define EMZ_REG_RX_ERR          0x38
#define EMZ_REG_RX_ERR_SYMBOL   0x4c
#define EMZ_REG_RX_ERR_OVERFLOW 0x50
#define EMZ_REG_RX_ERR_OVERSIZE 0x54
#define EMZ_REG_RX_BCAST        0x58
#define EMZ_REG_RX_MCAST        0x5c
/* frames dropped whole, no RX FIFO room at their start; 0 on older cores */
#define EMZ_REG_RX_DROP         0x7c

/* VERSION[15:0] is the core identifier, ASCII "EM" */
#define EMZ_VERSION_ID_MASK GENMASK(15, 0)
#define EMZ_VERSION_ID      0x454d

#define EMZ_CTRL_TX_EN       BIT(0)
#define EMZ_CTRL_RX_EN       BIT(1)
#define EMZ_CTRL_PROMISC     BIT(2)
#define EMZ_CTRL_SPEED_MASK  GENMASK(4, 3)
#define EMZ_CTRL_SPEED_1000  0
#define EMZ_CTRL_SPEED_100   1
#define EMZ_CTRL_SPEED_10    2
#define EMZ_CTRL_FULL_DUPLEX BIT(5)

#define EMZ_IRQ_ALL GENMASK(2, 0)

/* Largest frame the MAC accepts with jumbo frames disabled */
#define EMZ_MAX_FRAME_SIZE 1518U

#if defined(CONFIG_DCACHE_LINE_SIZE) && (CONFIG_DCACHE_LINE_SIZE > 0)
#define EMZ_BUF_ALIGN CONFIG_DCACHE_LINE_SIZE
#else
#define EMZ_BUF_ALIGN 4
#endif

/* Whole cache lines, so DMA cache maintenance never touches a neighbour */
#define EMZ_BUF_SIZE ROUND_UP(EMZ_MAX_FRAME_SIZE, EMZ_BUF_ALIGN)

#define EMZ_RX_BUF_COUNT  CONFIG_ETH_EMACZERO_LITE_RX_BUFFER_COUNT
#define EMZ_RX_POST_COUNT CONFIG_ETH_EMACZERO_LITE_RX_DMA_POST_COUNT
#define EMZ_TX_BUF_COUNT  CONFIG_ETH_EMACZERO_LITE_TX_BUFFER_COUNT

/* A full TX ring drains in about 10 ms at 10 Mbit/s */
#define EMZ_TX_TIMEOUT K_MSEC(100)

/*
 * How long the RX thread waits for the network stack to free a packet before
 * it drops a frame. While it waits, no buffer goes back to S2MM, so excess
 * frames are dropped in hardware once the posted buffers fill. Dropping them
 * in software instead keeps this thread busy on every frame of a flood and
 * starves the threads that would free packets.
 */
#define EMZ_RX_ALLOC_TIMEOUT K_MSEC(100)

BUILD_ASSERT(EMZ_RX_POST_COUNT < EMZ_RX_BUF_COUNT,
	     "ETH_EMACZERO_LITE_RX_DMA_POST_COUNT must be below ETH_EMACZERO_LITE_RX_BUFFER_COUNT");

#if defined(CONFIG_ETH_EMACZERO_LITE_RX_THREAD_PREEMPTIBLE)
#define EMZ_RX_THREAD_PRIO       K_PRIO_PREEMPT(CONFIG_ETH_EMACZERO_LITE_RX_THREAD_PRIORITY)
#define EMZ_RX_THREAD_PRIO_COUNT CONFIG_NUM_PREEMPT_PRIORITIES
#else
#define EMZ_RX_THREAD_PRIO       K_PRIO_COOP(CONFIG_ETH_EMACZERO_LITE_RX_THREAD_PRIORITY)
#define EMZ_RX_THREAD_PRIO_COUNT CONFIG_NUM_COOP_PRIORITIES
#endif
BUILD_ASSERT(CONFIG_ETH_EMACZERO_LITE_RX_THREAD_PRIORITY >= 0 &&
		     CONFIG_ETH_EMACZERO_LITE_RX_THREAD_PRIORITY < EMZ_RX_THREAD_PRIO_COUNT,
	     "ETH_EMACZERO_LITE_RX_THREAD_PRIORITY is out of range for its priority class");

struct emz_rx_buf {
	void *fifo_reserved;
	uint8_t *data;
	size_t len;          /* 0: a bad frame, back to the ring from the RX thread */
};

/* user data of a net_buf that lends an RX buffer to the network stack */
struct emz_rx_lend {
	const struct device *dev;
	struct emz_rx_buf *rx;
};

struct emz_config {
	mem_addr_t base;
	const struct device *dma;
	const struct device *phy;
	struct net_eth_mac_config mac_cfg;
	uint8_t (*rx_storage)[EMZ_BUF_SIZE];
	uint8_t (*tx_storage)[EMZ_BUF_SIZE];
	struct net_buf_pool *rx_lend_pool;
	struct net_buf_pool *rx_copy_pool;
	k_thread_stack_t *rx_stack;
	size_t rx_stack_size;
};

struct emz_data {
	const struct device *dev;
	struct net_if *iface;
	uint8_t mac[NET_ETH_ADDR_LEN];

	struct emz_rx_buf rx_buf[EMZ_RX_BUF_COUNT];
	/* rx_lock orders S2MM descriptors with the rx_posted entries naming them */
	struct k_spinlock rx_lock;
	struct k_fifo rx_free;
	struct k_fifo rx_posted;
	struct k_fifo rx_ready;
	unsigned int rx_posted_count;
	bool rx_dma_configured;
	/* RX buffers currently lent to the network stack */
	atomic_t rx_lent;
	struct k_thread rx_thread;

	struct k_mutex tx_lock;
	/* free TX buffers; given back by the MM2S completion callback */
	struct k_sem tx_free;
	size_t tx_next;
#if defined(CONFIG_ETH_EMACZERO_LITE_TX_ZERO_COPY)
	/* packets MM2S is sending from, by TX slot; NULL for a copied frame */
	struct net_pkt *tx_pkt[EMZ_TX_BUF_COUNT];
	/* the slot MM2S completes next; tx_ring_lock orders it with recovery */
	size_t tx_done;
#endif
	bool tx_dma_configured;
	/*
	 * MM2S completions count against the slots: from the dma_config() that
	 * builds the TX ring until emz_dma_recover() drops its frames. The old
	 * ring's channel lives on until the next dma_config() resets it, and a
	 * completion it reports late (interrupt moderation) is not one of the
	 * new ring's slots.
	 */
	bool tx_ring_live;
	struct k_spinlock tx_ring_lock;

	/* set from a DMA halt until emz_dma_recover() has rebuilt both channels */
	atomic_t dma_recover_pending;
	struct k_work_delayable dma_recover_work;

#if defined(CONFIG_NET_STATISTICS_ETHERNET)
	struct net_stats_eth stats;
	uint32_t rx_dropped;
	/* stats_lock serialises reads of the MAC counters */
	struct k_spinlock stats_lock;
	/* k_uptime_ticks() at the last read */
	int64_t stats_read_ticks;
	bool stats_read;
	/* frames lost before the L2, as far as stats.errors.rx counts them */
	uint32_t rx_lost_counted;
#endif
};

static void emz_rx_refill(const struct device *dev);
static void emz_rx_release(const struct device *dev, struct emz_rx_buf *rx);

static uint32_t emz_read(const struct emz_config *cfg, mem_addr_t reg)
{
	return sys_read32(cfg->base + reg);
}

static void emz_write(const struct emz_config *cfg, mem_addr_t reg, uint32_t val)
{
	sys_write32(val, cfg->base + reg);
}

static void emz_update_ctrl(const struct emz_config *cfg, uint32_t clear, uint32_t set)
{
	emz_write(cfg, EMZ_REG_CTRL, (emz_read(cfg, EMZ_REG_CTRL) & ~clear) | set);
}

static void emz_set_mac(const struct emz_config *cfg, const uint8_t *mac)
{
	emz_write(cfg, EMZ_REG_MAC_LO, sys_get_be32(&mac[2]));
	emz_write(cfg, EMZ_REG_MAC_HI, sys_get_be16(&mac[0]));
}

static void emz_count_rx_drop(struct emz_data *data)
{
#if defined(CONFIG_NET_STATISTICS_ETHERNET)
	data->rx_dropped++;
#else
	ARG_UNUSED(data);
#endif
}

/*
 * One halt can reach us more than once: a descriptor flagged with the error
 * and then the halt itself. The first report counts the failure against its
 * channel and schedules one recovery pass; later ones fold into it.
 */
static void emz_dma_request_recover(struct emz_data *data, bool rx)
{
	if (!atomic_cas(&data->dma_recover_pending, 0, 1)) {
		return;
	}

#if defined(CONFIG_NET_STATISTICS_ETHERNET)
	if (rx) {
		data->stats.error_details.rx_dma_failed++;
	} else {
		data->stats.error_details.tx_dma_failed++;
	}
#else
	ARG_UNUSED(rx);
#endif
	(void)k_work_reschedule(&data->dma_recover_work, K_NO_WAIT);
}

static void emz_dma_rx_callback(const struct device *dma, void *user_data, uint32_t channel,
				int status)
{
	const struct device *dev = user_data;
	struct emz_data *data = dev->data;
	struct emz_rx_buf *rx;
	k_spinlock_key_t key;

	ARG_UNUSED(channel);

	/*
	 * A bad, truncated or aborted frame: that buffer only, RX runs on. A
	 * bad one (terror) is already in the MAC's RX_ERR, which errors.rx
	 * adds (emz_get_stats()); count only the others here.
	 */
	if (status == -EBADMSG) {
		uint32_t flags = 0;

		if (atomic_get(&data->dma_recover_pending) != 0) {
			return;
		}
		(void)dma_axidmazero_lite_last_result(dma, AXIDMAZERO_LITE_RX_CHANNEL, NULL, &flags);
		key = k_spin_lock(&data->rx_lock);
		rx = k_fifo_get(&data->rx_posted, K_NO_WAIT);
		if (rx != NULL) {
			data->rx_posted_count--;
		}
		k_spin_unlock(&data->rx_lock, key);
		if (data->iface != NULL && (flags & AXIDMAZERO_LITE_RESULT_BAD) == 0u) {
			eth_stats_update_errors_rx(data->iface);
		}
		/*
		 * Reposted by the RX thread, not here: a flood of short bad frames
		 * would otherwise keep the DMA interrupt busy, outside the RX
		 * budget.
		 */
		if (rx != NULL) {
			rx->len = 0;
			k_fifo_put(&data->rx_ready, rx);
		}
		return;
	}

	/*
	 * Any other error is a channel fault. Completions reported after it are
	 * ignored: emz_dma_recover() takes back every buffer still on rx_posted.
	 */
	if (status < 0) {
		LOG_ERR("RX DMA error %d", status);
		emz_dma_request_recover(data, true);
		return;
	}
	if (atomic_get(&data->dma_recover_pending) != 0) {
		return;
	}

	/* S2MM completes descriptors in ring order, the order rx_posted holds */
	key = k_spin_lock(&data->rx_lock);
	rx = k_fifo_get(&data->rx_posted, K_NO_WAIT);
	if (rx != NULL) {
		data->rx_posted_count--;
	}
	k_spin_unlock(&data->rx_lock, key);

	if (rx == NULL) {
		LOG_ERR("RX DMA completion without a posted buffer");
		return;
	}

	uint32_t bytes = 0;

	(void)dma_axidmazero_lite_last_result(dma, AXIDMAZERO_LITE_RX_CHANNEL, &bytes, NULL);
	rx->len = bytes;
	k_fifo_put(&data->rx_ready, rx);
}

/*
 * The DMA API carries 32-bit addresses without CONFIG_DMA_64BIT: a buffer
 * above 4 GiB (a 64-bit CPU with RAM there) would be truncated into the low
 * 4 GiB. emz_init() checks the driver's own storage whole; a zero-copy TX
 * buffer that fails falls back to the copy path.
 */
static bool emz_dma_range_ok(const void *p, size_t len)
{
	return IS_ENABLED(CONFIG_DMA_64BIT) ||
	       (len != 0 && (uint64_t)(uintptr_t)p <= (uint64_t)UINT32_MAX - (len - 1));
}

/*
 * Queue one RX buffer on S2MM. The engine sees it at the next dma_start().
 * The first post after init or recovery configures the channel, which resets
 * the DMA core and may sleep.
 */
static int emz_rx_post(const struct device *dev, struct emz_rx_buf *rx)
{
	const struct emz_config *cfg = dev->config;
	struct emz_data *data = dev->data;
	int ret;

	if (!data->rx_dma_configured) {
		struct dma_block_config block = {
			.dest_address = (uintptr_t)rx->data,
			.block_size = EMZ_BUF_SIZE,
		};
		struct dma_config dma_cfg = {
			.channel_direction = PERIPHERAL_TO_MEMORY,
			.complete_callback_en = 1,
			.block_count = 1,
			.head_block = &block,
			.user_data = (void *)dev,
			.dma_callback = emz_dma_rx_callback,
		};

		ret = dma_config(cfg->dma, AXIDMAZERO_LITE_RX_CHANNEL, &dma_cfg);
		if (ret == 0) {
			data->rx_dma_configured = true;
		}
	} else {
		ret = dma_reload(cfg->dma, AXIDMAZERO_LITE_RX_CHANNEL, 0, (uintptr_t)rx->data,
				 EMZ_BUF_SIZE);
	}
	if (ret != 0) {
		return ret;
	}

	k_fifo_put(&data->rx_posted, rx);
	data->rx_posted_count++;
	return 0;
}

/*
 * (Re)configure S2MM with a single buffer, outside rx_lock because configuring
 * the channel may sleep. Refill and the RX callback must be idle: at init
 * nothing runs yet, and during recovery dma_recover_pending holds them off.
 * The channel runs from the next dma_start().
 */
static int emz_rx_configure(const struct device *dev)
{
	struct emz_data *data = dev->data;
	struct emz_rx_buf *rx;
	int ret;

	rx = k_fifo_get(&data->rx_free, K_NO_WAIT);
	if (rx == NULL) {
		return -ENOBUFS;
	}

	ret = emz_rx_post(dev, rx);
	if (ret != 0) {
		k_fifo_put(&data->rx_free, rx);
	}

	return ret;
}

static void emz_rx_refill(const struct device *dev)
{
	const struct emz_config *cfg = dev->config;
	struct emz_data *data = dev->data;
	struct emz_rx_buf *rx;
	k_spinlock_key_t key;
	bool queued = false;
	int ret;

	/*
	 * Refills come from the RX thread and from wherever the network stack
	 * releases a buffer, so they can interleave. Holding rx_lock across the
	 * batch and the dma_start() keeps each tail-pointer write ahead of the
	 * previous one and covering only buffers already on rx_posted.
	 */
	key = k_spin_lock(&data->rx_lock);

	/* mid-recovery, emz_dma_recover() restarts the channel itself */
	if (atomic_get(&data->dma_recover_pending) == 0) {
		while (data->rx_posted_count < EMZ_RX_POST_COUNT) {
			rx = k_fifo_get(&data->rx_free, K_NO_WAIT);
			if (rx == NULL) {
				break;
			}

			ret = emz_rx_post(dev, rx);
			if (ret != 0) {
				/* -EBUSY: the ring is full, a completion makes room */
				if (ret != -EBUSY) {
					LOG_ERR("RX DMA post failed: %d", ret);
				}
				k_fifo_put(&data->rx_free, rx);
				break;
			}
			queued = true;
		}

		if (queued) {
			ret = dma_start(cfg->dma, AXIDMAZERO_LITE_RX_CHANNEL);
			if (ret != 0) {
				LOG_ERR("RX DMA start failed: %d", ret);
			}
		}
	}

	k_spin_unlock(&data->rx_lock, key);
}

static void emz_rx_release(const struct device *dev, struct emz_rx_buf *rx)
{
	struct emz_data *data = dev->data;

	k_fifo_put(&data->rx_free, rx);
	emz_rx_refill(dev);
}

static void emz_rx_lend_destroy(struct net_buf *buf)
{
	struct emz_rx_lend *lend = net_buf_user_data(buf);
	const struct device *dev = lend->dev;
	struct emz_rx_buf *rx = lend->rx;
	struct emz_data *data = dev->data;

	net_buf_destroy(buf);
	atomic_dec(&data->rx_lent);
	emz_rx_release(dev, rx);
}

/*
 * Wrap a received frame for the network stack: lend it the DMA buffer while
 * fewer than CONFIG_ETH_EMACZERO_LITE_RX_ZERO_COPY_MAX are out, otherwise copy it
 * so that a stack holding on to packets cannot starve S2MM.
 */
static struct net_buf *emz_rx_frag(const struct device *dev, struct emz_rx_buf *rx, bool *lent)
{
	const struct emz_config *cfg = dev->config;
	struct emz_data *data = dev->data;
	struct net_buf *frag = NULL;

	*lent = false;
	if (atomic_get(&data->rx_lent) < CONFIG_ETH_EMACZERO_LITE_RX_ZERO_COPY_MAX) {
		frag = net_buf_alloc_with_data(cfg->rx_lend_pool, rx->data, rx->len, K_NO_WAIT);
	}

	if (frag != NULL) {
		struct emz_rx_lend *lend = net_buf_user_data(frag);

		lend->dev = dev;
		lend->rx = rx;
		atomic_inc(&data->rx_lent);
		*lent = true;
		return frag;
	}

	frag = net_buf_alloc(cfg->rx_copy_pool, EMZ_RX_ALLOC_TIMEOUT);
	if (frag != NULL) {
		net_buf_add_mem(frag, rx->data, rx->len);
	}

	return frag;
}

static void emz_rx_deliver(const struct device *dev, struct emz_rx_buf *rx)
{
	struct emz_data *data = dev->data;
	struct net_pkt *pkt;
	struct net_buf *frag;
	bool lent;

	/* a bad frame, already counted */
	if (rx->len == 0) {
		emz_rx_release(dev, rx);
		return;
	}

	if (data->iface == NULL || !net_if_is_up(data->iface)) {
		emz_rx_release(dev, rx);
		return;
	}

	if (rx->len == 0 || rx->len > EMZ_MAX_FRAME_SIZE) {
		LOG_WRN("RX frame with bad length %zu", rx->len);
		goto drop;
	}

	pkt = net_pkt_rx_alloc_on_iface(data->iface, EMZ_RX_ALLOC_TIMEOUT);
	if (pkt == NULL) {
		goto drop;
	}

	frag = emz_rx_frag(dev, rx, &lent);
	if (frag == NULL) {
		net_pkt_unref(pkt);
		goto drop;
	}

	net_pkt_append_buffer(pkt, frag);
	if (!lent) {
		emz_rx_release(dev, rx);
	}

	/* a lent buffer comes back through emz_rx_lend_destroy() */
	if (net_recv_data(data->iface, pkt) < 0) {
		net_pkt_unref(pkt);
		emz_count_rx_drop(data);
	}
	return;

drop:
	emz_count_rx_drop(data);
	emz_rx_release(dev, rx);
}

#if CONFIG_ETH_EMACZERO_LITE_RX_BUDGET_US > 0
BUILD_ASSERT(CONFIG_ETH_EMACZERO_LITE_RX_YIELD_PRIORITY >= 0 &&
		     CONFIG_ETH_EMACZERO_LITE_RX_YIELD_PRIORITY < CONFIG_NUM_PREEMPT_PRIORITIES,
	     "ETH_EMACZERO_LITE_RX_YIELD_PRIORITY must be a preemptible priority");
BUILD_ASSERT(CONFIG_TIMESLICE_SIZE > 0 &&
		     CONFIG_TIMESLICE_PRIORITY <= CONFIG_ETH_EMACZERO_LITE_RX_YIELD_PRIORITY,
	     "ETH_EMACZERO_LITE_RX_BUDGET_US needs time slicing at ETH_EMACZERO_LITE_RX_YIELD_PRIORITY");
/* the budget is measured with k_cycle_get_32() */
BUILD_ASSERT(CONFIG_ETH_EMACZERO_LITE_RX_BUDGET_US <=
		     (uint64_t)UINT32_MAX * USEC_PER_SEC / CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC,
	     "ETH_EMACZERO_LITE_RX_BUDGET_US does not fit the 32-bit cycle counter");
#if defined(CONFIG_ETH_EMACZERO_LITE_RX_THREAD_PREEMPTIBLE)
BUILD_ASSERT(CONFIG_ETH_EMACZERO_LITE_RX_YIELD_PRIORITY >= CONFIG_ETH_EMACZERO_LITE_RX_THREAD_PRIORITY,
	     "ETH_EMACZERO_LITE_RX_YIELD_PRIORITY must not be above the RX thread's priority");
#endif

/*
 * Drop to the yield priority and back. The first call switches to any thread
 * ready at a higher priority than that; one at the same priority runs until it
 * blocks or its time slice ends. No driver lock or mutex is held here: Zephyr
 * forbids changing the priority of a thread that holds an inheriting mutex.
 */
static void emz_rx_yield(void)
{
	k_tid_t self = k_current_get();
	int prio = k_thread_priority_get(self);

	k_thread_priority_set(self, K_PRIO_PREEMPT(CONFIG_ETH_EMACZERO_LITE_RX_YIELD_PRIORITY));
	k_thread_priority_set(self, prio);
}

static void emz_rx_thread(void *p1, void *p2, void *p3)
{
	const struct device *dev = p1;
	struct emz_data *data = dev->data;
	/* the timer may read its frequency at run time, so convert here */
	const uint32_t budget = k_us_to_cyc_ceil32(CONFIG_ETH_EMACZERO_LITE_RX_BUDGET_US);
	uint32_t burst_start = k_cycle_get_32();

	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		struct emz_rx_buf *rx = k_fifo_get(&data->rx_ready, K_NO_WAIT);

		/* a burst starts with the first frame after the queue ran dry */
		if (rx == NULL) {
			rx = k_fifo_get(&data->rx_ready, K_FOREVER);
			burst_start = k_cycle_get_32();
		}
		emz_rx_deliver(dev, rx);

		/* under a flood, let the threads down to the yield priority run */
		if (k_cycle_get_32() - burst_start >= budget) {
			emz_rx_yield();
			burst_start = k_cycle_get_32();
		}
	}
}
#else
static void emz_rx_thread(void *p1, void *p2, void *p3)
{
	const struct device *dev = p1;
	struct emz_data *data = dev->data;

	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		emz_rx_deliver(dev, k_fifo_get(&data->rx_ready, K_FOREVER));
	}
}
#endif

static void emz_dma_tx_callback(const struct device *dma, void *user_data, uint32_t channel,
				int status)
{
	const struct device *dev = user_data;
	struct emz_data *data = dev->data;

	ARG_UNUSED(dma);
	ARG_UNUSED(channel);

	/* a frame cut short (ABORTED): counted, its slot completes as usual */
	if (status == -EBADMSG) {
		if (data->iface != NULL) {
			eth_stats_update_errors_tx(data->iface);
		}
		status = 0;
	}

	/* MM2S halted; emz_dma_recover() rebuilds the TX buffer accounting */
	if (status < 0) {
		LOG_ERR("TX DMA error %d", status);
		if (data->iface != NULL) {
			eth_stats_update_errors_tx(data->iface);
		}
		emz_dma_request_recover(data, false);
		return;
	}
	/*
	 * Completions from a ring being torn down are ignored too, so that they
	 * cannot move tx_done: emz_dma_recover() releases every slot itself.
	 */
	if (atomic_get(&data->dma_recover_pending) != 0) {
		return;
	}

	k_spinlock_key_t key = k_spin_lock(&data->tx_ring_lock);

	/* the old ring's, after the recovery: its slots are released already */
	if (!data->tx_ring_live) {
		k_spin_unlock(&data->tx_ring_lock, key);
		return;
	}
#if defined(CONFIG_ETH_EMACZERO_LITE_TX_ZERO_COPY)
	/* MM2S completes frames in the order they were posted */
	struct net_pkt *pkt = data->tx_pkt[data->tx_done];

	data->tx_pkt[data->tx_done] = NULL;
	data->tx_done = (data->tx_done + 1) % EMZ_TX_BUF_COUNT;
#endif
	k_spin_unlock(&data->tx_ring_lock, key);

#if defined(CONFIG_ETH_EMACZERO_LITE_TX_ZERO_COPY)
	if (pkt != NULL) {
		net_pkt_unref(pkt);
	}
#endif

	k_sem_give(&data->tx_free);
}

#if defined(CONFIG_ETH_EMACZERO_LITE_TX_ZERO_COPY)
/*
 * The frame's buffer, if MM2S can send straight from it: the whole frame in
 * one word-aligned network buffer. The DMA driver cleans it from the D-cache.
 */
static const uint8_t *emz_tx_zero_copy_buf(struct net_pkt *pkt, size_t len)
{
	struct net_buf *frag = pkt->buffer;

	if (frag == NULL || frag->frags != NULL || frag->len != len ||
	    !IS_ALIGNED(frag->data, sizeof(uint32_t)) || !emz_dma_range_ok(frag->data, len)) {
		return NULL;
	}
	return frag->data;
}

/* Drop the packets of frames lost with the MM2S ring; called with
 * tx_ring_lock held */
static void emz_tx_take_all(struct emz_data *data, struct net_pkt **pkts)
{
	for (int i = 0; i < EMZ_TX_BUF_COUNT; i++) {
		pkts[i] = data->tx_pkt[i];
		data->tx_pkt[i] = NULL;
	}
	data->tx_done = 0;
}

static void emz_tx_unref_all(struct net_pkt **pkts)
{
	for (int i = 0; i < EMZ_TX_BUF_COUNT; i++) {
		if (pkts[i] != NULL) {
			net_pkt_unref(pkts[i]);
		}
	}
}
#endif

static int emz_tx_post(const struct device *dev, const uint8_t *buf, size_t len)
{
	const struct emz_config *cfg = dev->config;
	struct emz_data *data = dev->data;
	int ret;

	if (!data->tx_dma_configured) {
		struct dma_block_config block = {
			.source_address = (uintptr_t)buf,
			.block_size = len,
		};
		struct dma_config dma_cfg = {
			.channel_direction = MEMORY_TO_PERIPHERAL,
			.complete_callback_en = 1,
			.block_count = 1,
			.head_block = &block,
			.user_data = (void *)dev,
			.dma_callback = emz_dma_tx_callback,
		};

		ret = dma_config(cfg->dma, AXIDMAZERO_LITE_TX_CHANNEL, &dma_cfg);
		if (ret == 0) {
			/* the reset in it dropped every completion of the old ring */
			k_spinlock_key_t key = k_spin_lock(&data->tx_ring_lock);

			data->tx_ring_live = true;
			k_spin_unlock(&data->tx_ring_lock, key);
			data->tx_dma_configured = true;
		}
		return ret;
	}

	return dma_reload(cfg->dma, AXIDMAZERO_LITE_TX_CHANNEL, (uintptr_t)buf, 0, len);
}

static int emz_send(const struct device *dev, struct net_pkt *pkt)
{
	const struct emz_config *cfg = dev->config;
	struct emz_data *data = dev->data;
	size_t len = net_pkt_get_len(pkt);
	uint8_t *buf;
	int ret;

	if (len > EMZ_MAX_FRAME_SIZE) {
		return -EMSGSIZE;
	}

	k_mutex_lock(&data->tx_lock, K_FOREVER);

	/* a frame posted now would be thrown away with the ring */
	if (atomic_get(&data->dma_recover_pending) != 0) {
		ret = -ENETDOWN;
		goto unlock;
	}

	/* MM2S returns buffers within a few frame times: wait for one */
	if (k_sem_take(&data->tx_free, EMZ_TX_TIMEOUT) != 0) {
		ret = -ENOBUFS;
		goto unlock;
	}
	/* a DMA error may have come in while we waited */
	if (atomic_get(&data->dma_recover_pending) != 0) {
		k_sem_give(&data->tx_free);
		ret = -ENETDOWN;
		goto unlock;
	}

#if defined(CONFIG_ETH_EMACZERO_LITE_TX_ZERO_COPY)
	buf = (uint8_t *)emz_tx_zero_copy_buf(pkt, len);
	if (buf != NULL) {
		/* the completion callback drops this reference */
		data->tx_pkt[data->tx_next] = net_pkt_ref(pkt);
		ret = emz_tx_post(dev, buf, len);
		if (ret != 0) {
			data->tx_pkt[data->tx_next] = NULL;
			net_pkt_unref(pkt);
		}
	} else
#endif
	{
		buf = cfg->tx_storage[data->tx_next];
		ret = net_pkt_read(pkt, buf, len);
		if (ret == 0) {
			ret = emz_tx_post(dev, buf, len);
		}
	}
	if (ret != 0) {
		k_sem_give(&data->tx_free);
		goto unlock;
	}

	/* posted: the buffer stays claimed until MM2S completes it */
	data->tx_next = (data->tx_next + 1) % EMZ_TX_BUF_COUNT;
	ret = dma_start(cfg->dma, AXIDMAZERO_LITE_TX_CHANNEL);
	if (ret != 0) {
		/* the frame holds a slot MM2S will never complete: rebuild the ring */
		emz_dma_request_recover(data, false);
	}

unlock:
	k_mutex_unlock(&data->tx_lock);
	return ret;
}

/* MM2S finishes the frame it is reading, which takes 1.2 ms at 10 Mbit/s */
#define EMZ_DMA_HALT_TIMEOUT_US 5000

static bool emz_dma_halted(const struct device *dma)
{
	struct dma_status status;

	return dma_get_status(dma, AXIDMAZERO_LITE_TX_CHANNEL, &status) == 0 &&
	       !status.busy &&
	       dma_get_status(dma, AXIDMAZERO_LITE_RX_CHANNEL, &status) == 0 && !status.busy;
}

/*
 * An AXI DMA error halts the channel until dma_stop() and then dma_config(),
 * whose soft reset covers the whole core and sleeps. Rebuild TX and RX
 * together from the system work queue.
 */
static void emz_dma_recover(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct emz_data *data = CONTAINER_OF(dwork, struct emz_data, dma_recover_work);
	const struct device *dev = data->dev;
	const struct emz_config *cfg = dev->config;
	struct emz_rx_buf *rx;
	k_spinlock_key_t key;
	int ret;

	/* keeps senders off MM2S; a waiting sender gives up within EMZ_TX_TIMEOUT */
	k_mutex_lock(&data->tx_lock, K_FOREVER);
	(void)dma_stop(cfg->dma, AXIDMAZERO_LITE_RX_CHANNEL);
	(void)dma_stop(cfg->dma, AXIDMAZERO_LITE_TX_CHANNEL);

	/*
	 * dma_stop() only asks a channel to halt, and one still running finishes
	 * its transfers first. Until both have halted, MM2S may still read the
	 * frames below and S2MM write the RX buffers.
	 */
	if (!WAIT_FOR(emz_dma_halted(cfg->dma), EMZ_DMA_HALT_TIMEOUT_US, k_busy_wait(10))) {
		k_mutex_unlock(&data->tx_lock);
		LOG_ERR("DMA did not halt");
		(void)k_work_reschedule(&data->dma_recover_work, K_MSEC(1));
		return;
	}

	/*
	 * Frames queued on MM2S are lost; the next send reconfigures the
	 * channel. Until then the stopped channel may still report completions
	 * of the old ring: tx_ring_live keeps them off tx_done and tx_free.
	 */
	data->tx_dma_configured = false;
	data->tx_next = 0;
	key = k_spin_lock(&data->tx_ring_lock);
	data->tx_ring_live = false;
#if defined(CONFIG_ETH_EMACZERO_LITE_TX_ZERO_COPY)
	struct net_pkt *pkts[EMZ_TX_BUF_COUNT];

	emz_tx_take_all(data, pkts);
#endif
	k_spin_unlock(&data->tx_ring_lock, key);
#if defined(CONFIG_ETH_EMACZERO_LITE_TX_ZERO_COPY)
	emz_tx_unref_all(pkts);
#endif
	k_sem_reset(&data->tx_free);
	for (int i = 0; i < EMZ_TX_BUF_COUNT; i++) {
		k_sem_give(&data->tx_free);
	}

	/* take back every buffer still posted to S2MM */
	key = k_spin_lock(&data->rx_lock);
	while ((rx = k_fifo_get(&data->rx_posted, K_NO_WAIT)) != NULL) {
		k_fifo_put(&data->rx_free, rx);
	}
	data->rx_posted_count = 0;
	data->rx_dma_configured = false;
	k_spin_unlock(&data->rx_lock, key);

	/* resets the RX channel, so nothing of the old RX ring completes after it */
	ret = emz_rx_configure(dev);
	if (ret != 0) {
		k_mutex_unlock(&data->tx_lock);
		/* -ENOBUFS: the stack holds every RX buffer; retry once it frees one */
		if (ret != -ENOBUFS) {
			LOG_ERR("RX DMA restart failed: %d", ret);
		}
		(void)k_work_reschedule(&data->dma_recover_work, K_MSEC(1));
		return;
	}

	/*
	 * Post the rest before S2MM runs: with DROP_NORES, a frame that finds no
	 * buffer is dropped. Then let the callbacks back in before S2MM runs, so
	 * that the first frame of the new ring finds its buffer on rx_posted
	 * rather than being ignored.
	 */
	key = k_spin_lock(&data->rx_lock);
	while (data->rx_posted_count < EMZ_RX_POST_COUNT) {
		rx = k_fifo_get(&data->rx_free, K_NO_WAIT);
		if (rx == NULL) {
			break;
		}
		if (emz_rx_post(dev, rx) != 0) {
			k_fifo_put(&data->rx_free, rx);
			break;
		}
	}
	atomic_clear(&data->dma_recover_pending);
	ret = dma_start(cfg->dma, AXIDMAZERO_LITE_RX_CHANNEL);
	k_spin_unlock(&data->rx_lock, key);
	k_mutex_unlock(&data->tx_lock);

	if (ret != 0) {
		LOG_ERR("RX DMA start failed: %d", ret);
		emz_dma_request_recover(data, true);
		return;
	}

	LOG_WRN("DMA recovered");
	emz_rx_refill(dev);
}

static void emz_phy_link_changed(const struct device *phy, struct phy_link_state *state,
				 void *user_data)
{
	const struct device *dev = user_data;
	const struct emz_config *cfg = dev->config;
	struct emz_data *data = dev->data;

	ARG_UNUSED(phy);

	if (state->is_up) {
		uint32_t speed;
		uint32_t ctrl;

		if (PHY_LINK_IS_SPEED_1000M(state->speed)) {
			speed = EMZ_CTRL_SPEED_1000;
		} else if (PHY_LINK_IS_SPEED_100M(state->speed)) {
			speed = EMZ_CTRL_SPEED_100;
		} else {
			speed = EMZ_CTRL_SPEED_10;
		}

		ctrl = FIELD_PREP(EMZ_CTRL_SPEED_MASK, speed);
		if (PHY_LINK_IS_FULL_DUPLEX(state->speed)) {
			ctrl |= EMZ_CTRL_FULL_DUPLEX;
		}

		emz_update_ctrl(cfg, EMZ_CTRL_SPEED_MASK | EMZ_CTRL_FULL_DUPLEX, ctrl);
	}

	if (state->is_up) {
		net_eth_carrier_on(data->iface);
	} else {
		net_eth_carrier_off(data->iface);
	}
}

static void emz_iface_init(struct net_if *iface)
{
	const struct device *dev = net_if_get_device(iface);
	const struct emz_config *cfg = dev->config;
	struct emz_data *data = dev->data;
	int ret;

	data->iface = iface;
	net_if_set_link_addr(iface, data->mac, sizeof(data->mac), NET_LINK_ETHERNET);
	ethernet_init(iface);

	/* carrier follows the PHY */
	net_eth_carrier_off(iface);
	ret = phy_link_callback_set(cfg->phy, emz_phy_link_changed, (void *)dev);
	if (ret != 0) {
		LOG_ERR("Could not set PHY link callback: %d", ret);
	}
}

static int emz_start(const struct device *dev)
{

	emz_update_ctrl(dev->config, 0, EMZ_CTRL_TX_EN | EMZ_CTRL_RX_EN);
	return 0;
}

static int emz_stop(const struct device *dev)
{

	emz_update_ctrl(dev->config, EMZ_CTRL_TX_EN | EMZ_CTRL_RX_EN, 0);
	return 0;
}

static enum ethernet_hw_caps emz_get_capabilities(const struct device *dev)
{
	ARG_UNUSED(dev);

	return ETHERNET_LINK_10BASE | ETHERNET_LINK_100BASE | ETHERNET_LINK_1000BASE
#if defined(CONFIG_NET_PROMISCUOUS_MODE)
	       | ETHERNET_PROMISC_MODE
#endif
		;
}

static int emz_set_config(const struct device *dev,
			  enum ethernet_config_type type, const struct ethernet_config *config)
{
	const struct emz_config *cfg = dev->config;
	struct emz_data *data = dev->data;

	switch (type) {
	case ETHERNET_CONFIG_TYPE_MAC_ADDRESS:
		memcpy(data->mac, config->mac_address.addr, sizeof(data->mac));
		emz_set_mac(cfg, data->mac);
		net_if_set_link_addr(data->iface, data->mac, sizeof(data->mac), NET_LINK_ETHERNET);
		return 0;
#if defined(CONFIG_NET_PROMISCUOUS_MODE)
	case ETHERNET_CONFIG_TYPE_PROMISC_MODE:
		emz_update_ctrl(cfg, EMZ_CTRL_PROMISC, config->promisc_mode ? EMZ_CTRL_PROMISC : 0);
		return 0;
#endif
	default:
		return -ENOTSUP;
	}
}

static const struct device *emz_get_phy(const struct device *dev)
{
	const struct emz_config *cfg = dev->config;


	return cfg->phy;
}

#if defined(CONFIG_NET_STATISTICS_ETHERNET)
/*
 * The Ethernet L2 owns the traffic counters: it adds each frame it counts
 * through the pointer returned here, fetched again for every frame. The
 * driver fills the MAC's error details and adds to errors.rx the frames lost
 * before the L2 saw them. Each MAC register is a bus read, so read them at
 * most this often.
 */
#define EMZ_STATS_REFRESH_US 10000

static struct net_stats_eth *emz_get_stats(const struct device *dev)
{
	const struct emz_config *cfg = dev->config;
	struct emz_data *data = dev->data;
	struct net_stats_eth_errors *details = &data->stats.error_details;
	k_spinlock_key_t key = k_spin_lock(&data->stats_lock);
	int64_t now = k_uptime_ticks();
	uint32_t lost;

	if (data->stats_read &&
	    now - data->stats_read_ticks < k_us_to_ticks_ceil64(EMZ_STATS_REFRESH_US)) {
		goto unlock;
	}
	data->stats_read_ticks = now;
	data->stats_read = true;

	details->rx_frame_errors = emz_read(cfg, EMZ_REG_RX_ERR_SYMBOL);
	details->rx_over_errors = emz_read(cfg, EMZ_REG_RX_ERR_OVERFLOW);
	details->rx_long_length_errors = emz_read(cfg, EMZ_REG_RX_ERR_OVERSIZE);
	/*
	 * Frames the MAC rejected or dropped whole, frames the DMA dropped whole
	 * for want of a buffer, and frames the driver had to drop. The counters
	 * wrap, so add what they gained since the last read.
	 */
	/*
	 * A bad frame dropped for want of a buffer is in both RX_ERR and the
	 * DMA's count, so counted twice; drops in the moment of a DMA reset are
	 * not counted (dma_axidmazero_lite_rx_dropped()).
	 */
	uint32_t dma_dropped = 0;

	(void)dma_axidmazero_lite_rx_dropped(cfg->dma, &dma_dropped);
	details->rx_missed_errors = emz_read(cfg, EMZ_REG_RX_DROP) + dma_dropped;
	lost = emz_read(cfg, EMZ_REG_RX_ERR) + details->rx_missed_errors + data->rx_dropped;
	data->stats.errors.rx += lost - data->rx_lost_counted;
	data->rx_lost_counted = lost;

unlock:
	k_spin_unlock(&data->stats_lock, key);
	return &data->stats;
}
#endif

static int emz_init(const struct device *dev)
{
	const struct emz_config *cfg = dev->config;
	struct emz_data *data = dev->data;
	uint32_t version = emz_read(cfg, EMZ_REG_VERSION);
	int ret;

	if (FIELD_GET(EMZ_VERSION_ID_MASK, version) != EMZ_VERSION_ID) {
		LOG_ERR("No emacZero at 0x%lx (VERSION 0x%08x)", (unsigned long)cfg->base, version);
		return -ENODEV;
	}
	if (!device_is_ready(cfg->dma) || !device_is_ready(cfg->phy)) {
		LOG_ERR("DMA or PHY device not ready");
		return -ENODEV;
	}
	if (!emz_dma_range_ok(cfg->rx_storage, (size_t)EMZ_RX_BUF_COUNT * EMZ_BUF_SIZE) ||
	    !emz_dma_range_ok(cfg->tx_storage, (size_t)EMZ_TX_BUF_COUNT * EMZ_BUF_SIZE)) {
		LOG_ERR("packet buffers above 4 GiB: enable CONFIG_DMA_64BIT");
		return -EINVAL;
	}

	ret = net_eth_mac_load(&cfg->mac_cfg, data->mac);
	if (ret == -ENODATA) {
		LOG_ERR("No MAC address: set local-mac-address or zephyr,random-mac-address");
		return -EINVAL;
	} else if (ret < 0) {
		return ret;
	}

	data->dev = dev;
	k_mutex_init(&data->tx_lock);
	k_sem_init(&data->tx_free, EMZ_TX_BUF_COUNT, EMZ_TX_BUF_COUNT);
	k_work_init_delayable(&data->dma_recover_work, emz_dma_recover);
	k_fifo_init(&data->rx_free);
	k_fifo_init(&data->rx_posted);
	k_fifo_init(&data->rx_ready);
	for (int i = 0; i < EMZ_RX_BUF_COUNT; i++) {
		data->rx_buf[i].data = cfg->rx_storage[i];
		k_fifo_put(&data->rx_free, &data->rx_buf[i]);
	}

	/* MAC stays off until the interface comes up; the PHY sets the speed */
	emz_write(cfg, EMZ_REG_CTRL,
		  FIELD_PREP(EMZ_CTRL_SPEED_MASK, EMZ_CTRL_SPEED_100) | EMZ_CTRL_FULL_DUPLEX);
	emz_set_mac(cfg, data->mac);
	emz_write(cfg, EMZ_REG_IRQ_EN, 0);
	emz_write(cfg, EMZ_REG_IRQ_STATUS, EMZ_IRQ_ALL);

	k_thread_create(&data->rx_thread, cfg->rx_stack, cfg->rx_stack_size, emz_rx_thread,
			(void *)dev, NULL, NULL, EMZ_RX_THREAD_PRIO, 0, K_NO_WAIT);
	k_thread_name_set(&data->rx_thread, "emaczero_rx");

	ret = emz_rx_configure(dev);
	if (ret == 0) {
		ret = dma_start(cfg->dma, AXIDMAZERO_LITE_RX_CHANNEL);
	}
	if (ret != 0) {
		LOG_ERR("RX DMA start failed: %d", ret);
		return ret;
	}
	emz_rx_refill(dev);

	return 0;
}

static const struct ethernet_api emz_api = {
	.iface_api.init = emz_iface_init,
#if defined(CONFIG_NET_STATISTICS_ETHERNET)
	.get_stats = emz_get_stats,
#endif
	.start = emz_start,
	.stop = emz_stop,
	.get_capabilities = emz_get_capabilities,
	.set_config = emz_set_config,
	.get_phy = emz_get_phy,
	.send = emz_send,
};

/* packet buffers go in the memory-region's linker section when one is given */
#define EMZ_BUF_SECTION(inst)                                                                      \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, memory_region),                                    \
		    (Z_GENERIC_SECTION(                                                            \
			    LINKER_DT_NODE_REGION_NAME(DT_INST_PHANDLE(inst, memory_region)))),    \
		    ())

#define EMZ_INIT(inst)                                                                             \
	static uint8_t emz_rx_storage_##inst[EMZ_RX_BUF_COUNT][EMZ_BUF_SIZE] EMZ_BUF_SECTION(inst) \
		__aligned(EMZ_BUF_ALIGN);                                                          \
	static uint8_t emz_tx_storage_##inst[EMZ_TX_BUF_COUNT][EMZ_BUF_SIZE] EMZ_BUF_SECTION(inst) \
		__aligned(EMZ_BUF_ALIGN);                                                          \
	/* lending net_bufs point at RX storage; their own data pool is unused */                  \
	NET_BUF_POOL_FIXED_DEFINE(emz_rx_lend_pool_##inst,                                         \
				  MAX(CONFIG_ETH_EMACZERO_LITE_RX_ZERO_COPY_MAX, 1), 1,                 \
				  sizeof(struct emz_rx_lend), emz_rx_lend_destroy);                \
	NET_BUF_POOL_FIXED_DEFINE(emz_rx_copy_pool_##inst,                                         \
				  CONFIG_ETH_EMACZERO_LITE_RX_COPY_BUFFER_COUNT, EMZ_BUF_SIZE, 0,       \
				  NULL);                                                           \
	K_KERNEL_STACK_DEFINE(emz_rx_stack_##inst, CONFIG_ETH_EMACZERO_LITE_RX_THREAD_STACK_SIZE);      \
                                                                                                   \
	static struct emz_data emz_data_##inst;                                                    \
	static const struct emz_config emz_config_##inst = {                                       \
		.base = DT_INST_REG_ADDR(inst),                                                    \
		.dma = DEVICE_DT_GET(DT_INST_PHANDLE(inst, axistream_connected)),                  \
		.phy = DEVICE_DT_GET(DT_INST_PHANDLE(inst, phy_handle)),                           \
		.mac_cfg = NET_ETH_MAC_DT_INST_CONFIG_INIT(inst),                                  \
		.rx_storage = emz_rx_storage_##inst,                                               \
		.tx_storage = emz_tx_storage_##inst,                                               \
		.rx_lend_pool = &emz_rx_lend_pool_##inst,                                          \
		.rx_copy_pool = &emz_rx_copy_pool_##inst,                                          \
		.rx_stack = emz_rx_stack_##inst,                                                   \
		.rx_stack_size = K_KERNEL_STACK_SIZEOF(emz_rx_stack_##inst),                       \
	};                                                                                         \
                                                                                                   \
	ETH_NET_DEVICE_DT_INST_DEFINE(inst, emz_init, NULL, &emz_data_##inst, &emz_config_##inst,  \
				      CONFIG_ETH_INIT_PRIORITY, &emz_api, NET_ETH_MTU);

DT_INST_FOREACH_STATUS_OKAY(EMZ_INIT)
