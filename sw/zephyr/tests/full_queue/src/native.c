/* SPDX-License-Identifier: Apache-2.0 */
/* Author: Leonardo Capossio - bard0 design - hello@bard0.com */
/* Copyright (c) 2026 Leonardo Capossio */
#include <string.h>
#include <zephyr/drivers/dma/axidmazero_queue.h>
#include <zephyr/ztest.h>

#include "test_platform.h"

#define ENTRIES 16u
#define QREG(q, reg) csr[(AXDZ_QUEUE_BASE + (q) * AXDZ_QUEUE_STRIDE + AXDZ_QREG_##reg) / 4]
#define MREG(reg) csr[AXDZ_REG_##reg / 4]

static uint32_t csr[AXDZ_CSR_WINDOW_BYTES / 4];
static struct axdz_zq_service service;
static axdz_pkt_sq_t sq[AXDZ_ZQ_COUNT][ENTRIES] __aligned(AXDZ_RING_ALIGN);
static axdz_pkt_cq_t cq[AXDZ_ZQ_COUNT][ENTRIES] __aligned(AXDZ_RING_ALIGN);
static axdz_status_record_t status[AXDZ_ZQ_COUNT] __aligned(AXDZ_RING_ALIGN);
static uint32_t doorbells[AXDZ_ZQ_COUNT];

uint32_t test_mmio_read32(uintptr_t addr)
{
	return csr[(addr - (uintptr_t)csr) / 4];
}

void test_mmio_write32(uintptr_t addr, uint32_t value)
{
	uintptr_t off = addr - (uintptr_t)csr;
	uint32_t q = off < AXDZ_QUEUE_BASE ? AXDZ_ZQ_COUNT :
		     (off - AXDZ_QUEUE_BASE) / AXDZ_QUEUE_STRIDE;

	if (q < AXDZ_ZQ_COUNT) {
		switch ((off - AXDZ_QUEUE_BASE) % AXDZ_QUEUE_STRIDE) {
		case AXDZ_QREG_Q_CMD:
			switch (value) {
			case AXDZ_QCMD_CONFIGURE:
				QREG(q, Q_STATUS) = AXDZ_QSTATE_CONFIGURED;
				break;
			case AXDZ_QCMD_ENABLE:
				QREG(q, Q_STATUS) = AXDZ_QSTATE_RUNNING;
				break;
			case AXDZ_QCMD_STOP:
				QREG(q, Q_STATUS) = AXDZ_QSTATE_QUIESCENT;
				break;
			case AXDZ_QCMD_RESET:
				QREG(q, SQ_PRODUCER) = 0;
				QREG(q, CQ_CONSUMER) = 0;
				QREG(q, Q_STATUS) = AXDZ_QSTATE_DISABLED;
				break;
			}
			break;
		case AXDZ_QREG_IRQ_STATUS:
			QREG(q, IRQ_STATUS) &= ~value;
			return;
		case AXDZ_QREG_SQ_PRODUCER:
			doorbells[q]++;
			break;
		}
	}
	csr[off / 4] = value;
}

static void setup(void *fixture)
{
	ARG_UNUSED(fixture);
	memset(csr, 0, sizeof(csr));
	memset(doorbells, 0, sizeof(doorbells));
	MREG(ID) = AXDZ_ID;
	MREG(VERSION) = AXDZ_VERSION_WORD;
	MREG(CAPS0) = AXDZ_CAP_EPOCH_ECHO;
	MREG(MAX_LEN) = 1518;
	MREG(QUEUE_INFO) = (AXDZ_ZQ_COUNT << AXDZ_QUEUE_INFO_NUM_QUEUES_LSB) |
			   (1u << AXDZ_QUEUE_INFO_NUM_VECTORS_LSB);
	MREG(RING_INFO) = AXDZ_RING_LOG2_MIN << AXDZ_RING_INFO_LOG2_MIN_LSB |
			 AXDZ_RING_LOG2_MIN << AXDZ_RING_INFO_LOG2_MAX_LSB;
	QREG(0, Q_INFO) = AXDZ_RING_LOG2_MIN << AXDZ_Q_INFO_LOG2_MAX_LSB | AXDZ_QTYPE_PKT_TX;
	QREG(1, Q_INFO) = AXDZ_RING_LOG2_MIN << AXDZ_Q_INFO_LOG2_MAX_LSB | AXDZ_QTYPE_PKT_RX;
	zassert_equal(axdz_zq_init(&service, (uintptr_t)csr), AXDZ_OK);
}

static axdz_queue_cfg_t config(uint32_t q)
{
	return (axdz_queue_cfg_t){.sq = sq[q], .cq = cq[q], .status = &status[q],
				  .sq_log2 = AXDZ_RING_LOG2_MIN, .cq_log2 = AXDZ_RING_LOG2_MIN,
				  .epoch = 9};
}

static void complete(uint32_t q, uint32_t seq, uint32_t epoch)
{
	cq[q][seq & (ENTRIES - 1)] = (axdz_pkt_cq_t){.sq_seq = seq, .cq_seq = seq, .epoch = epoch};
	status[q].cq_producer = seq + 1;
}

ZTEST(axdz_zq, test_rx_recovery_while_tx_progresses)
{
	struct axdz_zq_handle tx, rx, second;
	struct axdz_zq_reclaimed reclaimed = {UINT32_MAX, UINT32_MAX};
	axdz_queue_cfg_t tx_cfg = config(0), rx_cfg = config(1);
	axdz_pkt_sq_t work[2] = {0};
	axdz_pkt_cq_t out[2];
	uint32_t n;

	zassert_equal(axdz_zq_claim(&service, 0, &tx_cfg, &tx), AXDZ_OK);
	zassert_equal(axdz_zq_claim(&service, 1, &rx_cfg, &rx), AXDZ_OK);
	zassert_equal(axdz_zq_claim(&service, 1, &rx_cfg, &second), AXDZ_E_STATE);
	zassert_equal(axdz_zq_enable(&tx), AXDZ_OK);
	zassert_equal(axdz_zq_enable(&rx), AXDZ_OK);
	zassert_equal(axdz_zq_irq_arm(&rx, AXDZ_IRQ_STATUS_CQ_MASK), AXDZ_OK);
	zassert_equal(axdz_zq_reset(&rx, 3, &reclaimed), AXDZ_E_STATE);
	zassert_equal(QREG(1, IRQ_MASK), AXDZ_IRQ_STATUS_CQ_MASK);
	zassert_equal(axdz_zq_submit(&rx, work, 2), AXDZ_OK);
	zassert_equal(doorbells[1], 1);
	zassert_equal(QREG(1, SQ_PRODUCER), 2);

	complete(1, 0, rx_cfg.epoch);
	complete(1, 1, rx_cfg.epoch - 1);
	zassert_equal(axdz_zq_reap(&rx, out, 2, &n), AXDZ_E_FAULT);
	zassert_equal(n, 1);
	zassert_equal(out[0].epoch, rx_cfg.epoch);
	zassert_equal(QREG(1, CQ_CONSUMER), 1);
	zassert_equal(axdz_zq_submit(&rx, work, 1), AXDZ_E_STATE);
	zassert_equal(axdz_zq_stop(&rx, 0), AXDZ_OK);
	zassert_equal(axdz_zq_enable(&rx), AXDZ_E_FAULT);

	QREG(1, Q_STATUS) = AXDZ_QSTATE_FAULT;
	zassert_equal(axdz_zq_reset(&rx, 3, &reclaimed), AXDZ_E_TIMEOUT);
	zassert_equal(reclaimed.first, UINT32_MAX);
	zassert_equal(QREG(1, IRQ_MASK), AXDZ_IRQ_STATUS_CQ_MASK);
	zassert_equal(axdz_zq_submit(&tx, work, 1), AXDZ_OK);
	complete(0, 0, tx_cfg.epoch);
	zassert_equal(axdz_zq_reap(&tx, out, 2, &n), AXDZ_OK);
	zassert_equal(n, 1);
	zassert_equal(QREG(0, Q_STATUS), AXDZ_QSTATE_RUNNING);

	QREG(1, Q_STATUS) |= AXDZ_Q_STATUS_MEM_QUIESCENT_MASK;
	zassert_equal(axdz_zq_reset(&rx, 3, &reclaimed), AXDZ_OK);
	zassert_equal(reclaimed.first, 1);
	zassert_equal(reclaimed.end, 2);
	zassert_equal(axdz_zq_reset(&rx, 3, &reclaimed), AXDZ_E_STATE);
	zassert_equal(axdz_zq_reconfigure(&rx, &rx_cfg), AXDZ_OK);
	zassert_equal(QREG(1, EPOCH), rx_cfg.epoch + 1);
	zassert_equal(axdz_zq_enable(&rx), AXDZ_OK);
	zassert_equal(axdz_zq_submit(&rx, work, 1), AXDZ_OK);
	complete(1, 0, rx_cfg.epoch + 1);
	zassert_equal(axdz_zq_reap(&rx, out, 2, &n), AXDZ_OK);
	zassert_equal(n, 1);
}

ZTEST(axdz_zq, test_wrap_irq_and_stale_lease)
{
	struct axdz_zq_handle tx, next;
	struct axdz_zq_reclaimed reclaimed;
	axdz_queue_cfg_t cfg = config(0);
	axdz_pkt_sq_t work[2] = {0};
	axdz_pkt_cq_t out[2];
	uint32_t causes, n;

	zassert_equal(axdz_zq_claim(&service, 0, &cfg, &tx), AXDZ_OK);
	zassert_equal(axdz_zq_enable(&tx), AXDZ_OK);
	/* Seed both sides near sequence wrap. */
	axdz_queue_t *q = &service.slots[0].queue;
	q->sq_producer = q->sq_posted = q->sq_released = UINT32_MAX;
	q->cq_consumer = q->cq_released = q->cq_seen = UINT32_MAX;
	zassert_equal(axdz_zq_submit(&tx, work, 2), AXDZ_OK);
	zassert_equal(QREG(0, SQ_PRODUCER), 1);
	zassert_equal(doorbells[0], 1);
	complete(0, UINT32_MAX, cfg.epoch);
	complete(0, 0, cfg.epoch);
	zassert_equal(axdz_zq_reap(&tx, out, 2, &n), AXDZ_OK);
	zassert_equal(n, 2);
	zassert_equal(out[0].cq_seq, UINT32_MAX);
	zassert_equal(out[1].cq_seq, 0);
	zassert_equal(QREG(0, CQ_CONSUMER), 1);

	MREG(IRQ_PENDING) = 1;
	QREG(0, IRQ_STATUS) = AXDZ_IRQ_STATUS_CQ_MASK;
	zassert_equal(axdz_zq_irq_global(&service, true), AXDZ_OK);
	zassert_equal(axdz_zq_irq_pending(&service), 1);
	zassert_equal(axdz_zq_irq_ack(&tx, &causes), AXDZ_OK);
	zassert_equal(causes, AXDZ_IRQ_STATUS_CQ_MASK);
	zassert_equal(QREG(0, IRQ_STATUS), 0);
	zassert_equal(axdz_zq_irq_arm(&tx, AXDZ_IRQ_STATUS_CQ_MASK), AXDZ_OK);
	zassert_equal(QREG(0, IRQ_ARM), 1);
	zassert_equal(QREG(0, IRQ_MASK), AXDZ_IRQ_STATUS_CQ_MASK);
	zassert_equal(axdz_zq_stop(&tx, 0), AXDZ_OK);
	zassert_equal(axdz_zq_reset(&tx, 0, &reclaimed), AXDZ_OK);
	zassert_equal(reclaimed.first, reclaimed.end);
	zassert_equal(axdz_zq_release(&tx), AXDZ_OK);
	zassert_equal(axdz_zq_claim(&service, 0, &cfg, &next), AXDZ_OK);
	zassert_equal(axdz_zq_enable(&tx), AXDZ_E_STATE);
	zassert_equal(axdz_zq_enable(&next), AXDZ_OK);
}

ZTEST(axdz_zq, test_producer_cannot_pass_posted_work)
{
	struct axdz_zq_handle tx;
	axdz_queue_cfg_t cfg = config(0);
	axdz_pkt_sq_t work = {0};
	axdz_pkt_cq_t out;
	uint32_t n;

	zassert_equal(axdz_zq_claim(&service, 0, &cfg, &tx), AXDZ_OK);
	zassert_equal(axdz_zq_enable(&tx), AXDZ_OK);
	axdz_queue_t *q = &service.slots[0].queue;
	q->sq_producer = q->sq_posted = q->sq_released = UINT32_MAX;
	q->cq_consumer = q->cq_released = q->cq_seen = UINT32_MAX;
	zassert_equal(axdz_zq_submit(&tx, &work, 1), AXDZ_OK);
	complete(0, UINT32_MAX, cfg.epoch);
	status[0].cq_producer = 1; /* Claims two completions with one SQ posted. */
	zassert_equal(axdz_zq_reap(&tx, &out, 1, &n), AXDZ_E_FAULT);
	zassert_equal(n, 0);
	zassert_equal(q->cq_seen, UINT32_MAX);
	zassert_equal(q->sq_released, UINT32_MAX);
	zassert_equal(axdz_zq_submit(&tx, &work, 1), AXDZ_E_STATE);
}

ZTEST(axdz_zq, test_irq_route_preserves_other_queue)
{
	static struct axdz_zq_service routed;
	axdz_dev_t dev;

	zassert_equal(axdz_zq_irq_route(&service, 0, 0), AXDZ_E_UNSUPPORTED);
	MREG(CAPS0) |= AXDZ_CAP_IRQ_ROUTING;
	MREG(QUEUE_INFO) = (AXDZ_ZQ_COUNT << AXDZ_QUEUE_INFO_NUM_QUEUES_LSB) |
			   (2u << AXDZ_QUEUE_INFO_NUM_VECTORS_LSB);
	zassert_equal(axdz_zq_init(&routed, (uintptr_t)csr), AXDZ_OK);
	zassert_equal(axdz_zq_irq_route(&routed, 0, 1), AXDZ_OK);
	zassert_equal(MREG(IRQ_ROUTE0), 0x01);
	zassert_equal(axdz_zq_irq_route(&routed, 1, 1), AXDZ_OK);
	zassert_equal(MREG(IRQ_ROUTE0), 0x11);
	zassert_equal(axdz_zq_irq_route(&routed, 0, 0), AXDZ_OK);
	zassert_equal(axdz_zq_irq_route(&routed, 0, 2), AXDZ_E_INVAL);
	zassert_equal(axdz_zq_irq_route(&routed, 2, 0), AXDZ_E_INVAL);
	zassert_equal(MREG(IRQ_ROUTE0), 0x10);

	/* The bare-metal helper also addresses queues in the upper route word. */
	MREG(QUEUE_INFO) = (16u << AXDZ_QUEUE_INFO_NUM_QUEUES_LSB) |
			   (16u << AXDZ_QUEUE_INFO_NUM_VECTORS_LSB);
	zassert_equal(axdz_probe(&dev, (uintptr_t)csr), AXDZ_OK);
	zassert_equal(axdz_irq_route(&dev, 8, 1), AXDZ_OK);
	zassert_equal(axdz_irq_route(&dev, 15, 15), AXDZ_OK);
	zassert_equal(MREG(IRQ_ROUTE1), 0xf0000001u);
}

ZTEST_SUITE(axdz_zq, NULL, NULL, setup, NULL, NULL);
