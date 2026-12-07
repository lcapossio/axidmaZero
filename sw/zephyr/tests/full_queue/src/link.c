/* SPDX-License-Identifier: Apache-2.0 */
/* Author: Leonardo Capossio - bard0 design - hello@bard0.com */
/* Copyright (c) 2026 Leonardo Capossio */
#include <zephyr/devicetree.h>
#include <zephyr/drivers/dma/axidmazero_queue.h>

static struct axdz_zq_service service;
static axdz_pkt_sq_t sq[16] __aligned(AXDZ_RING_ALIGN);
static axdz_pkt_cq_t cq[16] __aligned(AXDZ_RING_ALIGN);
static axdz_status_record_t status __aligned(AXDZ_RING_ALIGN);

int main(void)
{
	struct axdz_zq_handle owner;
	axdz_queue_cfg_t cfg = {.sq = sq, .cq = cq, .status = &status, .sq_log2 = 4, .cq_log2 = 4};
	int rc = axdz_zq_init(&service, DT_REG_ADDR(DT_NODELABEL(axdz_full)));

	if (rc == AXDZ_OK) {
		rc = axdz_zq_claim(&service, 0, &cfg, &owner);
	}
	return rc;
}
