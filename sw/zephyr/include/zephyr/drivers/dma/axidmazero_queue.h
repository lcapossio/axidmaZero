/* Author: Leonardo Capossio - bard0 design - hello@bard0.com */
/* Copyright (c) 2026 Leonardo Capossio */
/*
 * axidmaZero full-core packet queue service for Zephyr
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef ZEPHYR_DRIVERS_DMA_AXIDMAZERO_QUEUE_H
#define ZEPHYR_DRIVERS_DMA_AXIDMAZERO_QUEUE_H

#include <stdbool.h>
#include <zephyr/kernel.h>
#ifndef AXDZ_PLATFORM_HEADER
#define AXDZ_PLATFORM_HEADER "axdz_zephyr_platform.h"
#define AXDZ_ZEPHYR_QUEUE_SERVICE
#define AXDZ_ZQ_DEFAULT_PLATFORM
#endif
#include "axidmazero.h"
#ifdef AXDZ_ZQ_DEFAULT_PLATFORM
#undef AXDZ_ZQ_DEFAULT_PLATFORM
#undef AXDZ_ZEPHYR_QUEUE_SERVICE
#undef AXDZ_PLATFORM_HEADER
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* The full packet core currently implements one TX and one RX queue. */
#define AXDZ_ZQ_COUNT 2u

struct axdz_zq_slot {
	struct k_mutex lock;
	axdz_queue_t queue;
	uint32_t lease;
	uint32_t epoch;
	bool claimed;
	bool configured;
	bool accepting;
	bool cq_faulted;
};

/* Allocate one service per CSR window. The service owns its fields. */
struct axdz_zq_service {
	axdz_dev_t dev;
	struct k_mutex irq_lock;
	struct axdz_zq_slot slots[AXDZ_ZQ_COUNT];
	bool ready;
};

struct axdz_zq_handle {
	struct axdz_zq_service *service;
	uint32_t index;
	uint32_t lease;
};

/* SQ sequences whose outcome was not reported by reap before local RESET.
 * Drain valid completions before reset if the client needs their outcome.
 * end is exclusive and both sequence numbers wrap modulo 2^32.
 */
struct axdz_zq_reclaimed {
	uint32_t first;
	uint32_t end;
};

/* Call init once before sharing the service. Except for irq_pending(),
 * calls run in thread context. Queue storage and payload cache ownership
 * stay with the client and follow the bare-metal driver's rules.
 */
int axdz_zq_init(struct axdz_zq_service *service, uintptr_t base);
int axdz_zq_claim(struct axdz_zq_service *service, uint32_t index,
		  const axdz_queue_cfg_t *cfg, struct axdz_zq_handle *handle);
int axdz_zq_enable(const struct axdz_zq_handle *handle);
int axdz_zq_stop(const struct axdz_zq_handle *handle, uint32_t timeout_us);
int axdz_zq_reset(const struct axdz_zq_handle *handle, uint32_t timeout_us,
		  struct axdz_zq_reclaimed *reclaimed);
/* Reconfigure after RESET. The service assigns the next epoch. */
int axdz_zq_reconfigure(const struct axdz_zq_handle *handle, const axdz_queue_cfg_t *cfg);
/* Release a reset queue after handling the sequences returned by reset. */
int axdz_zq_release(const struct axdz_zq_handle *handle);

/* Publish the entire batch with one doorbell or return a full/state error. */
int axdz_zq_submit(const struct axdz_zq_handle *handle, const axdz_pkt_sq_t *entries,
		   uint32_t count);
/* Copy verified completions and return their credits. completed is valid
 * even if a later entry in the batch is malformed and the call faults.
 */
int axdz_zq_reap(const struct axdz_zq_handle *handle, axdz_pkt_cq_t *entries,
		 uint32_t capacity, uint32_t *completed);

int axdz_zq_irq_global(struct axdz_zq_service *service, bool enable);
int axdz_zq_irq_route(struct axdz_zq_service *service, uint32_t queue, uint32_t vector);
/* For a level IRQ, mask the interrupt-controller line in the ISR before
 * scheduling owners. Reenable it after the owners have acked and rearmed.
 */
uint32_t axdz_zq_irq_pending(const struct axdz_zq_service *service);
int axdz_zq_irq_ack(const struct axdz_zq_handle *handle, uint32_t *causes);
int axdz_zq_irq_arm(const struct axdz_zq_handle *handle, uint32_t mask);

#ifdef __cplusplus
}
#endif
#endif
