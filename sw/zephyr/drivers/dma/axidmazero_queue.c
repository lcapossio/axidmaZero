/* Author: Leonardo Capossio - bard0 design - hello@bard0.com */
/* Copyright (c) 2026 Leonardo Capossio */
/*
 * axidmaZero full-core packet queue service for Zephyr
 * SPDX-License-Identifier: Apache-2.0
 */
#include <string.h>
#include <zephyr/drivers/dma/axidmazero_queue.h>

static int lock_queue(const struct axdz_zq_handle *handle, struct axdz_zq_slot **slot)
{
	if (handle == NULL || handle->service == NULL || !handle->service->ready ||
	    handle->index >= AXDZ_ZQ_COUNT || k_is_in_isr()) {
		return AXDZ_E_INVAL;
	}

	*slot = &handle->service->slots[handle->index];
	k_mutex_lock(&(*slot)->lock, K_FOREVER);
	if (!(*slot)->claimed || (*slot)->lease != handle->lease) {
		k_mutex_unlock(&(*slot)->lock);
		return AXDZ_E_STATE;
	}
	return AXDZ_OK;
}

int axdz_zq_init(struct axdz_zq_service *service, uintptr_t base)
{
	int rc;

	if (service == NULL || k_is_in_isr()) {
		return AXDZ_E_INVAL;
	}
	memset(service, 0, sizeof(*service));
	rc = axdz_probe(&service->dev, base);
	if (rc != AXDZ_OK) {
		return rc;
	}
	if (service->dev.num_queues != AXDZ_ZQ_COUNT) {
		return AXDZ_E_UNSUPPORTED;
	}
	k_mutex_init(&service->irq_lock);
	for (uint32_t i = 0; i < AXDZ_ZQ_COUNT; i++) {
		k_mutex_init(&service->slots[i].lock);
		rc = axdz_queue_init(&service->slots[i].queue, &service->dev, i);
		if (rc != AXDZ_OK) {
			return rc;
		}
	}
	service->ready = true;
	return AXDZ_OK;
}

int axdz_zq_claim(struct axdz_zq_service *service, uint32_t index,
		  const axdz_queue_cfg_t *cfg, struct axdz_zq_handle *handle)
{
	struct axdz_zq_slot *slot;
	int rc;

	if (service == NULL || !service->ready || index >= AXDZ_ZQ_COUNT ||
	    cfg == NULL || handle == NULL || k_is_in_isr()) {
		return AXDZ_E_INVAL;
	}
	slot = &service->slots[index];
	k_mutex_lock(&slot->lock, K_FOREVER);
	rc = slot->claimed ? AXDZ_E_STATE : axdz_queue_configure(&slot->queue, cfg);
	if (rc == AXDZ_OK) {
		++slot->lease;
		slot->claimed = true;
		slot->configured = true;
		slot->cq_faulted = false;
		slot->epoch = cfg->epoch;
		*handle = (struct axdz_zq_handle){service, index, slot->lease};
	}
	k_mutex_unlock(&slot->lock);
	return rc;
}

int axdz_zq_enable(const struct axdz_zq_handle *handle)
{
	struct axdz_zq_slot *slot;
	int rc = lock_queue(handle, &slot);

	if (rc != AXDZ_OK) {
		return rc;
	}
	if (slot->cq_faulted) {
		rc = AXDZ_E_FAULT;
	} else {
		rc = slot->configured ? axdz_queue_enable(&slot->queue) : AXDZ_E_STATE;
	}
	if (rc == AXDZ_OK) {
		slot->accepting = true;
	}
	k_mutex_unlock(&slot->lock);
	return rc;
}

int axdz_zq_stop(const struct axdz_zq_handle *handle, uint32_t timeout_us)
{
	struct axdz_zq_slot *slot;
	int rc = lock_queue(handle, &slot);

	if (rc != AXDZ_OK) {
		return rc;
	}
	slot->accepting = false;
	rc = slot->configured ? axdz_queue_stop(&slot->queue, timeout_us) : AXDZ_E_STATE;
	k_mutex_unlock(&slot->lock);
	return rc;
}

int axdz_zq_reset(const struct axdz_zq_handle *handle, uint32_t timeout_us,
		  struct axdz_zq_reclaimed *reclaimed)
{
	struct axdz_zq_slot *slot;
	struct axdz_zq_reclaimed pending;
	uint32_t state;
	int rc;

	if (reclaimed == NULL) {
		return AXDZ_E_INVAL;
	}
	rc = lock_queue(handle, &slot);
	if (rc != AXDZ_OK) {
		return rc;
	}
	if (!slot->configured) {
		k_mutex_unlock(&slot->lock);
		return AXDZ_E_STATE;
	}
	state = axdz_queue_state(&slot->queue);
	if (state == AXDZ_QSTATE_RUNNING || state == AXDZ_QSTATE_STOPPING) {
		k_mutex_unlock(&slot->lock);
		return AXDZ_E_STATE;
	}
	pending = (struct axdz_zq_reclaimed){slot->queue.sq_released, slot->queue.sq_producer};
	slot->accepting = false;
	rc = axdz_queue_reset(&slot->queue, timeout_us);
	if (rc == AXDZ_OK) {
		axdz_queue_irq_mask(&slot->queue, 0);
		*reclaimed = pending;
		slot->configured = false;
		slot->cq_faulted = false;
	}
	k_mutex_unlock(&slot->lock);
	return rc;
}

int axdz_zq_reconfigure(const struct axdz_zq_handle *handle, const axdz_queue_cfg_t *cfg)
{
	struct axdz_zq_slot *slot;
	axdz_queue_cfg_t next;
	int rc;

	if (cfg == NULL) {
		return AXDZ_E_INVAL;
	}
	rc = lock_queue(handle, &slot);
	if (rc != AXDZ_OK) {
		return rc;
	}
	next = *cfg;
	next.epoch = axdz_has_cap(slot->queue.dev, AXDZ_CAP_EPOCH_ECHO) ? slot->epoch + 1u : 0u;
	rc = slot->configured ? AXDZ_E_STATE : axdz_queue_configure(&slot->queue, &next);
	if (rc == AXDZ_OK) {
		slot->epoch = next.epoch;
		slot->configured = true;
	}
	k_mutex_unlock(&slot->lock);
	return rc;
}

int axdz_zq_release(const struct axdz_zq_handle *handle)
{
	struct axdz_zq_slot *slot;
	int rc = lock_queue(handle, &slot);

	if (rc != AXDZ_OK) {
		return rc;
	}
	if (slot->configured) {
		rc = AXDZ_E_STATE;
	} else {
		slot->claimed = false;
	}
	k_mutex_unlock(&slot->lock);
	return rc;
}

int axdz_zq_submit(const struct axdz_zq_handle *handle, const axdz_pkt_sq_t *entries,
		   uint32_t count)
{
	struct axdz_zq_slot *slot;
	axdz_queue_t *queue;
	uint32_t first;
	int rc;

	if (entries == NULL || count == 0u) {
		return AXDZ_E_INVAL;
	}
	rc = lock_queue(handle, &slot);
	if (rc != AXDZ_OK) {
		return rc;
	}
	queue = &slot->queue;
	if (!slot->accepting || axdz_queue_state(queue) != AXDZ_QSTATE_RUNNING) {
		rc = AXDZ_E_STATE;
	} else if (count > axdz_sq_space(queue)) {
		rc = AXDZ_E_FULL;
	} else {
		first = queue->sq_producer;
		for (uint32_t i = 0; i < count && rc == AXDZ_OK; i++) {
			rc = axdz_pkt_submit(queue, &entries[i]);
		}
		if (rc == AXDZ_OK) {
			axdz_doorbell(queue);
		} else {
			queue->sq_producer = first;
		}
	}
	k_mutex_unlock(&slot->lock);
	return rc;
}

int axdz_zq_reap(const struct axdz_zq_handle *handle, axdz_pkt_cq_t *entries,
		 uint32_t capacity, uint32_t *completed)
{
	struct axdz_zq_slot *slot;
	int rc;

	if (completed == NULL || entries == NULL || capacity == 0u) {
		return AXDZ_E_INVAL;
	}
	*completed = 0;
	rc = lock_queue(handle, &slot);
	if (rc != AXDZ_OK) {
		return rc;
	}
	if (!slot->configured) {
		rc = AXDZ_E_STATE;
	} else {
		while (*completed < capacity) {
			rc = axdz_pkt_poll(&slot->queue, &entries[*completed]);
			if (rc != AXDZ_OK) {
				break;
			}
			++*completed;
		}
		axdz_cq_release(&slot->queue, *completed);
		if (rc == AXDZ_E_EMPTY && *completed != 0u) {
			rc = AXDZ_OK;
		} else if (rc == AXDZ_E_FAULT) {
			slot->accepting = false;
			slot->cq_faulted = true;
		}
	}
	k_mutex_unlock(&slot->lock);
	return rc;
}

int axdz_zq_irq_global(struct axdz_zq_service *service, bool enable)
{
	if (service == NULL || !service->ready || k_is_in_isr()) {
		return AXDZ_E_INVAL;
	}
	k_mutex_lock(&service->irq_lock, K_FOREVER);
	axdz_irq_global(&service->dev, enable);
	k_mutex_unlock(&service->irq_lock);
	return AXDZ_OK;
}

uint32_t axdz_zq_irq_pending(const struct axdz_zq_service *service)
{
	return service != NULL && service->ready ? axdz_irq_pending(&service->dev) : 0u;
}

int axdz_zq_irq_route(struct axdz_zq_service *service, uint32_t queue, uint32_t vector)
{
	int rc;

	if (service == NULL || !service->ready || k_is_in_isr()) {
		return AXDZ_E_INVAL;
	}
	k_mutex_lock(&service->irq_lock, K_FOREVER);
	rc = axdz_irq_route(&service->dev, queue, vector);
	k_mutex_unlock(&service->irq_lock);
	return rc;
}

int axdz_zq_irq_ack(const struct axdz_zq_handle *handle, uint32_t *causes)
{
	struct axdz_zq_slot *slot;
	int rc;

	if (causes == NULL) {
		return AXDZ_E_INVAL;
	}
	rc = lock_queue(handle, &slot);
	if (rc != AXDZ_OK) {
		return rc;
	}
	if (slot->configured) {
		*causes = axdz_queue_irq_ack(&slot->queue);
	} else {
		rc = AXDZ_E_STATE;
	}
	k_mutex_unlock(&slot->lock);
	return rc;
}

int axdz_zq_irq_arm(const struct axdz_zq_handle *handle, uint32_t mask)
{
	struct axdz_zq_slot *slot;
	int rc = lock_queue(handle, &slot);

	if (rc != AXDZ_OK) {
		return rc;
	}
	if (slot->configured) {
		axdz_irq_arm(&slot->queue);
		axdz_queue_irq_mask(&slot->queue, mask);
	} else {
		rc = AXDZ_E_STATE;
	}
	k_mutex_unlock(&slot->lock);
	return rc;
}
