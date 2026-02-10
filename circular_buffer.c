/**
 * @file circular_buffer.c
 * @brief Lock-free SPSC circular buffer implementation
 *
 * Uses atomic load/store with power-of-two masking for efficient
 * single-producer single-consumer operation without mutex overhead.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "circular_buffer.h"
#include <string.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(circ_buf, CONFIG_LOG_DEFAULT_LEVEL);

enum hub_status circ_buf_init(struct circ_buf *cb,
                               struct imu_sample *storage,
                               uint32_t capacity)
{
    if (!cb || !storage || capacity == 0) {
        return HUB_ERR_INVALID_PARAM;
    }

    /* Verify power-of-two */
    if ((capacity & (capacity - 1)) != 0) {
        LOG_ERR("Capacity %u is not a power of two", capacity);
        return HUB_ERR_INVALID_PARAM;
    }

    cb->buffer   = storage;
    cb->capacity = capacity;
    cb->mask     = capacity - 1;
    atomic_set(&cb->head, 0);
    atomic_set(&cb->tail, 0);
    atomic_set(&cb->overflow_count, 0);

    LOG_INF("Circular buffer initialized: capacity=%u, sample_size=%zu",
            capacity, sizeof(struct imu_sample));

    return HUB_OK;
}

enum hub_status circ_buf_push(struct circ_buf *cb,
                               const struct imu_sample *sample)
{
    uint32_t head = (uint32_t)atomic_get(&cb->head);
    uint32_t tail = (uint32_t)atomic_get(&cb->tail);

    /* Check if full: head is one behind tail (modular) */
    uint32_t next_head = (head + 1) & cb->mask;

    if (next_head == tail) {
        atomic_inc(&cb->overflow_count);
        return HUB_ERR_BUFFER_FULL;
    }

    memcpy(&cb->buffer[head], sample, sizeof(struct imu_sample));

    /* Memory barrier: ensure data is written before head advances */
    __DMB();
    atomic_set(&cb->head, next_head);

    return HUB_OK;
}

enum hub_status circ_buf_pop(struct circ_buf *cb,
                              struct imu_sample *out)
{
    uint32_t head = (uint32_t)atomic_get(&cb->head);
    uint32_t tail = (uint32_t)atomic_get(&cb->tail);

    if (head == tail) {
        return HUB_ERR_TIMEOUT; /* Empty */
    }

    memcpy(out, &cb->buffer[tail], sizeof(struct imu_sample));

    __DMB();
    atomic_set(&cb->tail, (tail + 1) & cb->mask);

    return HUB_OK;
}

uint32_t circ_buf_peek(struct circ_buf *cb,
                        struct imu_sample *out,
                        uint32_t count)
{
    uint32_t head = (uint32_t)atomic_get(&cb->head);
    uint32_t tail = (uint32_t)atomic_get(&cb->tail);
    uint32_t available = (head - tail) & cb->mask;

    if (count > available) {
        count = available;
    }

    for (uint32_t i = 0; i < count; i++) {
        uint32_t idx = (tail + i) & cb->mask;
        memcpy(&out[i], &cb->buffer[idx], sizeof(struct imu_sample));
    }

    return count;
}

void circ_buf_consume(struct circ_buf *cb, uint32_t count)
{
    uint32_t tail = (uint32_t)atomic_get(&cb->tail);
    uint32_t head = (uint32_t)atomic_get(&cb->head);
    uint32_t available = (head - tail) & cb->mask;

    if (count > available) {
        count = available;
    }

    atomic_set(&cb->tail, (tail + count) & cb->mask);
}

uint32_t circ_buf_count(const struct circ_buf *cb)
{
    uint32_t head = (uint32_t)atomic_get(&cb->head);
    uint32_t tail = (uint32_t)atomic_get(&cb->tail);
    return (head - tail) & cb->mask;
}

uint32_t circ_buf_free(const struct circ_buf *cb)
{
    return cb->capacity - 1 - circ_buf_count(cb);
}

void circ_buf_reset(struct circ_buf *cb)
{
    atomic_set(&cb->head, 0);
    atomic_set(&cb->tail, 0);
    LOG_DBG("Buffer reset");
}

uint32_t circ_buf_overflows(const struct circ_buf *cb)
{
    return (uint32_t)atomic_get(&cb->overflow_count);
}
