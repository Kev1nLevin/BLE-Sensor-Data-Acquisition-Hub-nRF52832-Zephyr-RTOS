/**
 * @file sensor_pipeline.c
 * @brief Sensor data pipeline: IMU → buffer → BLE TX + flash log
 *
 * Runs two threads:
 *   1. Sampling thread (high priority): Timer-driven IMU reads into ring buffer
 *   2. Processing thread (medium priority): Drains buffer to BLE + flash
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "sensor_pipeline.h"
#include "circular_buffer.h"
#include "imu_driver.h"
#include "ble_service.h"
#include "flash_logger.h"
#include "power_mgmt.h"
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/timing/timing.h>
#include <string.h>

LOG_MODULE_REGISTER(pipeline, CONFIG_LOG_DEFAULT_LEVEL);

/* -------------------------------------------------------------------------
 * Thread Configuration
 * ----------------------------------------------------------------------- */

#define SAMPLING_THREAD_STACK_SIZE  1024
#define SAMPLING_THREAD_PRIORITY   -1   /* Cooperative (high priority) */
#define PROCESSING_THREAD_STACK_SIZE 2048
#define PROCESSING_THREAD_PRIORITY   5   /* Preemptible */

K_THREAD_STACK_DEFINE(sampling_stack, SAMPLING_THREAD_STACK_SIZE);
K_THREAD_STACK_DEFINE(processing_stack, PROCESSING_THREAD_STACK_SIZE);

static struct k_thread sampling_thread;
static struct k_thread processing_thread;

/* Semaphore to wake processing thread when data is available */
static K_SEM_DEFINE(data_ready_sem, 0, 1);

/* -------------------------------------------------------------------------
 * State
 * ----------------------------------------------------------------------- */

static struct {
    struct pipeline_config config;
    struct pipeline_stats  stats;
    enum hub_state         state;
    bool                   running;

    /* Circular buffer */
    struct circ_buf        ring;
    struct imu_sample      ring_storage[CONFIG_CIRCULAR_BUFFER_CAPACITY];

    /* Batch assembly */
    uint8_t                batch_seq;
} pipeline;

/* -------------------------------------------------------------------------
 * Timestamp Utility
 * ----------------------------------------------------------------------- */

static uint32_t get_timestamp_us(void)
{
    return k_cyc_to_us_floor32(k_cycle_get_32());
}

/* -------------------------------------------------------------------------
 * Sampling Thread
 *
 * Timer-driven: reads IMU at configured rate and pushes to ring buffer.
 * Runs at cooperative priority for minimal jitter.
 * ----------------------------------------------------------------------- */

static void sampling_thread_fn(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    LOG_INF("Sampling thread started (rate=%u Hz)",
            pipeline.config.sampling_rate_hz);

    k_timeout_t interval = K_USEC(SAMPLING_INTERVAL_US);
    int64_t next_sample_time = k_uptime_ticks();

    while (pipeline.running) {
        power_mgmt_work_begin();

        struct imu_sample sample;
        sample.timestamp_us = get_timestamp_us();

        enum hub_status status = imu_read_sample(&sample);
        if (status == HUB_OK) {
            status = circ_buf_push(&pipeline.ring, &sample);
            if (status == HUB_ERR_BUFFER_FULL) {
                pipeline.stats.buffer_overflows++;
                if ((pipeline.stats.buffer_overflows % 100) == 1) {
                    LOG_WRN("Buffer overflow #%u",
                            pipeline.stats.buffer_overflows);
                }
            }

            pipeline.stats.samples_acquired++;

            /* Signal processing thread when a batch is ready */
            if (circ_buf_count(&pipeline.ring) >=
                pipeline.config.batch_size) {
                k_sem_give(&data_ready_sem);
            }
        } else {
            LOG_ERR("IMU read failed: %d", status);
        }

        power_mgmt_work_end();

        /* Precise timing: sleep until next sample interval */
        next_sample_time += k_us_to_ticks_ceil32(SAMPLING_INTERVAL_US);
        int64_t now = k_uptime_ticks();
        int64_t remaining = next_sample_time - now;

        if (remaining > 0) {
            k_sleep(K_TIMEOUT_ABS_TICKS(next_sample_time));
        } else {
            /* We're behind schedule - don't compound the delay */
            next_sample_time = now;
            k_yield();
        }
    }

    LOG_INF("Sampling thread stopped");
}

/* -------------------------------------------------------------------------
 * Processing Thread
 *
 * Drains ring buffer in batches, sends via BLE and/or logs to flash.
 * ----------------------------------------------------------------------- */

static void process_batch(void)
{
    struct ble_sensor_payload payload;
    payload.seq = pipeline.batch_seq++;
    payload.count = 0;

    /* Peek a batch of samples */
    uint32_t available = circ_buf_peek(
        &pipeline.ring,
        payload.samples,
        pipeline.config.batch_size);

    if (available == 0) {
        return;
    }

    payload.count = (uint8_t)available;

    uint32_t start_us = get_timestamp_us();

    /* BLE streaming */
    if (pipeline.config.streaming_enabled &&
        ble_service_is_connected()) {

        enum hub_status status =
            ble_service_notify_imu_data(&payload);

        if (status == HUB_OK) {
            pipeline.stats.samples_streamed += available;
            pipeline.stats.batches_sent++;
        } else {
            pipeline.stats.ble_tx_errors++;
        }
    }

    /* Flash logging */
    if (pipeline.config.logging_enabled) {
        uint32_t timestamp_ms = k_uptime_get_32();
        enum hub_status status = flash_logger_write(
            payload.samples, payload.count, timestamp_ms);

        if (status == HUB_OK) {
            pipeline.stats.samples_logged += available;
        } else {
            pipeline.stats.flash_write_errors++;
        }
    }

    /* Consume the samples we've processed */
    circ_buf_consume(&pipeline.ring, available);

    /* Latency tracking */
    uint32_t latency = get_timestamp_us() - start_us;
    if (latency > pipeline.stats.max_latency_us) {
        pipeline.stats.max_latency_us = latency;
    }

    /* Simple exponential moving average */
    pipeline.stats.avg_latency_us =
        (pipeline.stats.avg_latency_us * 7 + latency) / 8;
}

static void processing_thread_fn(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    LOG_INF("Processing thread started (batch_size=%u)",
            pipeline.config.batch_size);

    while (pipeline.running) {
        /* Wait for data or timeout (for periodic status updates) */
        k_sem_take(&data_ready_sem, K_MSEC(1000));

        if (!pipeline.running) break;

        power_mgmt_work_begin();

        /* Process all available batches */
        while (circ_buf_count(&pipeline.ring) >=
               pipeline.config.batch_size) {
            process_batch();
        }

        /* Periodic status update */
        struct ble_device_status status = {
            .state          = (uint8_t)pipeline.state,
            .battery_pct    = 100, /* TODO: Read ADC */
            .sample_count   = (uint16_t)(pipeline.stats.samples_acquired & 0xFFFF),
            .uptime_sec     = k_uptime_get_32() / 1000,
            .flash_used_bytes = flash_logger_bytes_used(),
            .overflow_count = pipeline.stats.buffer_overflows,
        };
        ble_service_update_status(&status);

        power_mgmt_work_end();
    }

    /* Drain remaining samples */
    while (circ_buf_count(&pipeline.ring) > 0) {
        process_batch();
    }

    LOG_INF("Processing thread stopped");
}

/* -------------------------------------------------------------------------
 * Public API
 * ----------------------------------------------------------------------- */

enum hub_status pipeline_init(const struct pipeline_config *cfg)
{
    if (!cfg) return HUB_ERR_INVALID_PARAM;

    memcpy(&pipeline.config, cfg, sizeof(struct pipeline_config));
    memset(&pipeline.stats, 0, sizeof(struct pipeline_stats));

    /* Initialize circular buffer */
    enum hub_status status = circ_buf_init(
        &pipeline.ring,
        pipeline.ring_storage,
        CONFIG_CIRCULAR_BUFFER_CAPACITY);

    if (status != HUB_OK) {
        LOG_ERR("Failed to init circular buffer");
        return status;
    }

    pipeline.state     = HUB_STATE_IDLE;
    pipeline.running   = false;
    pipeline.batch_seq = 0;

    LOG_INF("Pipeline initialized: rate=%uHz, batch=%u, stream=%u, log=%u",
            cfg->sampling_rate_hz, cfg->batch_size,
            cfg->streaming_enabled, cfg->logging_enabled);

    return HUB_OK;
}

enum hub_status pipeline_start(void)
{
    if (pipeline.running) {
        LOG_WRN("Pipeline already running");
        return HUB_OK;
    }

    pipeline.running = true;
    pipeline.state   = HUB_STATE_SAMPLING;

    /* Start sampling thread */
    k_thread_create(&sampling_thread, sampling_stack,
                    SAMPLING_THREAD_STACK_SIZE,
                    sampling_thread_fn, NULL, NULL, NULL,
                    SAMPLING_THREAD_PRIORITY, 0, K_NO_WAIT);
    k_thread_name_set(&sampling_thread, "imu_sample");

    /* Start processing thread */
    k_thread_create(&processing_thread, processing_stack,
                    PROCESSING_THREAD_STACK_SIZE,
                    processing_thread_fn, NULL, NULL, NULL,
                    PROCESSING_THREAD_PRIORITY, 0, K_NO_WAIT);
    k_thread_name_set(&processing_thread, "pipeline_proc");

    if (pipeline.config.streaming_enabled) {
        pipeline.state = HUB_STATE_STREAMING;
    }
    if (pipeline.config.logging_enabled) {
        pipeline.state = HUB_STATE_LOGGING;
    }

    LOG_INF("Pipeline started");
    return HUB_OK;
}

enum hub_status pipeline_stop(void)
{
    if (!pipeline.running) return HUB_OK;

    LOG_INF("Stopping pipeline...");

    pipeline.running = false;
    k_sem_give(&data_ready_sem); /* Wake processing thread */

    /* Wait for threads to exit */
    k_thread_join(&sampling_thread, K_MSEC(1000));
    k_thread_join(&processing_thread, K_MSEC(1000));

    /* Flush flash logger */
    flash_logger_flush();

    pipeline.state = HUB_STATE_IDLE;
    LOG_INF("Pipeline stopped. Stats: acquired=%u, streamed=%u, logged=%u, "
            "overflows=%u",
            pipeline.stats.samples_acquired,
            pipeline.stats.samples_streamed,
            pipeline.stats.samples_logged,
            pipeline.stats.buffer_overflows);

    return HUB_OK;
}

enum hub_status pipeline_reconfigure(const struct pipeline_config *cfg)
{
    if (!cfg) return HUB_ERR_INVALID_PARAM;

    bool was_running = pipeline.running;
    if (was_running) {
        pipeline_stop();
    }

    memcpy(&pipeline.config, cfg, sizeof(struct pipeline_config));
    circ_buf_reset(&pipeline.ring);

    LOG_INF("Pipeline reconfigured: rate=%uHz, batch=%u",
            cfg->sampling_rate_hz, cfg->batch_size);

    if (was_running) {
        return pipeline_start();
    }

    return HUB_OK;
}

void pipeline_get_stats(struct pipeline_stats *stats)
{
    if (stats) {
        memcpy(stats, &pipeline.stats, sizeof(struct pipeline_stats));
        stats->buffer_overflows = circ_buf_overflows(&pipeline.ring);
    }
}

void pipeline_reset_stats(void)
{
    memset(&pipeline.stats, 0, sizeof(struct pipeline_stats));
}

enum hub_state pipeline_get_state(void)
{
    return pipeline.state;
}
