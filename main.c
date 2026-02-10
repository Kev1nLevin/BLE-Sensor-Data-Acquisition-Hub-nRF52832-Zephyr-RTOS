/**
 * @file main.c
 * @brief BLE Sensor Data Acquisition Hub - Application Entry Point
 *
 * Initializes all subsystems and orchestrates the main application loop:
 *   1. Power management
 *   2. IMU driver (SPI)
 *   3. Flash logger (external SPI NOR)
 *   4. BLE GATT service
 *   5. Sensor data pipeline
 *
 * Target: nRF52832 (PCA10040)
 * RTOS: Zephyr
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/reboot.h>

#include "sensor_hub.h"
#include "imu_driver.h"
#include "ble_service.h"
#include "flash_logger.h"
#include "circular_buffer.h"
#include "sensor_pipeline.h"
#include "power_mgmt.h"

LOG_MODULE_REGISTER(main, CONFIG_LOG_DEFAULT_LEVEL);

/* -------------------------------------------------------------------------
 * LED Indicators (nRF52832-DK)
 * ----------------------------------------------------------------------- */

#define LED0_NODE DT_ALIAS(led0)
#define LED1_NODE DT_ALIAS(led1)

#if DT_NODE_HAS_STATUS(LED0_NODE, okay)
static const struct gpio_dt_spec led_status = GPIO_DT_SPEC_GET(LED0_NODE, gpios);
#endif

#if DT_NODE_HAS_STATUS(LED1_NODE, okay)
static const struct gpio_dt_spec led_ble = GPIO_DT_SPEC_GET(LED1_NODE, gpios);
#endif

static void leds_init(void)
{
#if DT_NODE_HAS_STATUS(LED0_NODE, okay)
    if (gpio_is_ready_dt(&led_status)) {
        gpio_pin_configure_dt(&led_status, GPIO_OUTPUT_INACTIVE);
    }
#endif
#if DT_NODE_HAS_STATUS(LED1_NODE, okay)
    if (gpio_is_ready_dt(&led_ble)) {
        gpio_pin_configure_dt(&led_ble, GPIO_OUTPUT_INACTIVE);
    }
#endif
}

static void led_set(const struct gpio_dt_spec *led, bool on)
{
    if (led && gpio_is_ready_dt(led)) {
        gpio_pin_set_dt(led, on ? 1 : 0);
    }
}

/* -------------------------------------------------------------------------
 * BLE Command Handler
 * ----------------------------------------------------------------------- */

static void on_ble_command(enum ble_command cmd, const uint8_t *data,
                            uint16_t len)
{
    switch (cmd) {
    case BLE_CMD_START_SAMPLING:
        LOG_INF("CMD: Start sampling");
        pipeline_start();
        break;

    case BLE_CMD_STOP_SAMPLING:
        LOG_INF("CMD: Stop sampling");
        pipeline_stop();
        break;

    case BLE_CMD_START_LOGGING: {
        LOG_INF("CMD: Enable flash logging");
        struct pipeline_config cfg = {
            .sampling_rate_hz  = CONFIG_SENSOR_SAMPLING_RATE_HZ,
            .batch_size        = CONFIG_SENSOR_BATCH_SIZE,
            .streaming_enabled = true,
            .logging_enabled   = true,
        };
        pipeline_reconfigure(&cfg);
        break;
    }

    case BLE_CMD_STOP_LOGGING: {
        LOG_INF("CMD: Disable flash logging");
        struct pipeline_config cfg = {
            .sampling_rate_hz  = CONFIG_SENSOR_SAMPLING_RATE_HZ,
            .batch_size        = CONFIG_SENSOR_BATCH_SIZE,
            .streaming_enabled = true,
            .logging_enabled   = false,
        };
        pipeline_reconfigure(&cfg);
        break;
    }

    case BLE_CMD_ERASE_FLASH:
        LOG_INF("CMD: Erase flash log");
        pipeline_stop();
        flash_logger_erase_all();
        pipeline_start();
        break;

    case BLE_CMD_DOWNLOAD_LOG:
        LOG_INF("CMD: Download flash log");
        /* TODO: Implement log download via BLE notifications */
        break;

    case BLE_CMD_RESET_DEVICE:
        LOG_INF("CMD: System reset");
        pipeline_stop();
        flash_logger_flush();
        k_msleep(100);
        sys_reboot(SYS_REBOOT_COLD);
        break;

    case BLE_CMD_SELF_TEST:
        LOG_INF("CMD: Self test");
        imu_self_test();
        break;

    default:
        LOG_WRN("Unknown command: 0x%02X", cmd);
        break;
    }
}

/* -------------------------------------------------------------------------
 * BLE Config Change Handler
 * ----------------------------------------------------------------------- */

static void on_ble_config_change(const struct ble_sensor_cfg *cfg)
{
    LOG_INF("Config change: rate=%u, accel=%u, gyro=%u",
            cfg->sampling_rate_hz, cfg->accel_range, cfg->gyro_range);

    struct pipeline_config pcfg = {
        .sampling_rate_hz  = cfg->sampling_rate_hz,
        .batch_size        = CONFIG_SENSOR_BATCH_SIZE,
        .streaming_enabled = cfg->streaming_enabled,
        .logging_enabled   = cfg->logging_enabled,
    };

    pipeline_reconfigure(&pcfg);
}

/* -------------------------------------------------------------------------
 * Main
 * ----------------------------------------------------------------------- */

int main(void)
{
    LOG_INF("========================================");
    LOG_INF("BLE Sensor Data Acquisition Hub v1.0");
    LOG_INF("Target: nRF52832 | Zephyr RTOS");
    LOG_INF("========================================");

    enum hub_status status;

    /* --- LED Init --- */
    leds_init();
#if DT_NODE_HAS_STATUS(LED0_NODE, okay)
    led_set(&led_status, true);
#endif

    /* --- Power Management --- */
    status = power_mgmt_init(POWER_PROFILE_BALANCED);
    if (status != HUB_OK) {
        LOG_ERR("Power management init failed: %d", status);
    }

    /* --- IMU Init --- */
    struct imu_config imu_cfg = {
        .accel_range    = IMU_ACCEL_RANGE_8G,
        .gyro_range     = IMU_GYRO_RANGE_1000DPS,
        .odr            = IMU_ODR_100HZ,
        .fifo_enabled   = false,
        .fifo_watermark = 0,
    };

    status = imu_init(&imu_cfg);
    if (status != HUB_OK) {
        LOG_ERR("IMU init failed: %d", status);
        LOG_ERR("Check SPI connection to IMU");
        /* Continue - BLE can still be useful for diagnostics */
    } else {
        LOG_INF("IMU: accel=±8g, gyro=±1000dps, ODR=100Hz");
    }

    /* --- Flash Logger --- */
    status = flash_logger_init();
    if (status != HUB_OK) {
        LOG_WRN("Flash logger unavailable (status=%d)", status);
        /* Non-fatal: continue without logging */
    }

    /* --- BLE Service --- */
    struct ble_service_cb ble_cb = {
        .on_command       = on_ble_command,
        .on_config_change = on_ble_config_change,
    };

    status = ble_service_init(&ble_cb);
    if (status != HUB_OK) {
        LOG_ERR("BLE init failed: %d", status);
#if DT_NODE_HAS_STATUS(LED0_NODE, okay)
        /* Error blink pattern */
        for (int i = 0; i < 10; i++) {
            led_set(&led_status, i & 1);
            k_msleep(200);
        }
#endif
        return -1;
    }

    status = ble_service_start_advertising();
    if (status != HUB_OK) {
        LOG_ERR("BLE advertising failed: %d", status);
    }

    /* --- Sensor Pipeline --- */
    struct pipeline_config pipe_cfg = {
        .sampling_rate_hz  = CONFIG_SENSOR_SAMPLING_RATE_HZ,
        .batch_size        = CONFIG_SENSOR_BATCH_SIZE,
        .streaming_enabled = true,
        .logging_enabled   = false,
    };

    status = pipeline_init(&pipe_cfg);
    if (status != HUB_OK) {
        LOG_ERR("Pipeline init failed: %d", status);
        return -1;
    }

    /* Auto-start sampling */
    pipeline_start();

    LOG_INF("System ready. Advertising as '%s'", CONFIG_BT_DEVICE_NAME);
    LOG_INF("Sampling at %u Hz, batch size %u",
            CONFIG_SENSOR_SAMPLING_RATE_HZ, CONFIG_SENSOR_BATCH_SIZE);

    /* --- Main Loop (status monitoring) --- */
    uint32_t loop_count = 0;

    while (1) {
        k_msleep(5000);

        /* Periodic status logging */
        struct pipeline_stats pstats;
        pipeline_get_stats(&pstats);

        struct power_stats pwrstats;
        power_mgmt_get_stats(&pwrstats);

        LOG_INF("[%u] samples=%u streamed=%u logged=%u overflows=%u "
                "ble_err=%u latency=%uus avg_I=%uuA",
                loop_count++,
                pstats.samples_acquired,
                pstats.samples_streamed,
                pstats.samples_logged,
                pstats.buffer_overflows,
                pstats.ble_tx_errors,
                pstats.avg_latency_us,
                pwrstats.avg_current_ua);

        /* LED heartbeat */
#if DT_NODE_HAS_STATUS(LED0_NODE, okay)
        led_set(&led_status, loop_count & 1);
#endif

#if DT_NODE_HAS_STATUS(LED1_NODE, okay)
        led_set(&led_ble, ble_service_is_connected());
#endif
    }

    return 0;
}
