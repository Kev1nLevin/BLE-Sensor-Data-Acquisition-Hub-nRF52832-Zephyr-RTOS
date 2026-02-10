/**
 * @file imu_driver.c
 * @brief SPI-based IMU driver implementation (ICM-42688-P compatible)
 *
 * Communicates with the IMU over SPI at up to 24 MHz. Handles register
 * access, burst reads, FIFO management, and power mode transitions.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_driver.h"
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include <string.h>

LOG_MODULE_REGISTER(imu_driver, CONFIG_LOG_DEFAULT_LEVEL);

/* -------------------------------------------------------------------------
 * SPI Device Configuration
 * ----------------------------------------------------------------------- */

#define IMU_SPI_NODE    DT_NODELABEL(imu_spi)
#define IMU_SPI_CS_NODE DT_NODELABEL(imu_cs)

static const struct device *spi_dev;
static struct spi_config spi_cfg;
static struct spi_cs_control spi_cs;

static struct imu_config current_config;
static struct imu_scale  current_scale;
static bool initialized;

/* -------------------------------------------------------------------------
 * Low-Level SPI Helpers
 * ----------------------------------------------------------------------- */

/**
 * @brief Write a single register
 */
static enum hub_status imu_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t tx_buf[2] = { reg & 0x7F, val };

    struct spi_buf tx = { .buf = tx_buf, .len = 2 };
    struct spi_buf_set tx_set = { .buffers = &tx, .count = 1 };

    int ret = spi_write(spi_dev, &spi_cfg, &tx_set);
    if (ret < 0) {
        LOG_ERR("SPI write failed: reg=0x%02X, err=%d", reg, ret);
        return HUB_ERR_SPI;
    }

    return HUB_OK;
}

/**
 * @brief Read a single register
 */
static enum hub_status imu_read_reg(uint8_t reg, uint8_t *val)
{
    uint8_t tx_buf[2] = { reg | IMU_SPI_READ_BIT, 0x00 };
    uint8_t rx_buf[2] = { 0 };

    struct spi_buf tx = { .buf = tx_buf, .len = 2 };
    struct spi_buf_set tx_set = { .buffers = &tx, .count = 1 };
    struct spi_buf rx = { .buf = rx_buf, .len = 2 };
    struct spi_buf_set rx_set = { .buffers = &rx, .count = 1 };

    int ret = spi_transceive(spi_dev, &spi_cfg, &tx_set, &rx_set);
    if (ret < 0) {
        LOG_ERR("SPI read failed: reg=0x%02X, err=%d", reg, ret);
        return HUB_ERR_SPI;
    }

    *val = rx_buf[1];
    return HUB_OK;
}

/**
 * @brief Burst read multiple registers
 */
static enum hub_status imu_burst_read(uint8_t start_reg, uint8_t *data,
                                       uint16_t len)
{
    uint8_t tx_hdr = start_reg | IMU_SPI_READ_BIT;

    struct spi_buf tx_bufs[2] = {
        { .buf = &tx_hdr, .len = 1 },
        { .buf = NULL,     .len = len }, /* Clock out dummy bytes */
    };
    struct spi_buf_set tx_set = { .buffers = tx_bufs, .count = 2 };

    uint8_t rx_hdr;
    struct spi_buf rx_bufs[2] = {
        { .buf = &rx_hdr, .len = 1 },   /* Discard first byte */
        { .buf = data,    .len = len },
    };
    struct spi_buf_set rx_set = { .buffers = rx_bufs, .count = 2 };

    int ret = spi_transceive(spi_dev, &spi_cfg, &tx_set, &rx_set);
    if (ret < 0) {
        LOG_ERR("SPI burst read failed: reg=0x%02X, len=%u, err=%d",
                start_reg, len, ret);
        return HUB_ERR_SPI;
    }

    return HUB_OK;
}

/* -------------------------------------------------------------------------
 * Scale Factor Calculation
 * ----------------------------------------------------------------------- */

static void compute_scales(const struct imu_config *cfg)
{
    /* Accelerometer: LSB to m/s² */
    switch (cfg->accel_range) {
    case IMU_ACCEL_RANGE_2G:  current_scale.accel_scale = 9.80665f / 16384.0f; break;
    case IMU_ACCEL_RANGE_4G:  current_scale.accel_scale = 9.80665f / 8192.0f;  break;
    case IMU_ACCEL_RANGE_8G:  current_scale.accel_scale = 9.80665f / 4096.0f;  break;
    case IMU_ACCEL_RANGE_16G: current_scale.accel_scale = 9.80665f / 2048.0f;  break;
    }

    /* Gyroscope: LSB to rad/s */
    switch (cfg->gyro_range) {
    case IMU_GYRO_RANGE_250DPS:  current_scale.gyro_scale = 0.017453f / 131.0f;  break;
    case IMU_GYRO_RANGE_500DPS:  current_scale.gyro_scale = 0.017453f / 65.5f;   break;
    case IMU_GYRO_RANGE_1000DPS: current_scale.gyro_scale = 0.017453f / 32.8f;   break;
    case IMU_GYRO_RANGE_2000DPS: current_scale.gyro_scale = 0.017453f / 16.4f;   break;
    }
}

/* -------------------------------------------------------------------------
 * Public API
 * ----------------------------------------------------------------------- */

enum hub_status imu_init(const struct imu_config *cfg)
{
    if (!cfg) {
        return HUB_ERR_INVALID_PARAM;
    }

    /* Get SPI device */
    spi_dev = DEVICE_DT_GET(DT_NODELABEL(spi1));
    if (!device_is_ready(spi_dev)) {
        LOG_ERR("SPI device not ready");
        return HUB_ERR_SPI;
    }

    /* Configure SPI: Mode 0 (CPOL=0, CPHA=0), 8 MHz initial */
    spi_cfg.frequency  = 8000000U;
    spi_cfg.operation  = SPI_WORD_SET(8) | SPI_TRANSFER_MSB |
                         SPI_OP_MODE_MASTER;
    spi_cfg.slave      = 0;

    /* CS pin setup via devicetree (if available) */
#if DT_NODE_HAS_STATUS(IMU_SPI_CS_NODE, okay)
    spi_cs.gpio = GPIO_DT_SPEC_GET(IMU_SPI_CS_NODE, gpios);
    spi_cs.delay = 0;
    spi_cfg.cs = &spi_cs;
#else
    spi_cfg.cs = NULL;
#endif

    /* Soft reset */
    enum hub_status status = imu_write_reg(IMU_REG_DEVICE_CONFIG, 0x01);
    if (status != HUB_OK) {
        return status;
    }
    k_msleep(10); /* Wait for reset */

    /* Verify WHO_AM_I */
    uint8_t who_am_i;
    status = imu_read_reg(IMU_REG_WHO_AM_I, &who_am_i);
    if (status != HUB_OK) {
        return status;
    }

    if (who_am_i != IMU_EXPECTED_WHO_AM_I) {
        LOG_ERR("WHO_AM_I mismatch: expected 0x%02X, got 0x%02X",
                IMU_EXPECTED_WHO_AM_I, who_am_i);
        return HUB_ERR_IMU;
    }

    LOG_INF("IMU detected: WHO_AM_I=0x%02X", who_am_i);

    /* Configure accelerometer */
    uint8_t accel_cfg = (cfg->accel_range << 5) | (cfg->odr & 0x0F);
    status = imu_write_reg(IMU_REG_ACCEL_CONFIG0, accel_cfg);
    if (status != HUB_OK) return status;

    /* Configure gyroscope */
    uint8_t gyro_cfg = (cfg->gyro_range << 5) | (cfg->odr & 0x0F);
    status = imu_write_reg(IMU_REG_GYRO_CONFIG0, gyro_cfg);
    if (status != HUB_OK) return status;

    /* Enable accel + gyro in low-noise mode */
    status = imu_write_reg(IMU_REG_PWR_MGMT0, 0x0F);
    if (status != HUB_OK) return status;

    k_msleep(50); /* Startup time for accel + gyro */

    /* Configure FIFO if requested */
    if (cfg->fifo_enabled) {
        /* Enable FIFO stream mode with accel + gyro packets */
        status = imu_write_reg(IMU_REG_FIFO_CONFIG, 0x40);
        if (status != HUB_OK) return status;

        /* Enable accel + gyro data in FIFO, set packet size */
        status = imu_write_reg(IMU_REG_FIFO_CONFIG1, 0x07);
        if (status != HUB_OK) return status;
    }

    /* Bump SPI speed now that IMU is configured */
    spi_cfg.frequency = 24000000U;

    memcpy(&current_config, cfg, sizeof(struct imu_config));
    compute_scales(cfg);
    initialized = true;

    LOG_INF("IMU initialized: ODR=0x%02X, accel=%dG, gyro=%ddps",
            cfg->odr,
            2 << (3 - cfg->accel_range),
            250 << (3 - cfg->gyro_range));

    return HUB_OK;
}

enum hub_status imu_read_sample(struct imu_sample *sample)
{
    if (!initialized || !sample) {
        return HUB_ERR_IMU;
    }

    /*
     * Burst read 12 bytes starting at ACCEL_DATA_X1:
     *   [AX_H, AX_L, AY_H, AY_L, AZ_H, AZ_L,
     *    GX_H, GX_L, GY_H, GY_L, GZ_H, GZ_L]
     */
    uint8_t raw[12];
    enum hub_status status = imu_burst_read(IMU_REG_ACCEL_DATA_X1, raw, 12);
    if (status != HUB_OK) {
        return status;
    }

    /* Parse big-endian 16-bit values */
    sample->accel.x = (int16_t)((raw[0]  << 8) | raw[1]);
    sample->accel.y = (int16_t)((raw[2]  << 8) | raw[3]);
    sample->accel.z = (int16_t)((raw[4]  << 8) | raw[5]);
    sample->gyro.x  = (int16_t)((raw[6]  << 8) | raw[7]);
    sample->gyro.y  = (int16_t)((raw[8]  << 8) | raw[9]);
    sample->gyro.z  = (int16_t)((raw[10] << 8) | raw[11]);

    /* Timestamp is set by caller (sensor pipeline) */

    return HUB_OK;
}

int imu_read_fifo(struct imu_sample *samples, uint32_t max_count)
{
    if (!initialized || !samples) {
        return -1;
    }

    /* Read FIFO count */
    uint8_t count_h, count_l;
    if (imu_read_reg(IMU_REG_FIFO_COUNT_H, &count_h) != HUB_OK ||
        imu_read_reg(IMU_REG_FIFO_COUNT_L, &count_l) != HUB_OK) {
        return -1;
    }

    uint16_t fifo_count = ((uint16_t)count_h << 8) | count_l;

    /* Each FIFO packet: 16 bytes (header + accel + gyro + temp) */
    uint16_t packets = fifo_count / 16;
    if (packets > max_count) {
        packets = max_count;
    }

    for (uint16_t i = 0; i < packets; i++) {
        uint8_t packet[16];
        enum hub_status status = imu_burst_read(IMU_REG_FIFO_DATA,
                                                 packet, 16);
        if (status != HUB_OK) {
            return (int)i;
        }

        /* FIFO packet format: [HDR, AX_H, AX_L, AY_H, AY_L, AZ_H, AZ_L,
         *                       GX_H, GX_L, GY_H, GY_L, GZ_H, GZ_L,
         *                       TEMP, TS_H, TS_L] */
        samples[i].accel.x = (int16_t)((packet[1]  << 8) | packet[2]);
        samples[i].accel.y = (int16_t)((packet[3]  << 8) | packet[4]);
        samples[i].accel.z = (int16_t)((packet[5]  << 8) | packet[6]);
        samples[i].gyro.x  = (int16_t)((packet[7]  << 8) | packet[8]);
        samples[i].gyro.y  = (int16_t)((packet[9]  << 8) | packet[10]);
        samples[i].gyro.z  = (int16_t)((packet[11] << 8) | packet[12]);

        /* Use FIFO timestamp if available, otherwise set by pipeline */
        samples[i].timestamp_us = ((uint32_t)packet[14] << 8) | packet[15];
    }

    return (int)packets;
}

const struct imu_scale *imu_get_scale(void)
{
    return &current_scale;
}

enum hub_status imu_enter_low_power(void)
{
    if (!initialized) return HUB_ERR_IMU;

    /* Disable gyro, set accel to low-power mode */
    enum hub_status status = imu_write_reg(IMU_REG_PWR_MGMT0, 0x02);
    if (status != HUB_OK) return status;

    /* Reduce SPI clock */
    spi_cfg.frequency = 1000000U;

    LOG_INF("IMU entering low-power mode (accel-only)");
    return HUB_OK;
}

enum hub_status imu_exit_low_power(void)
{
    if (!initialized) return HUB_ERR_IMU;

    /* Re-enable accel + gyro low-noise mode */
    enum hub_status status = imu_write_reg(IMU_REG_PWR_MGMT0, 0x0F);
    if (status != HUB_OK) return status;

    k_msleep(50); /* Gyro startup */
    spi_cfg.frequency = 24000000U;

    LOG_INF("IMU resumed full-rate operation");
    return HUB_OK;
}

enum hub_status imu_self_test(void)
{
    if (!initialized) return HUB_ERR_IMU;

    LOG_INF("Running IMU self-test...");

    /* Read baseline samples */
    struct imu_sample baseline;
    enum hub_status status = imu_read_sample(&baseline);
    if (status != HUB_OK) return status;

    /* Enable self-test on accel */
    status = imu_write_reg(IMU_REG_SIGNAL_PATH_RST, 0x08);
    if (status != HUB_OK) return status;
    k_msleep(100);

    struct imu_sample st_sample;
    status = imu_read_sample(&st_sample);
    if (status != HUB_OK) return status;

    /* Disable self-test */
    imu_write_reg(IMU_REG_SIGNAL_PATH_RST, 0x00);
    k_msleep(50);

    /* Verify self-test response (simplified check) */
    int16_t diff_x = st_sample.accel.x - baseline.accel.x;
    int16_t diff_y = st_sample.accel.y - baseline.accel.y;
    int16_t diff_z = st_sample.accel.z - baseline.accel.z;

    /* Self-test response should be > 225 mg (~460 LSB at ±2g) */
    int16_t threshold = 300;
    if (abs(diff_x) < threshold || abs(diff_y) < threshold ||
        abs(diff_z) < threshold) {
        LOG_ERR("Self-test FAILED: delta=[%d, %d, %d]",
                diff_x, diff_y, diff_z);
        return HUB_ERR_IMU;
    }

    LOG_INF("Self-test PASSED: delta=[%d, %d, %d]",
            diff_x, diff_y, diff_z);
    return HUB_OK;
}
