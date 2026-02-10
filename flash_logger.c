/**
 * @file flash_logger.c
 * @brief Timestamped data logging to external SPI NOR flash
 *
 * Implements a circular log across flash sectors. Each entry carries
 * a CRC-16 for integrity verification. Sectors are erased in a
 * round-robin fashion to distribute wear.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "flash_logger.h"
#include <zephyr/drivers/flash.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/crc.h>
#include <string.h>

LOG_MODULE_REGISTER(flash_logger, CONFIG_LOG_DEFAULT_LEVEL);

/* -------------------------------------------------------------------------
 * Configuration
 * ----------------------------------------------------------------------- */

#define SECTOR_SIZE     CONFIG_FLASH_LOG_SECTOR_SIZE
#define MAX_SECTORS     CONFIG_FLASH_LOG_MAX_SECTORS
#define TOTAL_LOG_SIZE  (SECTOR_SIZE * MAX_SECTORS)
#define ENTRY_SIZE      sizeof(struct flash_log_entry)

/* How many entries fit in a sector */
#define ENTRIES_PER_SECTOR  (SECTOR_SIZE / ENTRY_SIZE)

/* -------------------------------------------------------------------------
 * State
 * ----------------------------------------------------------------------- */

static const struct device *flash_dev;
static bool initialized;

static struct {
    uint32_t write_sector;       /**< Current sector being written */
    uint32_t write_offset;       /**< Byte offset within current sector */
    uint32_t sequence;           /**< Monotonic sequence counter */
    uint32_t first_sequence;     /**< Oldest entry sequence */
    struct flash_log_stats stats;
} logger;

/* -------------------------------------------------------------------------
 * CRC-16 Helper
 * ----------------------------------------------------------------------- */

static uint16_t compute_entry_crc(const struct flash_log_entry *entry)
{
    /* CRC over everything except the CRC field itself */
    uint16_t crc = 0xFFFF;

    /* Header fields before CRC */
    crc = crc16_ccitt(crc, (const uint8_t *)&entry->header,
                      offsetof(struct flash_log_header, crc16));

    /* Header fields after CRC (reserved) */
    crc = crc16_ccitt(crc, (const uint8_t *)&entry->header._reserved,
                      sizeof(entry->header._reserved));

    /* Sample data */
    crc = crc16_ccitt(crc,
                      (const uint8_t *)entry->samples,
                      entry->header.sample_count * sizeof(struct imu_sample));

    return crc;
}

/* -------------------------------------------------------------------------
 * Low-Level Flash Helpers
 * ----------------------------------------------------------------------- */

static uint32_t sector_base_addr(uint32_t sector)
{
    return sector * SECTOR_SIZE;
}

static enum hub_status flash_erase_sector(uint32_t sector)
{
    uint32_t addr = sector_base_addr(sector);

    int ret = flash_erase(flash_dev, addr, SECTOR_SIZE);
    if (ret < 0) {
        LOG_ERR("Flash erase failed: sector=%u, err=%d", sector, ret);
        logger.stats.write_errors++;
        return HUB_ERR_FLASH;
    }

    logger.stats.erase_cycles++;
    LOG_DBG("Erased sector %u (addr=0x%08X)", sector, addr);
    return HUB_OK;
}

static enum hub_status flash_write_entry(uint32_t addr,
                                          const struct flash_log_entry *entry)
{
    int ret = flash_write(flash_dev, addr, entry, ENTRY_SIZE);
    if (ret < 0) {
        LOG_ERR("Flash write failed: addr=0x%08X, err=%d", addr, ret);
        logger.stats.write_errors++;
        return HUB_ERR_FLASH;
    }

    logger.stats.total_bytes_written += ENTRY_SIZE;
    return HUB_OK;
}

static enum hub_status flash_read_entry(uint32_t addr,
                                         struct flash_log_entry *entry)
{
    int ret = flash_read(flash_dev, addr, entry, ENTRY_SIZE);
    if (ret < 0) {
        LOG_ERR("Flash read failed: addr=0x%08X, err=%d", addr, ret);
        return HUB_ERR_FLASH;
    }
    return HUB_OK;
}

/* -------------------------------------------------------------------------
 * Sector Management
 * ----------------------------------------------------------------------- */

/**
 * @brief Advance to next sector, erasing if necessary
 */
static enum hub_status advance_sector(void)
{
    logger.write_sector = (logger.write_sector + 1) % MAX_SECTORS;
    logger.write_offset = 0;

    enum hub_status status = flash_erase_sector(logger.write_sector);
    if (status != HUB_OK) {
        return status;
    }

    logger.stats.sectors_used++;
    if (logger.stats.sectors_used > MAX_SECTORS) {
        logger.stats.sectors_used = MAX_SECTORS;
    }

    return HUB_OK;
}

/**
 * @brief Scan flash to find last valid entry and resume position
 */
static void scan_flash_state(void)
{
    uint32_t max_seq = 0;
    uint32_t min_seq = UINT32_MAX;
    uint32_t valid_entries = 0;
    uint32_t best_sector = 0;
    uint32_t best_offset = 0;

    struct flash_log_entry entry;

    for (uint32_t sector = 0; sector < MAX_SECTORS; sector++) {
        for (uint32_t offset = 0;
             offset + ENTRY_SIZE <= SECTOR_SIZE;
             offset += ENTRY_SIZE) {

            uint32_t addr = sector_base_addr(sector) + offset;
            if (flash_read_entry(addr, &entry) != HUB_OK) {
                continue;
            }

            if (entry.header.magic != FLASH_LOG_MAGIC ||
                entry.header.version != FLASH_LOG_VERSION) {
                continue;
            }

            /* Verify CRC */
            uint16_t expected_crc = compute_entry_crc(&entry);
            if (entry.header.crc16 != expected_crc) {
                logger.stats.crc_errors++;
                continue;
            }

            valid_entries++;

            if (entry.header.sequence >= max_seq) {
                max_seq = entry.header.sequence;
                best_sector = sector;
                best_offset = offset + ENTRY_SIZE;
            }

            if (entry.header.sequence < min_seq) {
                min_seq = entry.header.sequence;
            }
        }
    }

    logger.sequence      = (valid_entries > 0) ? max_seq + 1 : 0;
    logger.first_sequence = (valid_entries > 0) ? min_seq : 0;
    logger.write_sector  = best_sector;
    logger.write_offset  = best_offset;
    logger.stats.total_entries = valid_entries;

    /* Handle sector boundary */
    if (logger.write_offset >= SECTOR_SIZE) {
        logger.write_sector = (logger.write_sector + 1) % MAX_SECTORS;
        logger.write_offset = 0;
    }

    LOG_INF("Flash scan: %u valid entries, seq=[%u..%u], resume@sector %u+0x%X",
            valid_entries, logger.first_sequence, max_seq,
            logger.write_sector, logger.write_offset);
}

/* -------------------------------------------------------------------------
 * Public API
 * ----------------------------------------------------------------------- */

enum hub_status flash_logger_init(void)
{
    flash_dev = DEVICE_DT_GET_OR_NULL(DT_NODELABEL(ext_flash));
    if (!flash_dev || !device_is_ready(flash_dev)) {
        LOG_WRN("External flash not available - logging disabled");
        return HUB_ERR_FLASH;
    }

    memset(&logger, 0, sizeof(logger));
    scan_flash_state();
    initialized = true;

    LOG_INF("Flash logger initialized: %u sectors, %zu bytes/entry",
            MAX_SECTORS, ENTRY_SIZE);
    return HUB_OK;
}

enum hub_status flash_logger_write(const struct imu_sample *samples,
                                    uint8_t sample_count,
                                    uint32_t timestamp_ms)
{
    if (!initialized) return HUB_ERR_FLASH;
    if (!samples || sample_count == 0 || sample_count > FLASH_LOG_MAX_SAMPLES) {
        return HUB_ERR_INVALID_PARAM;
    }

    /* Check if we need to advance to next sector */
    if (logger.write_offset + ENTRY_SIZE > SECTOR_SIZE) {
        enum hub_status status = advance_sector();
        if (status != HUB_OK) return status;
    }

    /* Build log entry */
    struct flash_log_entry entry = { 0 };
    entry.header.magic        = FLASH_LOG_MAGIC;
    entry.header.version      = FLASH_LOG_VERSION;
    entry.header.sample_count = sample_count;
    entry.header.sequence     = logger.sequence;
    entry.header.timestamp_ms = timestamp_ms;

    memcpy(entry.samples, samples,
           sample_count * sizeof(struct imu_sample));

    /* Compute and set CRC */
    entry.header.crc16 = compute_entry_crc(&entry);

    /* Write to flash */
    uint32_t addr = sector_base_addr(logger.write_sector) +
                    logger.write_offset;

    enum hub_status status = flash_write_entry(addr, &entry);
    if (status != HUB_OK) return status;

    logger.sequence++;
    logger.write_offset += ENTRY_SIZE;
    logger.stats.total_entries++;

    return HUB_OK;
}

enum hub_status flash_logger_read(uint32_t sequence,
                                   struct flash_log_entry *entry)
{
    if (!initialized || !entry) return HUB_ERR_FLASH;

    /* Linear scan for the sequence (could be optimized with an index) */
    for (uint32_t sector = 0; sector < MAX_SECTORS; sector++) {
        for (uint32_t offset = 0;
             offset + ENTRY_SIZE <= SECTOR_SIZE;
             offset += ENTRY_SIZE) {

            uint32_t addr = sector_base_addr(sector) + offset;
            if (flash_read_entry(addr, entry) != HUB_OK) continue;

            if (entry->header.magic == FLASH_LOG_MAGIC &&
                entry->header.sequence == sequence) {

                uint16_t expected = compute_entry_crc(entry);
                if (entry->header.crc16 != expected) {
                    return HUB_ERR_FLASH;
                }
                return HUB_OK;
            }
        }
    }

    return HUB_ERR_FLASH; /* Not found */
}

uint32_t flash_logger_iterate(
    bool (*callback)(const struct flash_log_entry *entry, void *user_data),
    void *user_data)
{
    if (!initialized || !callback) return 0;

    uint32_t count = 0;
    struct flash_log_entry entry;

    for (uint32_t sector = 0; sector < MAX_SECTORS; sector++) {
        for (uint32_t offset = 0;
             offset + ENTRY_SIZE <= SECTOR_SIZE;
             offset += ENTRY_SIZE) {

            uint32_t addr = sector_base_addr(sector) + offset;
            if (flash_read_entry(addr, &entry) != HUB_OK) continue;

            if (entry.header.magic != FLASH_LOG_MAGIC) continue;

            uint16_t expected = compute_entry_crc(&entry);
            if (entry.header.crc16 != expected) {
                logger.stats.crc_errors++;
                continue;
            }

            count++;
            if (!callback(&entry, user_data)) {
                return count;
            }
        }
    }

    return count;
}

enum hub_status flash_logger_erase_all(void)
{
    if (!initialized) return HUB_ERR_FLASH;

    LOG_WRN("Erasing all flash log data (%u sectors)...", MAX_SECTORS);

    for (uint32_t sector = 0; sector < MAX_SECTORS; sector++) {
        enum hub_status status = flash_erase_sector(sector);
        if (status != HUB_OK) return status;
    }

    logger.write_sector   = 0;
    logger.write_offset   = 0;
    logger.sequence       = 0;
    logger.first_sequence = 0;
    logger.stats.total_entries = 0;

    LOG_INF("Flash log erased");
    return HUB_OK;
}

void flash_logger_get_stats(struct flash_log_stats *stats)
{
    if (stats) {
        memcpy(stats, &logger.stats, sizeof(struct flash_log_stats));
        stats->sectors_available = MAX_SECTORS - logger.stats.sectors_used;
    }
}

uint32_t flash_logger_bytes_used(void)
{
    return logger.stats.total_entries * ENTRY_SIZE;
}

bool flash_logger_is_full(void)
{
    uint32_t used_pct = (logger.stats.sectors_used * 100) / MAX_SECTORS;
    return used_pct >= CONFIG_FLASH_LOG_WATERMARK_PCT;
}

enum hub_status flash_logger_flush(void)
{
    /* Currently writes are synchronous, so flush is a no-op.
     * Would be needed if we add a write-back cache layer. */
    return HUB_OK;
}
