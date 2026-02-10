/**
 * @file ble_service.c
 * @brief BLE GATT service for IMU data streaming and device control
 *
 * Implements a custom GATT service with:
 *   - IMU data characteristic (Notify)
 *   - Sensor configuration characteristic (Read/Write)
 *   - Device status characteristic (Read/Notify)
 *   - Flash log download characteristic (Notify)
 *   - Command characteristic (Write)
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "ble_service.h"
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/logging/log.h>
#include <string.h>

LOG_MODULE_REGISTER(ble_service, CONFIG_LOG_DEFAULT_LEVEL);

/* -------------------------------------------------------------------------
 * State
 * ----------------------------------------------------------------------- */

static struct bt_conn *current_conn;
static bool notifications_enabled;
static bool status_notifications_enabled;
static bool log_notifications_enabled;

static struct ble_sensor_cfg   sensor_cfg;
static struct ble_device_status device_status;
static struct ble_service_cb   callbacks;

/* -------------------------------------------------------------------------
 * GATT Characteristic Callbacks
 * ----------------------------------------------------------------------- */

/* --- CCC Changed Callbacks --- */

static void imu_data_ccc_changed(const struct bt_gatt_attr *attr,
                                  uint16_t value)
{
    notifications_enabled = (value == BT_GATT_CCC_NOTIFY);
    LOG_INF("IMU data notifications %s",
            notifications_enabled ? "enabled" : "disabled");
}

static void status_ccc_changed(const struct bt_gatt_attr *attr,
                                uint16_t value)
{
    status_notifications_enabled = (value == BT_GATT_CCC_NOTIFY);
    LOG_DBG("Status notifications %s",
            status_notifications_enabled ? "enabled" : "disabled");
}

static void log_ccc_changed(const struct bt_gatt_attr *attr,
                             uint16_t value)
{
    log_notifications_enabled = (value == BT_GATT_CCC_NOTIFY);
    LOG_DBG("Flash log notifications %s",
            log_notifications_enabled ? "enabled" : "disabled");
}

/* --- Sensor Config Read/Write --- */

static ssize_t cfg_read(struct bt_conn *conn,
                         const struct bt_gatt_attr *attr,
                         void *buf, uint16_t len, uint16_t offset)
{
    return bt_gatt_attr_read(conn, attr, buf, len, offset,
                             &sensor_cfg, sizeof(sensor_cfg));
}

static ssize_t cfg_write(struct bt_conn *conn,
                          const struct bt_gatt_attr *attr,
                          const void *buf, uint16_t len,
                          uint16_t offset, uint8_t flags)
{
    if (offset + len > sizeof(sensor_cfg)) {
        return BT_GATT_ERR(BT_ATT_ERR_INVALID_OFFSET);
    }

    memcpy((uint8_t *)&sensor_cfg + offset, buf, len);

    LOG_INF("Config updated: rate=%uHz, accel=%u, gyro=%u, stream=%u, log=%u",
            sensor_cfg.sampling_rate_hz, sensor_cfg.accel_range,
            sensor_cfg.gyro_range, sensor_cfg.streaming_enabled,
            sensor_cfg.logging_enabled);

    if (callbacks.on_config_change) {
        callbacks.on_config_change(&sensor_cfg);
    }

    return len;
}

/* --- Device Status Read --- */

static ssize_t status_read(struct bt_conn *conn,
                            const struct bt_gatt_attr *attr,
                            void *buf, uint16_t len, uint16_t offset)
{
    return bt_gatt_attr_read(conn, attr, buf, len, offset,
                             &device_status, sizeof(device_status));
}

/* --- Command Write --- */

static ssize_t cmd_write(struct bt_conn *conn,
                          const struct bt_gatt_attr *attr,
                          const void *buf, uint16_t len,
                          uint16_t offset, uint8_t flags)
{
    if (len < 1) {
        return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN);
    }

    const uint8_t *data = buf;
    enum ble_command cmd = (enum ble_command)data[0];

    LOG_INF("Command received: 0x%02X (payload %u bytes)", cmd, len - 1);

    if (callbacks.on_command) {
        callbacks.on_command(cmd, data + 1, len - 1);
    }

    return len;
}

/* -------------------------------------------------------------------------
 * GATT Service Definition
 * ----------------------------------------------------------------------- */

BT_GATT_SERVICE_DEFINE(sensor_hub_svc,
    BT_GATT_PRIMARY_SERVICE(BT_UUID_SENSOR_HUB_SVC),

    /* IMU Data Characteristic (Notify only) */
    BT_GATT_CHARACTERISTIC(BT_UUID_IMU_DATA,
        BT_GATT_CHRC_NOTIFY,
        BT_GATT_PERM_NONE,
        NULL, NULL, NULL),
    BT_GATT_CCC(imu_data_ccc_changed,
        BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),

    /* Sensor Config Characteristic (Read/Write) */
    BT_GATT_CHARACTERISTIC(BT_UUID_SENSOR_CFG,
        BT_GATT_CHRC_READ | BT_GATT_CHRC_WRITE,
        BT_GATT_PERM_READ | BT_GATT_PERM_WRITE,
        cfg_read, cfg_write, &sensor_cfg),

    /* Device Status Characteristic (Read/Notify) */
    BT_GATT_CHARACTERISTIC(BT_UUID_DEVICE_STATUS,
        BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
        BT_GATT_PERM_READ,
        status_read, NULL, &device_status),
    BT_GATT_CCC(status_ccc_changed,
        BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),

    /* Flash Log Characteristic (Notify - bulk download) */
    BT_GATT_CHARACTERISTIC(BT_UUID_FLASH_LOG,
        BT_GATT_CHRC_NOTIFY,
        BT_GATT_PERM_NONE,
        NULL, NULL, NULL),
    BT_GATT_CCC(log_ccc_changed,
        BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),

    /* Command Characteristic (Write) */
    BT_GATT_CHARACTERISTIC(BT_UUID_COMMAND,
        BT_GATT_CHRC_WRITE | BT_GATT_CHRC_WRITE_WITHOUT_RESP,
        BT_GATT_PERM_WRITE,
        NULL, cmd_write, NULL),
);

/* -------------------------------------------------------------------------
 * Connection Callbacks
 * ----------------------------------------------------------------------- */

static void connected(struct bt_conn *conn, uint8_t err)
{
    if (err) {
        LOG_ERR("Connection failed (err 0x%02X)", err);
        return;
    }

    current_conn = bt_conn_ref(conn);
    LOG_INF("BLE connected");
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
    LOG_INF("BLE disconnected (reason 0x%02X)", reason);

    if (current_conn) {
        bt_conn_unref(current_conn);
        current_conn = NULL;
    }

    notifications_enabled = false;
    status_notifications_enabled = false;
    log_notifications_enabled = false;

    /* Auto-restart advertising */
    ble_service_start_advertising();
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
    .connected    = connected,
    .disconnected = disconnected,
};

/* -------------------------------------------------------------------------
 * Advertising Data
 * ----------------------------------------------------------------------- */

static const struct bt_data ad[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS,
                  BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR),
    BT_DATA_BYTES(BT_DATA_UUID128_ALL, BT_UUID_SENSOR_HUB_SVC_VAL),
};

static const struct bt_data sd[] = {
    BT_DATA(BT_DATA_NAME_COMPLETE,
            CONFIG_BT_DEVICE_NAME,
            sizeof(CONFIG_BT_DEVICE_NAME) - 1),
};

/* -------------------------------------------------------------------------
 * Public API
 * ----------------------------------------------------------------------- */

enum hub_status ble_service_init(const struct ble_service_cb *cb)
{
    if (cb) {
        memcpy(&callbacks, cb, sizeof(struct ble_service_cb));
    }

    /* Set default config */
    sensor_cfg.sampling_rate_hz  = CONFIG_SENSOR_SAMPLING_RATE_HZ;
    sensor_cfg.accel_range       = IMU_ACCEL_RANGE_8G;
    sensor_cfg.gyro_range        = IMU_GYRO_RANGE_1000DPS;
    sensor_cfg.streaming_enabled = 1;
    sensor_cfg.logging_enabled   = 0;

    int err = bt_enable(NULL);
    if (err) {
        LOG_ERR("Bluetooth init failed (err %d)", err);
        return HUB_ERR_BLE;
    }

    LOG_INF("BLE initialized");
    return HUB_OK;
}

enum hub_status ble_service_start_advertising(void)
{
    int err = bt_le_adv_start(BT_LE_ADV_CONN, ad, ARRAY_SIZE(ad),
                              sd, ARRAY_SIZE(sd));
    if (err) {
        LOG_ERR("Advertising failed to start (err %d)", err);
        return HUB_ERR_BLE;
    }

    LOG_INF("Advertising started");
    return HUB_OK;
}

enum hub_status ble_service_stop_advertising(void)
{
    int err = bt_le_adv_stop();
    if (err) {
        LOG_ERR("Advertising failed to stop (err %d)", err);
        return HUB_ERR_BLE;
    }
    return HUB_OK;
}

enum hub_status ble_service_notify_imu_data(
    const struct ble_sensor_payload *payload)
{
    if (!current_conn || !notifications_enabled) {
        return HUB_ERR_BLE;
    }

    /* Find the IMU data attribute in the GATT table */
    const struct bt_gatt_attr *attr =
        bt_gatt_find_by_uuid(sensor_hub_svc.attrs,
                             sensor_hub_svc.attr_count,
                             BT_UUID_IMU_DATA);
    if (!attr) {
        return HUB_ERR_BLE;
    }

    /* Calculate actual payload size based on sample count */
    uint16_t payload_len = offsetof(struct ble_sensor_payload, samples) +
                           (payload->count * sizeof(struct imu_sample));

    struct bt_gatt_notify_params params = {
        .attr = attr,
        .data = payload,
        .len  = payload_len,
    };

    int err = bt_gatt_notify_cb(current_conn, &params);
    if (err) {
        LOG_WRN("IMU notify failed (err %d)", err);
        return HUB_ERR_BLE;
    }

    return HUB_OK;
}

enum hub_status ble_service_update_status(
    const struct ble_device_status *status)
{
    memcpy(&device_status, status, sizeof(struct ble_device_status));

    if (!current_conn || !status_notifications_enabled) {
        return HUB_OK; /* Updated locally, just not notified */
    }

    const struct bt_gatt_attr *attr =
        bt_gatt_find_by_uuid(sensor_hub_svc.attrs,
                             sensor_hub_svc.attr_count,
                             BT_UUID_DEVICE_STATUS);
    if (!attr) {
        return HUB_ERR_BLE;
    }

    bt_gatt_notify(current_conn, attr, &device_status,
                   sizeof(device_status));
    return HUB_OK;
}

enum hub_status ble_service_send_log_chunk(const uint8_t *data, uint16_t len)
{
    if (!current_conn || !log_notifications_enabled) {
        return HUB_ERR_BLE;
    }

    const struct bt_gatt_attr *attr =
        bt_gatt_find_by_uuid(sensor_hub_svc.attrs,
                             sensor_hub_svc.attr_count,
                             BT_UUID_FLASH_LOG);
    if (!attr) {
        return HUB_ERR_BLE;
    }

    int err = bt_gatt_notify(current_conn, attr, data, len);
    if (err) {
        LOG_WRN("Log chunk notify failed (err %d)", err);
        return HUB_ERR_BLE;
    }

    return HUB_OK;
}

bool ble_service_is_connected(void)
{
    return current_conn != NULL;
}

uint16_t ble_service_get_mtu(void)
{
    if (!current_conn) {
        return 23; /* Default ATT MTU */
    }
    return bt_gatt_get_mtu(current_conn);
}
