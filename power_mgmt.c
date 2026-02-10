/**
 * @file power_mgmt.c
 * @brief Power management using Zephyr's PM subsystem
 *
 * Coordinates power state transitions across all peripherals.
 * Uses Zephyr's device runtime PM to suspend/resume SPI, flash,
 * and radio between active periods.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "power_mgmt.h"
#include <zephyr/pm/pm.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/pm/policy.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(power_mgmt, CONFIG_LOG_DEFAULT_LEVEL);

/* -------------------------------------------------------------------------
 * State
 * ----------------------------------------------------------------------- */

static struct {
    enum power_profile profile;
    atomic_t           work_active;     /**< >0 prevents sleep */
    struct power_stats stats;
    uint32_t           last_active_ms;
    bool               initialized;
} pm_state;

/* -------------------------------------------------------------------------
 * Profile Parameters
 * ----------------------------------------------------------------------- */

struct profile_params {
    uint32_t idle_timeout_ms;
    bool     deep_sleep_allowed;
    bool     radio_sleep_idle;
    bool     gyro_enabled;
};

static const struct profile_params profiles[] = {
    [POWER_PROFILE_HIGH_PERF] = {
        .idle_timeout_ms   = 0,       /* Never idle */
        .deep_sleep_allowed = false,
        .radio_sleep_idle  = false,
        .gyro_enabled      = true,
    },
    [POWER_PROFILE_BALANCED] = {
        .idle_timeout_ms   = 500,
        .deep_sleep_allowed = true,
        .radio_sleep_idle  = false,
        .gyro_enabled      = true,
    },
    [POWER_PROFILE_LOW_POWER] = {
        .idle_timeout_ms   = 200,
        .deep_sleep_allowed = true,
        .radio_sleep_idle  = true,
        .gyro_enabled      = true,
    },
    [POWER_PROFILE_ULTRA_LOW] = {
        .idle_timeout_ms   = 100,
        .deep_sleep_allowed = true,
        .radio_sleep_idle  = true,
        .gyro_enabled      = false,   /* Accel only */
    },
};

/* -------------------------------------------------------------------------
 * PM Policy Callback
 *
 * Called by Zephyr's idle thread to determine the deepest
 * allowed sleep state.
 * ----------------------------------------------------------------------- */

/**
 * @brief PM state entry notification
 */
static void pm_state_entry(enum pm_state state)
{
    switch (state) {
    case PM_STATE_RUNTIME_IDLE:
        pm_state.stats.idle_time_ms += k_uptime_delta(
            (int64_t *)&pm_state.last_active_ms);
        break;

    case PM_STATE_SUSPEND_TO_IDLE:
    case PM_STATE_STANDBY:
        pm_state.stats.sleep_time_ms += k_uptime_delta(
            (int64_t *)&pm_state.last_active_ms);
        break;

    default:
        break;
    }
}

/**
 * @brief PM state exit notification
 */
static void pm_state_exit(enum pm_state state)
{
    pm_state.last_active_ms = k_uptime_get_32();
    pm_state.stats.wake_count++;
}

/* -------------------------------------------------------------------------
 * Public API
 * ----------------------------------------------------------------------- */

enum hub_status power_mgmt_init(enum power_profile profile)
{
    if (profile > POWER_PROFILE_ULTRA_LOW) {
        return HUB_ERR_INVALID_PARAM;
    }

    memset(&pm_state, 0, sizeof(pm_state));
    pm_state.profile       = profile;
    pm_state.last_active_ms = k_uptime_get_32();
    atomic_set(&pm_state.work_active, 0);

    const struct profile_params *p = &profiles[profile];

    /*
     * Configure PM policy constraints based on profile.
     * In High Performance mode, prevent any sleep.
     */
    if (!p->deep_sleep_allowed) {
        pm_policy_state_lock_get(PM_STATE_SUSPEND_TO_IDLE, PM_ALL_SUBSTATES);
        pm_policy_state_lock_get(PM_STATE_STANDBY, PM_ALL_SUBSTATES);
    }

    pm_state.initialized = true;

    LOG_INF("Power management initialized: profile=%d, idle_timeout=%ums",
            profile, p->idle_timeout_ms);

    return HUB_OK;
}

enum hub_status power_mgmt_set_profile(enum power_profile profile)
{
    if (profile > POWER_PROFILE_ULTRA_LOW) {
        return HUB_ERR_INVALID_PARAM;
    }

    const struct profile_params *old_p = &profiles[pm_state.profile];
    const struct profile_params *new_p = &profiles[profile];

    /* Release old locks */
    if (!old_p->deep_sleep_allowed) {
        pm_policy_state_lock_put(PM_STATE_SUSPEND_TO_IDLE, PM_ALL_SUBSTATES);
        pm_policy_state_lock_put(PM_STATE_STANDBY, PM_ALL_SUBSTATES);
    }

    /* Apply new locks */
    if (!new_p->deep_sleep_allowed) {
        pm_policy_state_lock_get(PM_STATE_SUSPEND_TO_IDLE, PM_ALL_SUBSTATES);
        pm_policy_state_lock_get(PM_STATE_STANDBY, PM_ALL_SUBSTATES);
    }

    pm_state.profile = profile;

    LOG_INF("Power profile changed to %d", profile);
    return HUB_OK;
}

void power_mgmt_work_begin(void)
{
    atomic_inc(&pm_state.work_active);
    pm_state.last_active_ms = k_uptime_get_32();

    /* Prevent idle while work is active */
    if (atomic_get(&pm_state.work_active) == 1) {
        pm_policy_state_lock_get(PM_STATE_RUNTIME_IDLE, PM_ALL_SUBSTATES);
    }
}

void power_mgmt_work_end(void)
{
    atomic_t prev = atomic_dec(&pm_state.work_active);

    if (prev <= 1) {
        atomic_set(&pm_state.work_active, 0);
        pm_policy_state_lock_put(PM_STATE_RUNTIME_IDLE, PM_ALL_SUBSTATES);
    }

    /* Track active time */
    uint32_t now = k_uptime_get_32();
    pm_state.stats.active_time_ms += now - pm_state.last_active_ms;
    pm_state.last_active_ms = now;
}

void power_mgmt_request_sleep(void)
{
    if (atomic_get(&pm_state.work_active) > 0) {
        LOG_DBG("Sleep requested but work is active");
        return;
    }

    LOG_DBG("Requesting system sleep");

    /* Let Zephyr's idle thread handle the actual transition */
    k_cpu_idle();
}

void power_mgmt_force_wake(void)
{
    pm_state.last_active_ms = k_uptime_get_32();
    pm_state.stats.wake_count++;
    LOG_DBG("Forced wake");
}

enum hub_status power_mgmt_suspend_device(const struct device *dev)
{
    if (!dev) return HUB_ERR_INVALID_PARAM;

#ifdef CONFIG_PM_DEVICE_RUNTIME
    int ret = pm_device_runtime_put(dev);
    if (ret < 0 && ret != -EALREADY) {
        LOG_WRN("Device suspend failed: %s, err=%d", dev->name, ret);
        return HUB_ERR_INVALID_PARAM;
    }
#else
    int ret = pm_device_action_run(dev, PM_DEVICE_ACTION_SUSPEND);
    if (ret < 0 && ret != -EALREADY) {
        LOG_WRN("Device suspend failed: %s, err=%d", dev->name, ret);
        return HUB_ERR_INVALID_PARAM;
    }
#endif

    LOG_DBG("Device suspended: %s", dev->name);
    return HUB_OK;
}

enum hub_status power_mgmt_resume_device(const struct device *dev)
{
    if (!dev) return HUB_ERR_INVALID_PARAM;

#ifdef CONFIG_PM_DEVICE_RUNTIME
    int ret = pm_device_runtime_get(dev);
    if (ret < 0 && ret != -EALREADY) {
        LOG_WRN("Device resume failed: %s, err=%d", dev->name, ret);
        return HUB_ERR_INVALID_PARAM;
    }
#else
    int ret = pm_device_action_run(dev, PM_DEVICE_ACTION_RESUME);
    if (ret < 0 && ret != -EALREADY) {
        LOG_WRN("Device resume failed: %s, err=%d", dev->name, ret);
        return HUB_ERR_INVALID_PARAM;
    }
#endif

    LOG_DBG("Device resumed: %s", dev->name);
    return HUB_OK;
}

void power_mgmt_get_stats(struct power_stats *stats)
{
    if (!stats) return;

    memcpy(stats, &pm_state.stats, sizeof(struct power_stats));

    /* Estimate average current based on time distribution */
    uint32_t total = stats->active_time_ms + stats->idle_time_ms +
                     stats->sleep_time_ms;
    if (total > 0) {
        /* Rough estimates for nRF52832:
         * Active (CPU + radio): ~8 mA
         * Idle (CPU WFI):       ~1.5 mA
         * Sleep (System OFF):   ~1.9 µA
         */
        uint64_t energy = (uint64_t)stats->active_time_ms * 8000 +
                          (uint64_t)stats->idle_time_ms * 1500 +
                          (uint64_t)stats->sleep_time_ms * 2;
        stats->avg_current_ua = (uint32_t)(energy / total);
    }
}

void power_mgmt_reset_stats(void)
{
    memset(&pm_state.stats, 0, sizeof(struct power_stats));
    pm_state.last_active_ms = k_uptime_get_32();
}
