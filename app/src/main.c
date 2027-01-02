/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <app_version.h>
#include <lib/ac_charge.h>

#ifdef CONFIG_BOARD_NRF52840DK
#include "pilot_watchdog.h"

#include <zephyr/drivers/hwinfo.h>
#include <zephyr/drivers/watchdog.h>

static const struct device *const watchdog = DEVICE_DT_GET(DT_ALIAS(watchdog0));
#endif

LOG_MODULE_REGISTER(main, CONFIG_APP_LOG_LEVEL);

int main(void)
{
    struct cp_measurement cp;
    int64_t last_capture = -1;
    bool start_in_fault = false;
    LOG_INF("Start ac_charge, version %s", APP_VERSION_STRING);

#ifdef CONFIG_BOARD_NRF52840DK
    int wdt_channel = pilot_watchdog_start(watchdog, &start_in_fault);
    if (wdt_channel < 0) {
        LOG_ERR("Watchdog unavailable: %d, keeping pilot stopped", wdt_channel);
    } else if (start_in_fault) {
        LOG_ERR("Watchdog or CPU lockup reset, starting with pilot stopped");
    }
#endif

    int ret = init_ac_charge(start_in_fault);
    if (ret < 0) {
        LOG_ERR("init ac_charge failed: %d", ret);
        if (ac_charge_sm_get_state() != AC_CHARGE_STATE_FAULT) {
            return ret;
        }
        /* Continue servicing failed stops and measuring the output. */
    }
#ifdef CONFIG_BOARD_NRF52840DK
    if (wdt_channel >= 0 && hwinfo_clear_reset_cause() < 0) {
        LOG_ERR("Failed to clear reset cause");
        ac_charge_sm_post_event(AC_CHARGE_EVENT_FAULT_DETECTED);
    }
#endif

    LOG_INF("470k bench model, bias %d mV, transitions %s", CONFIG_CP_BIAS_MV,
            IS_ENABLED(CONFIG_CP_BENCH_TRANSITIONS) ? "enabled" : "disabled");
    while (1) {
        ret = cp_sense_get_latest(&cp);
        bool fault = ac_charge_sm_get_state() == AC_CHARGE_STATE_FAULT;
        if (IS_ENABLED(CONFIG_CP_BENCH_TRANSITIONS) || fault) {
            if (ret == 0 && cp.captured_ms != last_capture) {
                last_capture = cp.captured_ms;
                ac_charge_sm_update_from_cp(&cp);
            } else if (ret < 0 && (ret != -EAGAIN || k_uptime_get() > 1000)) {
                if (fault) {
                    ac_charge_sm_update_from_cp(NULL);
                } else {
                    LOG_ERR("Pilot measurement unavailable: %d", ret);
                    ac_charge_sm_post_event(AC_CHARGE_EVENT_FAULT_DETECTED);
                }
            }
        }

        ret = ac_charge_sm_step();
        if (ret < 0) {
            LOG_ERR_RATELIMIT("ac_charge_sm_step failed: %d", ret);
        }

#ifdef CONFIG_BOARD_NRF52840DK
        /* Only the control loop can feed the watchdog, including when
         * actively handling a fault. An ADC thread cannot mask a stall.
         */
        if (wdt_channel >= 0) {
            ret = wdt_feed(watchdog, wdt_channel);
            if (ret < 0) {
                LOG_ERR("Watchdog feed failed: %d", ret);
                wdt_channel = -1;
                ac_charge_sm_post_event(AC_CHARGE_EVENT_FAULT_DETECTED);
                ac_charge_sm_step();
            }
        }
#endif
        k_sleep(K_MSEC(50));
    }
}
