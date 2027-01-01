/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <app_version.h>
#include <lib/ac_charge.h>

LOG_MODULE_REGISTER(main, CONFIG_APP_LOG_LEVEL);

int main(void)
{
    int ret;
    struct cp_measurement cp;
    int64_t last_capture = -1;
    LOG_INF("Start ac_charge, version %s", APP_VERSION_STRING);

    ret = init_ac_charge();
    if (ret < 0) {
        LOG_ERR("init ac_charge failed, ret: %d", ret);
        /* If both the initial command and the stop failed, keep
         * servicing FAULT until the driver accepts the stop.
         */
        if (ac_charge_sm_get_state() == AC_CHARGE_STATE_FAULT) {
            while (ac_charge_sm_step() < 0) {
                k_sleep(K_MSEC(50));
            }
        }
        return ret;
    }

    LOG_INF("470k bench model, bias %d mV, transitions %s", CONFIG_CP_BIAS_MV,
            IS_ENABLED(CONFIG_CP_BENCH_TRANSITIONS) ? "enabled" : "disabled");
    while (1) {
        ret = cp_sense_get_latest(&cp);
        if (IS_ENABLED(CONFIG_CP_BENCH_TRANSITIONS)) {
            if (ret == 0 && cp.captured_ms != last_capture) {
                last_capture = cp.captured_ms;
                ac_charge_sm_update_from_cp(&cp);
            } else if (ret < 0 && (ret != -EAGAIN || k_uptime_get() > 1000)) {
                if (ac_charge_sm_get_state() != AC_CHARGE_STATE_FAULT) {
                    LOG_ERR("Pilot measurement unavailable: %d", ret);
                    ac_charge_sm_post_event(AC_CHARGE_EVENT_FAULT_DETECTED);
                }
            }
        }

        ret = ac_charge_sm_step();
        if (ret < 0) {
            LOG_ERR_RATELIMIT("ac_charge_sm_step failed: %d", ret);
        }

        k_sleep(K_MSEC(50));
    }
}
