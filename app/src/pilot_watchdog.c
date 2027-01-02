/* SPDX-License-Identifier: Apache-2.0 */
#include "pilot_watchdog.h"

#include <zephyr/drivers/hwinfo.h>
#include <zephyr/drivers/watchdog.h>

int pilot_watchdog_start(const struct device *watchdog, bool *start_in_fault)
{
    const struct wdt_timeout_cfg timeout = {
        .window = {.min = 0, .max = 1000},
        .flags = WDT_FLAG_RESET_SOC,
    };
    uint32_t cause;

    *start_in_fault = true;
    int ret = hwinfo_get_reset_cause(&cause);
    if (ret < 0) {
        return ret;
    }
    if (!device_is_ready(watchdog)) {
        return -ENODEV;
    }
    int channel = wdt_install_timeout(watchdog, &timeout);
    if (channel < 0) {
        return channel;
    }
    /* Keep counting in sleep and during debugger halts. */
    ret = wdt_setup(watchdog, 0);
    if (ret < 0) {
        return ret;
    }
    *start_in_fault = (cause & (RESET_WATCHDOG | RESET_CPU_LOCKUP)) != 0;
    return channel;
}
