/* SPDX-License-Identifier: Apache-2.0 */
#include "cp_control.h"
#include "pilot_watchdog.h"

#include <zephyr/drivers/hwinfo.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/ztest.h>

/* QEMU has no Nordic WDT. Model expiry as a reset cause for the next boot. */
static uint32_t reset_cause;
static struct wdt_timeout_cfg installed;
static int setup_error;
static uint8_t setup_options;

int z_impl_hwinfo_get_reset_cause(uint32_t *cause)
{
    *cause = reset_cause;
    return 0;
}

static int install_timeout(const struct device *dev, const struct wdt_timeout_cfg *cfg)
{
    ARG_UNUSED(dev);
    installed = *cfg;
    return 1;
}

static void expire(struct k_timer *timer)
{
    ARG_UNUSED(timer);
    reset_cause = RESET_WATCHDOG;
}

static K_TIMER_DEFINE(deadline, expire, NULL);

static int feed(const struct device *dev, int channel)
{
    ARG_UNUSED(dev);
    if (channel != 1) {
        return -EINVAL;
    }
    k_timer_start(&deadline, K_MSEC(installed.window.max), K_NO_WAIT);
    return 0;
}

static int setup(const struct device *dev, uint8_t options)
{
    setup_options = options;
    return setup_error ? setup_error : feed(dev, 1);
}

static DEVICE_API(wdt, fake_api) = {
    .install_timeout = install_timeout,
    .setup = setup,
    .feed = feed,
};

DEVICE_DEFINE(test_watchdog, "test_watchdog", NULL, NULL, NULL, NULL, POST_KERNEL,
              CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &fake_api);

ZTEST(pilot, test_watchdog_stall_and_reset)
{
    const struct device *dev = DEVICE_GET(test_watchdog);
    bool fault;

    reset_cause = RESET_PIN;
    setup_error = 0;
    int channel = pilot_watchdog_start(dev, &fault);
    zassert_equal(channel, 1);
    zassert_false(fault);
    zassert_equal(installed.window.max, 1000);
    zassert_equal(installed.flags, WDT_FLAG_RESET_SOC);
    zassert_equal(setup_options, 0);
    zassert_ok(ac_charge_sm_init());
    zassert_ok(ac_charge_sm_post_event(AC_CHARGE_EVENT_EV_CONNECTED));
    zassert_ok(ac_charge_sm_step());
    zassert_equal(cp_command_get().percent, 50);

    k_msleep(600);
    zassert_ok(wdt_feed(dev, channel));
    k_msleep(600);
    zassert_equal(reset_cause, RESET_PIN);
    /* A stalled control loop no longer feeds the watchdog. */
    k_msleep(500);
    zassert_equal(reset_cause, RESET_WATCHDOG);
    zassert_equal(pilot_watchdog_start(dev, &fault), 1);
    k_timer_stop(&deadline);
    zassert_true(fault);
    zassert_ok(ac_charge_sm_init_fault());
    zassert_equal(ac_charge_sm_get_state(), AC_CHARGE_STATE_FAULT);
    zassert_equal(cp_command_get().percent, 0);
}

ZTEST(pilot, test_watchdog_setup_failure)
{
    bool fault = false;

    reset_cause = RESET_PIN;
    setup_error = -EIO;
    zassert_equal(pilot_watchdog_start(DEVICE_GET(test_watchdog), &fault), -EIO);
    zassert_true(fault);
}
