/* SPDX-License-Identifier: Apache-2.0 */
#include <zephyr/ztest.h>
#include "cp_decode.h"

static int16_t samples[CP_SAMPLE_COUNT];
static uint8_t duty;
static bool fail_pwm;

int set_duty_cycle_percent(uint8_t percent)
{
    if (fail_pwm && percent > 0) {
        return -EIO;
    }
    duty = percent;
    return 0;
}

/* Synthetic 12-bit samples for the 470k model, including deterministic noise. */
static struct cp_measurement capture(int high, int low, unsigned period)
{
    struct cp_measurement cp;
    for (unsigned i = 0; i < CP_SAMPLE_COUNT; i++) {
        bool positive = !period || i % period < period / 2;
        samples[i] = (positive ? high : low) + (int)(i % 7) - 3;
    }
    cp_decode(samples, 2944, &cp);
    return cp;
}

static void step(struct cp_measurement cp, enum ac_charge_state state, int percent)
{
    ac_charge_sm_update_from_cp(&cp);
    zassert_ok(ac_charge_sm_step());
    zassert_equal(ac_charge_sm_get_state(), state);
    zassert_equal(duty, percent);
}

ZTEST(pilot, test_divider)
{
    zassert_within(cp_from_pin_mv(2596, 2944), 11870, 10);
    zassert_within(cp_from_pin_mv(2385, 2944), 8900, 10);
    zassert_within(cp_from_pin_mv(2161, 2944), 5751, 10);
    zassert_within(cp_from_pin_mv(945, 2944), -11390, 10);
}

ZTEST(pilot, test_connect_ready_disconnect)
{
    zassert_ok(ac_charge_sm_init());
    step(capture(2953, 0, 0), AC_CHARGE_STATE_IDLE, 100);
    step(capture(2713, 0, 0), AC_CHARGE_STATE_CONNECTED, 50);
    struct cp_measurement cp = capture(2713, 1075, 20);
    zassert_equal(cp.frequency_hz, 1000);
    zassert_equal(cp.duty_per_mille, 500);
    step(cp, AC_CHARGE_STATE_CONNECTED, 50);
    step(capture(2459, 1075, 20), AC_CHARGE_STATE_READY, 50);
    step(cp, AC_CHARGE_STATE_CONNECTED, 50);
    step(capture(2953, 1075, 20), AC_CHARGE_STATE_IDLE, 100);
}

ZTEST(pilot, test_invalid)
{
    zassert_false(capture(2713, 1075, 40).valid);
    zassert_false(capture(2713, 1900, 20).valid);
    zassert_false(capture(4095, 1075, 20).valid);
    zassert_false(capture(2713, 0, 20).valid);
    zassert_ok(ac_charge_sm_init());
    step(capture(2713, 0, 0), AC_CHARGE_STATE_CONNECTED, 50);
    step(capture(2459, 0, 0), AC_CHARGE_STATE_FAULT, 0);
    step(capture(2713, 0, 0), AC_CHARGE_STATE_FAULT, 0);
}

ZTEST(pilot, test_thresholds)
{
    zassert_ok(ac_charge_sm_init());
    step((struct cp_measurement){.valid = true, .high_mv = 8000}, AC_CHARGE_STATE_CONNECTED, 50);
    step((struct cp_measurement){.valid = true, .high_mv = 7999}, AC_CHARGE_STATE_FAULT, 0);
}

ZTEST(pilot, test_fault_precedence)
{
    zassert_ok(ac_charge_sm_init());
    zassert_ok(ac_charge_sm_post_event(AC_CHARGE_EVENT_FAULT_DETECTED));
    step(capture(2713, 0, 0), AC_CHARGE_STATE_FAULT, 0);
}

ZTEST(pilot, test_pwm_failure)
{
    fail_pwm = true;
    zassert_equal(ac_charge_sm_init(), -EIO);
    zassert_equal(ac_charge_sm_get_state(), AC_CHARGE_STATE_FAULT);
    zassert_equal(duty, 0);
    fail_pwm = false;
    zassert_ok(ac_charge_sm_init());
    fail_pwm = true;
    zassert_ok(ac_charge_sm_post_event(AC_CHARGE_EVENT_EV_CONNECTED));
    zassert_equal(ac_charge_sm_step(), -EIO);
    zassert_equal(ac_charge_sm_get_state(), AC_CHARGE_STATE_FAULT);
    zassert_equal(duty, 0);
    fail_pwm = false;
}

ZTEST_SUITE(pilot, NULL, NULL, NULL, NULL, NULL);
