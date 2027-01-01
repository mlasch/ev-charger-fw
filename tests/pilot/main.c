/* SPDX-License-Identifier: Apache-2.0 */
#include <zephyr/ztest.h>
#include "cp_control.h"
#include "cp_decode.h"

static int16_t samples[CP_SAMPLE_COUNT];
static uint8_t duty;
static bool fail_pwm;
static bool fail_stop;
static int stop_attempts;

int cp_pwm_write(uint8_t percent)
{
    if (percent == 0) {
        stop_attempts++;
        if (fail_stop) {
            return -EIO;
        }
    } else if (fail_pwm) {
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

ZTEST(pilot, test_stop_retry)
{
    zassert_ok(ac_charge_sm_init());
    step(capture(2713, 0, 0), AC_CHARGE_STATE_CONNECTED, 50);
    fail_stop = true;
    zassert_ok(ac_charge_sm_post_event(AC_CHARGE_EVENT_FAULT_DETECTED));
    zassert_equal(ac_charge_sm_step(), -EIO);
    zassert_equal(ac_charge_sm_get_state(), AC_CHARGE_STATE_FAULT);
    zassert_equal(duty, 50);
    zassert_equal(stop_attempts, 1);

    /* The next step must withdraw PWM even without another event. */
    fail_stop = false;
    for (int i = 0; i < 4; i++) {
        zassert_ok(ac_charge_sm_step());
        zassert_equal(ac_charge_sm_get_state(), AC_CHARGE_STATE_FAULT);
        zassert_equal(duty, 0);
        zassert_equal(stop_attempts, 2);
    }
}

ZTEST(pilot, test_stop_failure_latches)
{
    zassert_ok(ac_charge_sm_init());
    step(capture(2713, 0, 0), AC_CHARGE_STATE_CONNECTED, 50);
    fail_stop = true;
    zassert_ok(ac_charge_sm_post_event(AC_CHARGE_EVENT_FAULT_DETECTED));
    for (int i = 1; i <= 4; i++) {
        zassert_equal(ac_charge_sm_step(), -EIO);
        zassert_equal(ac_charge_sm_get_state(), AC_CHARGE_STATE_FAULT);
        zassert_equal(duty, 50);
        zassert_equal(stop_attempts, i);
        zassert_ok(ac_charge_sm_post_event(AC_CHARGE_EVENT_FAULT_CLEARED));
    }
    zassert_equal(ac_charge_sm_init(), -EIO);
    zassert_equal(duty, 50);

    fail_stop = false;
    zassert_ok(ac_charge_sm_step());
    zassert_equal(stop_attempts, 5);
    zassert_ok(ac_charge_sm_post_event(AC_CHARGE_EVENT_FAULT_CLEARED));
    zassert_ok(ac_charge_sm_step());
    zassert_equal(ac_charge_sm_get_state(), AC_CHARGE_STATE_FAULT);
    zassert_equal(duty, 0);
}

ZTEST(pilot, test_stop_after_start_failure)
{
    fail_pwm = true;
    fail_stop = true;
    zassert_equal(ac_charge_sm_init(), -EIO);
    zassert_equal(ac_charge_sm_get_state(), AC_CHARGE_STATE_FAULT);
    zassert_equal(stop_attempts, 1);
    fail_pwm = false;
    fail_stop = false;
    zassert_ok(ac_charge_sm_step());
    zassert_equal(stop_attempts, 2);
    zassert_equal(ac_charge_sm_get_state(), AC_CHARGE_STATE_FAULT);
    zassert_equal(duty, 0);
}

ZTEST(pilot, test_stop_after_clear_failure)
{
    zassert_ok(ac_charge_sm_init());
    zassert_ok(ac_charge_sm_post_event(AC_CHARGE_EVENT_FAULT_DETECTED));
    zassert_ok(ac_charge_sm_step());
    zassert_equal(duty, 0);
    zassert_equal(stop_attempts, 1);

    /* A failed restart needs a new stop even if the last accepted
     * command was already zero.
     */
    fail_pwm = true;
    fail_stop = true;
    zassert_ok(ac_charge_sm_post_event(AC_CHARGE_EVENT_FAULT_CLEARED));
    zassert_equal(ac_charge_sm_step(), -EIO);
    zassert_equal(ac_charge_sm_get_state(), AC_CHARGE_STATE_FAULT);
    zassert_equal(stop_attempts, 2);

    fail_pwm = false;
    fail_stop = false;
    zassert_ok(ac_charge_sm_step());
    zassert_equal(stop_attempts, 3);
    zassert_equal(ac_charge_sm_get_state(), AC_CHARGE_STATE_FAULT);
    zassert_equal(duty, 0);
}

static void reset_pwm_stub(void *fixture)
{
    ARG_UNUSED(fixture);
    fail_pwm = false;
    fail_stop = false;
    stop_attempts = 0;
}

ZTEST_SUITE(pilot, NULL, NULL, reset_pwm_stub, NULL, NULL);
