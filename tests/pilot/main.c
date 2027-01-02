/* SPDX-License-Identifier: Apache-2.0 */
#include "cp_control.h"
#include "cp_decode.h"

#include <zephyr/ztest.h>

static int16_t samples[CP_SAMPLE_COUNT];
static uint8_t duty;
static bool fail_pwm;
static bool fail_stop;
static int stop_attempts;
static int positive_attempts;

int cp_pwm_write(uint8_t percent)
{
    if (percent == 0) {
        stop_attempts++;
        if (fail_stop) {
            return -EIO;
        }
    } else {
        positive_attempts++;
        if (fail_pwm) {
            return -EIO;
        }
    }
    duty = percent;
    return 0;
}

static struct cp_measurement decode(void)
{
    struct cp_measurement cp;
    cp_decode(samples, 2944, cp_command_get(), &cp);
    /* Consecutive simulated captures need distinct uptime ticks. */
    k_msleep(1);
    cp.captured_ms = k_uptime_get();
    return cp;
}

/* Synthetic 12-bit samples for the 470k model, including deterministic noise. */
static struct cp_measurement capture(int high, int low, unsigned period)
{
    for (unsigned i = 0; i < CP_SAMPLE_COUNT; i++) {
        bool positive = !period || i % period < period / 2;
        samples[i] = (positive ? high : low) + (int)(i % 7) - 3;
    }
    return decode();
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
    step(capture(2713, 1075, 20), AC_CHARGE_STATE_CONNECTED, 50);
    step(capture(2953, 1075, 20), AC_CHARGE_STATE_IDLE, 100);
}

ZTEST(pilot, test_invalid)
{
    zassert_ok(ac_charge_sm_init());
    step(capture(2713, 0, 0), AC_CHARGE_STATE_CONNECTED, 50);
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
    zassert_equal(cp_level_from_mv(8000), CP_LEVEL_B);
    zassert_equal(cp_level_from_mv(7999), CP_LEVEL_INVALID);
    zassert_equal(cp_level_from_mv(7000), CP_LEVEL_C);
    zassert_equal(cp_level_from_mv(7001), CP_LEVEL_INVALID);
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

static void connect_dc(void)
{
    zassert_ok(ac_charge_sm_init());
    step(capture(2713, 0, 0), AC_CHARGE_STATE_CONNECTED, 50);
}

static void reject_burst(enum cp_issue issue)
{
    struct cp_measurement cp = decode();
    zassert_false(cp.valid);
    zassert_equal(cp.issue, issue, "got %s", cp_issue_name(cp.issue));
    step(cp, AC_CHARGE_STATE_FAULT, 0);
}

ZTEST(pilot, test_alternating_duty)
{
    connect_dc();
    for (unsigned i = 0; i < CP_SAMPLE_COUNT; i++) {
        samples[i] = i % 20 < ((i / 20) % 2 ? 16 : 4) ? 2459 : 1075;
    }
    reject_burst(CP_BAD_DUTY);
}

ZTEST(pilot, test_highs_in_gaps)
{
    connect_dc();
    for (unsigned i = 0; i < CP_SAMPLE_COUNT; i++) {
        samples[i] = i % 20 < 10 ? (i < 200 ? 2579 : 2339) : 1075;
    }
    reject_burst(CP_BAD_HIGH);
}

ZTEST(pilot, test_bad_negative_plateaus)
{
    connect_dc();
    for (unsigned i = 0; i < CP_SAMPLE_COUNT; i++) {
        samples[i] = i % 20 < 10 ? 2459 : (i >= 160 && i < 220 ? 1300 : 1075);
    }
    reject_burst(CP_BAD_LOW);
}

ZTEST(pilot, test_missing_pwm)
{
    connect_dc();
    step(capture(2713, 0, 0), AC_CHARGE_STATE_CONNECTED, 50);
    k_msleep(150);
    step(capture(2713, 0, 0), AC_CHARGE_STATE_CONNECTED, 50);
    k_msleep(120);
    step(capture(2713, 0, 0), AC_CHARGE_STATE_FAULT, 0);
}

ZTEST(pilot, test_phase_and_settling_samples)
{
    connect_dc();
    for (unsigned phase = 0; phase < 20; phase++) {
        for (unsigned i = 0; i < CP_SAMPLE_COUNT; i++) {
            unsigned pos = (i + phase) % 20;
            /* Edge-adjacent samples are outside both plateau windows. */
            bool edge = pos % 10 == 0 || pos % 10 == 9;
            samples[i] = pos < 10 ? (edge ? 2110 : 2459) : (edge ? 1510 : 1075);
        }
        struct cp_measurement cp = decode();
        zassert_true(cp.valid, "phase %u: %s", phase, cp_issue_name(cp.issue));
        zassert_equal(cp.frequency_hz, 1000);
        zassert_equal(cp.duty_per_mille, 500);
        zassert_true(cp.cycles >= CP_MIN_CYCLES);
        zassert_within(cp.high_mv, 5751, 20);
        zassert_within(cp.low_mv, -11390, 20);
        step(cp, AC_CHARGE_STATE_READY, 50);
    }
}

ZTEST(pilot, test_level_transition)
{
    connect_dc();
    step(capture(2459, 1075, 20), AC_CHARGE_STATE_READY, 50);
    for (unsigned i = 0; i < CP_SAMPLE_COUNT; i++) {
        samples[i] = i % 20 < 10 ? (i < 200 ? 2459 : 2713) : 1075;
    }
    struct cp_measurement mixed = decode();
    zassert_equal(mixed.issue, CP_LEVEL_CHANGE);
    ac_charge_sm_update_from_cp(&mixed);
    step(mixed, AC_CHARGE_STATE_CONNECTED, 50); /* A duplicate cannot cancel the drop. */
    step(capture(2713, 1075, 20), AC_CHARGE_STATE_CONNECTED, 50);
    step(capture(2459, 1075, 20), AC_CHARGE_STATE_READY, 50);
    step(mixed, AC_CHARGE_STATE_READY, 50); /* Old evidence is ignored. */
    for (unsigned i = 0; i < CP_SAMPLE_COUNT; i++) {
        samples[i] = i % 20 < 10 ? (i < 200 ? 2459 : 2713) : 1075;
    }
    step(decode(), AC_CHARGE_STATE_CONNECTED, 50);
    step(decode(), AC_CHARGE_STATE_FAULT, 0);
}

ZTEST(pilot, test_drop_ready)
{
    connect_dc();
    step(capture(2459, 1075, 20), AC_CHARGE_STATE_READY, 50);
    samples[215] = 1300; /* A single bad interior sample must not be averaged away. */
    reject_burst(CP_BAD_LOW);

    connect_dc();
    step(capture(2459, 1075, 20), AC_CHARGE_STATE_READY, 50);
    struct cp_measurement cp = capture(2459, 1075, 20);
    cp.captured_ms -= CP_MAX_AGE_MS + 1;
    step(cp, AC_CHARGE_STATE_FAULT, 0);
}

ZTEST(pilot, test_deadlines_without_new_capture)
{
    connect_dc();
    k_msleep(260);
    zassert_ok(ac_charge_sm_step());
    zassert_equal(ac_charge_sm_get_state(), AC_CHARGE_STATE_FAULT);
    zassert_equal(duty, 0);

    connect_dc();
    step(capture(2459, 1075, 20), AC_CHARGE_STATE_READY, 50);
    k_msleep(CP_MAX_AGE_MS + 10);
    zassert_ok(ac_charge_sm_step());
    zassert_equal(ac_charge_sm_get_state(), AC_CHARGE_STATE_FAULT);
    zassert_equal(duty, 0);
}

ZTEST(pilot, test_command_generation)
{
    connect_dc();
    struct cp_measurement old = capture(2459, 1075, 20);
    step(capture(2953, 1075, 20), AC_CHARGE_STATE_IDLE, 100);
    zassert_equal(capture(2459, 1075, 20).issue, CP_UNEXPECTED_PWM);
    step(capture(2713, 0, 0), AC_CHARGE_STATE_CONNECTED, 50);
    step(old, AC_CHARGE_STATE_CONNECTED, 50);
    zassert_equal(ac_charge_sm_post_event(AC_CHARGE_EVENT_EV_READY), -EPERM);
    step(capture(2459, 1075, 20), AC_CHARGE_STATE_READY, 50);
    step(capture(2713, 0, 0), AC_CHARGE_STATE_FAULT, 0);
}

ZTEST(pilot, test_bad_period)
{
    connect_dc();
    /* Eleven samples on each plateau fit the width tolerance individually. */
    zassert_equal(capture(2459, 1075, 22).issue, CP_BAD_PERIOD);
    /* Two consecutive falling edges are 22 samples apart despite
     * perfectly regular rising edges.
     */
    for (unsigned i = 0; i < CP_SAMPLE_COUNT; i++) {
        samples[i] = i % 20 < (i < 200 ? 9 : 11) ? 2459 : 1075;
    }
    reject_burst(CP_BAD_PERIOD);
}

ZTEST(pilot, test_late_capture_cannot_hide_stale_gap)
{
    connect_dc();
    step(capture(2459, 1075, 20), AC_CHARGE_STATE_READY, 50);
    k_msleep(CP_MAX_AGE_MS + 10);
    step(capture(2459, 1075, 20), AC_CHARGE_STATE_FAULT, 0);
}

ZTEST(pilot, test_bad_final_cycle)
{
    connect_dc();
    step(capture(2459, 1075, 20), AC_CHARGE_STATE_READY, 50);
    samples[CP_SAMPLE_COUNT - 5] = 1300;
    reject_burst(CP_BAD_LOW);
}

ZTEST(pilot, test_minimum_run)
{
    connect_dc();
    struct cp_measurement cp = capture(2459, 1075, 21);
    zassert_equal(cp.cycles, CP_MIN_CYCLES);
    step(cp, AC_CHARGE_STATE_READY, 50);
    cp = capture(2459, 1075, 21);
    cp.cycles--;
    step(cp, AC_CHARGE_STATE_FAULT, 0);
}

ZTEST(pilot, test_stop_retry)
{
    zassert_ok(ac_charge_sm_init());
    step(capture(2713, 0, 0), AC_CHARGE_STATE_CONNECTED, 50);
    struct cp_command active = cp_command_get();
    fail_stop = true;
    zassert_ok(ac_charge_sm_post_event(AC_CHARGE_EVENT_FAULT_DETECTED));
    zassert_equal(ac_charge_sm_step(), -EIO);
    zassert_equal(ac_charge_sm_get_state(), AC_CHARGE_STATE_FAULT);
    zassert_equal(duty, 50);
    zassert_equal(stop_attempts, 1);
    zassert_equal(cp_command_get().percent, 50);
    zassert_equal(cp_command_get().generation, active.generation);

    /* The next step must withdraw PWM even without another event. */
    fail_stop = false;
    for (int i = 0; i < 4; i++) {
        zassert_ok(ac_charge_sm_step());
        zassert_equal(ac_charge_sm_get_state(), AC_CHARGE_STATE_FAULT);
        zassert_equal(duty, 0);
        zassert_equal(stop_attempts, 2);
        zassert_equal(cp_command_get().percent, 0);
        zassert_equal(cp_command_get().generation, active.generation + 1);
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

    k_msleep(3);
    step(capture(1075, 0, 0), AC_CHARGE_STATE_FAULT, 0);
    zassert_equal(ac_charge_sm_stop_status(), AC_STOP_OBSERVED);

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

static void stop_from_connected(void)
{
    connect_dc();
    zassert_ok(ac_charge_sm_post_event(AC_CHARGE_EVENT_FAULT_DETECTED));
    zassert_ok(ac_charge_sm_step());
    zassert_equal(duty, 0);
    zassert_equal(ac_charge_sm_stop_status(), AC_STOP_PENDING);
    k_msleep(3);
}

static void clear_must_stay_stopped(void)
{
    zassert_ok(ac_charge_sm_post_event(AC_CHARGE_EVENT_FAULT_CLEARED));
    zassert_ok(ac_charge_sm_step());
    zassert_equal(ac_charge_sm_get_state(), AC_CHARGE_STATE_FAULT);
    zassert_equal(duty, 0);
}

ZTEST(pilot, test_watchdog_boot_stays_stopped)
{
    /* Simulate a reset while the previous instance was offering PWM. */
    connect_dc();
    positive_attempts = 0;
    zassert_ok(ac_charge_sm_init_fault());
    zassert_equal(positive_attempts, 0);
    zassert_equal(stop_attempts, 1);
    zassert_equal(duty, 0);
    k_msleep(3);
    step(capture(1075, 0, 0), AC_CHARGE_STATE_FAULT, 0);
    zassert_equal(ac_charge_sm_stop_status(), AC_STOP_OBSERVED);
    clear_must_stay_stopped();
    zassert_equal(positive_attempts, 0);
}

ZTEST(pilot, test_stop_requires_current_negative_dc)
{
    stop_from_connected();
    clear_must_stay_stopped();
    struct cp_measurement cp = capture(1075, 0, 0);
    cp.command.generation--;
    step(cp, AC_CHARGE_STATE_FAULT, 0);
    zassert_equal(ac_charge_sm_stop_status(), AC_STOP_PENDING);
    zassert_ok(ac_charge_sm_post_event(AC_CHARGE_EVENT_FAULT_CLEARED));
    step(capture(1075, 0, 0), AC_CHARGE_STATE_FAULT, 0);
    zassert_equal(ac_charge_sm_stop_status(), AC_STOP_OBSERVED);
    zassert_ok(ac_charge_sm_post_event(AC_CHARGE_EVENT_FAULT_CLEARED));
    zassert_ok(ac_charge_sm_step());
    zassert_equal(ac_charge_sm_get_state(), AC_CHARGE_STATE_IDLE);
    zassert_equal(duty, 100);
    zassert_equal(ac_charge_sm_stop_status(), AC_STOP_INACTIVE);
}

ZTEST(pilot, test_stop_still_switching)
{
    stop_from_connected();
    step(capture(2713, 1075, 20), AC_CHARGE_STATE_FAULT, 0);
    zassert_equal(ac_charge_sm_stop_status(), AC_STOP_UNVERIFIED);
    zassert_equal(stop_attempts, 2);
    step(capture(1075, 0, 0), AC_CHARGE_STATE_FAULT, 0);
    zassert_equal(ac_charge_sm_stop_status(), AC_STOP_UNVERIFIED);
    clear_must_stay_stopped();
}

ZTEST(pilot, test_stop_negative_extrema)
{
    stop_from_connected();
    zassert_equal(capture(2953, 0, 0).issue, CP_BAD_LOW);
    zassert_equal(capture(4095, 0, 0).issue, CP_CLIPPED);
    /* A single outlier escapes both the mean and the 64-count span check. */
    zassert_true(capture(1155, 0, 0).valid);
    samples[CP_SAMPLE_COUNT - 1] = 1200;
    struct cp_measurement cp = decode();
    zassert_equal(cp.issue, CP_BAD_LOW);
    step(cp, AC_CHARGE_STATE_FAULT, 0);
    zassert_equal(ac_charge_sm_stop_status(), AC_STOP_UNVERIFIED);
    clear_must_stay_stopped();
}

ZTEST(pilot, test_stop_timeout_without_capture)
{
    stop_from_connected();
    k_msleep(CP_MAX_AGE_MS + 10);
    clear_must_stay_stopped();
    zassert_equal(ac_charge_sm_stop_status(), AC_STOP_UNVERIFIED);
    zassert_equal(stop_attempts, 2);
}

ZTEST(pilot, test_stop_expired_evidence)
{
    stop_from_connected();
    struct cp_measurement cp = capture(1075, 0, 0);
    step(cp, AC_CHARGE_STATE_FAULT, 0);
    zassert_equal(ac_charge_sm_stop_status(), AC_STOP_OBSERVED);
    k_msleep(CP_MAX_AGE_MS + 10);
    step(cp, AC_CHARGE_STATE_FAULT, 0);
    zassert_equal(ac_charge_sm_stop_status(), AC_STOP_UNVERIFIED);
    clear_must_stay_stopped();
}

ZTEST(pilot, test_stop_adc_failure)
{
    stop_from_connected();
    step(capture(1075, 0, 0), AC_CHARGE_STATE_FAULT, 0);
    ac_charge_sm_update_from_cp(NULL);
    clear_must_stay_stopped();
    zassert_equal(ac_charge_sm_stop_status(), AC_STOP_UNVERIFIED);
}

ZTEST(pilot, test_stop_reassertion_failure)
{
    stop_from_connected();
    fail_stop = true;
    ac_charge_sm_update_from_cp(&(struct cp_measurement){
        .command = cp_command_get(),
        .captured_ms = k_uptime_get(),
        .issue = CP_UNEXPECTED_PWM,
    });
    zassert_equal(stop_attempts, 1);
    zassert_equal(ac_charge_sm_step(), -EIO);
    zassert_equal(stop_attempts, 2);
    fail_stop = false;
    zassert_ok(ac_charge_sm_step());
    zassert_equal(stop_attempts, 3);
    zassert_equal(ac_charge_sm_stop_status(), AC_STOP_UNVERIFIED);
    clear_must_stay_stopped();
}

static void reset_pwm_stub(void *fixture)
{
    ARG_UNUSED(fixture);
    fail_pwm = false;
    fail_stop = false;
    stop_attempts = 0;
    positive_attempts = 0;
}

ZTEST_SUITE(pilot, NULL, NULL, reset_pwm_stub, NULL, NULL);
