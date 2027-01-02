/*
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

struct cp_command {
    uint32_t generation;
    uint8_t percent;
};

enum cp_issue {
    CP_OK,
    CP_CLIPPED,
    CP_BAD_PERIOD,
    CP_BAD_DUTY,
    CP_BAD_HIGH,
    CP_BAD_LOW,
    CP_LEVEL_CHANGE,
    CP_MISSING_PWM,
    CP_UNEXPECTED_PWM,
    CP_INCOMPLETE,
    CP_STALE,
};

struct cp_measurement {
    struct cp_command command;
    enum cp_issue issue;
    uint16_t cycles; /* Complete cycles. Only use for qualification when valid. */
    bool valid;      /* Stable DC or plausible bench PWM. */
    int32_t high_mv; /* Estimated pilot voltage, not ADC pin voltage. */
    int32_t low_mv;
    int64_t captured_ms; /* Uptime at the start of the ADC read. */
    uint16_t duty_per_mille;
    uint16_t frequency_hz;
    int16_t min_raw;
    int16_t max_raw;
};

enum ac_stop_status {
    AC_STOP_INACTIVE,
    AC_STOP_PENDING,
    AC_STOP_OBSERVED,
    AC_STOP_UNVERIFIED,
};

enum ac_charge_state {
    AC_CHARGE_STATE_IDLE = 0,
    AC_CHARGE_STATE_CONNECTED,
    AC_CHARGE_STATE_READY,
    AC_CHARGE_STATE_VENTILATION,
    AC_CHARGE_STATE_FAULT,
};

enum ac_charge_event {
    AC_CHARGE_EVENT_NONE = 0,
    AC_CHARGE_EVENT_EV_CONNECTED,
    AC_CHARGE_EVENT_EV_DISCONNECTED,
    AC_CHARGE_EVENT_EV_READY,
    AC_CHARGE_EVENT_EV_NOT_READY,
    AC_CHARGE_EVENT_VENTILATION_REQUIRED,
    AC_CHARGE_EVENT_VENTILATION_CLEARED,
    AC_CHARGE_EVENT_FAULT_DETECTED,
    AC_CHARGE_EVENT_FAULT_CLEARED,
    AC_CHARGE_EVENT_COUNT,
};

/**
 * Initialize sensing and start directly in latched FAULT if requested.
 */
int init_ac_charge(bool start_in_fault);

/**
 * Init Control Pilot ADC sensing.
 * @return 0 on success, negative errno on error.
 */
int cp_sense_init(void);

/**
 * Get latest CP measurement.
 * @param out destination structure.
 * @return 0 for a fresh capture (check valid), -EAGAIN before first capture,
 *         -ETIMEDOUT if stale, or a driver error.
 */
int cp_sense_get_latest(struct cp_measurement *out);

/**
 * Initialize AC charge state machine. Returns the driver error if a
 * stop is pending. Verify the physical output before restarting.
 */
int ac_charge_sm_init(void);

/** Start in latched FAULT without issuing any positive duty command. */
int ac_charge_sm_init_fault(void);

/** Report ADC evidence for the current stop. A mismatch latches until restart. */
enum ac_stop_status ac_charge_sm_stop_status(void);

/**
 * Post an external event. READY requires a validated measurement.
 */
int ac_charge_sm_post_event(enum ac_charge_event event);

/**
 * Execute one state machine step. Failed stops return the driver error
 * and are retried once per step. A failed stop blocks FAULT_CLEARED
 * until explicit reinitialization, even if a retry succeeds.
 */
int ac_charge_sm_step(void);

/**
 * Read current state.
 */
enum ac_charge_state ac_charge_sm_get_state(void);

/**
 * Optional helper: post transitions derived from CP measurement.
 */
void ac_charge_sm_update_from_cp(const struct cp_measurement *cp);
