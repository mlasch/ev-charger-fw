/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(charge_state, CONFIG_AC_CHARGE_LOG_LEVEL);

#include "cp_control.h"
#include "cp_decode.h"

#include <zephyr/kernel.h>
#include <zephyr/smf.h>

/* Allow two nominal 120 ms acquisition intervals after starting PWM. */
#define CP_PWM_SETTLE_MS 250

struct ac_sm_ctx {
    struct smf_ctx smf;
    enum ac_charge_state state;
    enum ac_charge_event pending_event;
    bool pending_event_set;
    int pwm_error; /* In FAULT, a negative value means the stop is pending. */
    bool stop_failed; /* Latched even after a successful retry. */
    struct cp_command command;
    int64_t settle_until_ms;
    int64_t last_capture_ms;
    bool changing_level;
};

enum ac_sm_idx {
    AC_SM_IDLE,
    AC_SM_CONNECTED,
    AC_SM_READY,
    AC_SM_VENTILATION,
    AC_SM_FAULT,
    AC_SM_COUNT,
};

static struct ac_sm_ctx g_sm;
static K_MUTEX_DEFINE(g_sm_lock);

static const struct smf_state ac_states[AC_SM_COUNT];

static enum ac_charge_event ac_take_event_locked(void)
{
    if (!g_sm.pending_event_set) {
        return AC_CHARGE_EVENT_NONE;
    }

    enum ac_charge_event ev = g_sm.pending_event;
    g_sm.pending_event_set = false;
    g_sm.pending_event = AC_CHARGE_EVENT_NONE;
    return ev;
}

static void ac_set_state(struct ac_sm_ctx *ctx, enum ac_sm_idx idx)
{
    smf_set_state(SMF_CTX(ctx), &ac_states[idx]);
}

struct cp_command cp_command_get(void)
{
    k_mutex_lock(&g_sm_lock, K_FOREVER);
    struct cp_command command = g_sm.command;
    k_mutex_unlock(&g_sm_lock);
    return command;
}

static void command_pwm(struct ac_sm_ctx *ctx, uint8_t percent)
{
    /* Returning from READY to CONNECTED must not restart the deadline. */
    if (percent != 0 && ctx->command.percent == percent) {
        return;
    }
    ctx->pwm_error = cp_pwm_write(percent);
    if (ctx->pwm_error < 0) {
        LOG_ERR_RATELIMIT("Failed to set PWM to %u%%: %d", percent, ctx->pwm_error);
        return;
    }
    ctx->command.percent = percent;
    ctx->command.generation++;
    ctx->last_capture_ms = -1;
    ctx->settle_until_ms = percent == CP_BENCH_DUTY_PERCENT ? k_uptime_get() + CP_PWM_SETTLE_MS : 0;
    ctx->changing_level = false;
}

static void ac_idle_entry(void *obj)
{
    struct ac_sm_ctx *ctx = obj;
    ctx->state = AC_CHARGE_STATE_IDLE;
    command_pwm(ctx, 100);
    LOG_INF("State -> IDLE");
}

static enum smf_state_result ac_idle_run(void *obj)
{
    struct ac_sm_ctx *ctx = obj;
    enum ac_charge_event ev = ac_take_event_locked();

    switch (ev) {
    case AC_CHARGE_EVENT_EV_CONNECTED:
        ac_set_state(ctx, AC_SM_CONNECTED);
        break;
    case AC_CHARGE_EVENT_FAULT_DETECTED:
        ac_set_state(ctx, AC_SM_FAULT);
        break;
    default:
        break;
    }

    return SMF_EVENT_HANDLED;
}

static void ac_connected_entry(void *obj)
{
    struct ac_sm_ctx *ctx = obj;
    ctx->state = AC_CHARGE_STATE_CONNECTED;
    command_pwm(ctx, CP_BENCH_DUTY_PERCENT);
    LOG_INF("State -> CONNECTED");
}

static enum smf_state_result ac_connected_run(void *obj)
{
    struct ac_sm_ctx *ctx = obj;
    enum ac_charge_event ev = ac_take_event_locked();

    switch (ev) {
    case AC_CHARGE_EVENT_EV_DISCONNECTED:
        ac_set_state(ctx, AC_SM_IDLE);
        break;
    case AC_CHARGE_EVENT_EV_READY:
        ac_set_state(ctx, AC_SM_READY);
        break;
    case AC_CHARGE_EVENT_VENTILATION_REQUIRED:
        ac_set_state(ctx, AC_SM_VENTILATION);
        break;
    case AC_CHARGE_EVENT_FAULT_DETECTED:
        ac_set_state(ctx, AC_SM_FAULT);
        break;
    default:
        break;
    }

    return SMF_EVENT_HANDLED;
}

static void ac_ready_entry(void *obj)
{
    struct ac_sm_ctx *ctx = obj;
    ctx->state = AC_CHARGE_STATE_READY;
    LOG_INF("State -> READY");
}

static enum smf_state_result ac_ready_run(void *obj)
{
    struct ac_sm_ctx *ctx = obj;
    enum ac_charge_event ev = ac_take_event_locked();

    switch (ev) {
    case AC_CHARGE_EVENT_EV_DISCONNECTED:
        ac_set_state(ctx, AC_SM_IDLE);
        break;
    case AC_CHARGE_EVENT_VENTILATION_REQUIRED:
        ac_set_state(ctx, AC_SM_VENTILATION);
        break;
    case AC_CHARGE_EVENT_EV_NOT_READY:
    /*
     * The CP level decoder doesn't track the previous state, so when the
     * vehicle drops the S2 switch (state C -> state B) it just re-emits
     * EV_CONNECTED for the +9V plateau. Treat that as "no longer ready"
     * here so READY -> CONNECTED actually happens.
     */
    case AC_CHARGE_EVENT_EV_CONNECTED:
        ac_set_state(ctx, AC_SM_CONNECTED);
        break;
    case AC_CHARGE_EVENT_FAULT_DETECTED:
        ac_set_state(ctx, AC_SM_FAULT);
        break;
    default:
        break;
    }

    return SMF_EVENT_HANDLED;
}

static void ac_vent_entry(void *obj)
{
    struct ac_sm_ctx *ctx = obj;
    ctx->state = AC_CHARGE_STATE_VENTILATION;
    LOG_INF("State -> VENTILATION");
}

static enum smf_state_result ac_vent_run(void *obj)
{
    struct ac_sm_ctx *ctx = obj;
    enum ac_charge_event ev = ac_take_event_locked();

    switch (ev) {
    case AC_CHARGE_EVENT_EV_DISCONNECTED:
        ac_set_state(ctx, AC_SM_IDLE);
        break;
    case AC_CHARGE_EVENT_VENTILATION_CLEARED:
    /* See note in ac_ready_run: CP decoder re-emits EV_CONNECTED for +9V. */
    case AC_CHARGE_EVENT_EV_CONNECTED:
        ac_set_state(ctx, AC_SM_CONNECTED);
        break;
    case AC_CHARGE_EVENT_EV_READY:
        ac_set_state(ctx, AC_SM_READY);
        break;
    case AC_CHARGE_EVENT_FAULT_DETECTED:
        ac_set_state(ctx, AC_SM_FAULT);
        break;
    default:
        break;
    }

    return SMF_EVENT_HANDLED;
}

static void ac_fault_entry(void *obj)
{
    struct ac_sm_ctx *ctx = obj;
    ctx->state = AC_CHARGE_STATE_FAULT;
    command_pwm(ctx, 0);
    ctx->stop_failed = ctx->pwm_error < 0;
    if (ctx->stop_failed) {
        LOG_ERR("Pilot stop failed, output unknown. FAULT latched");
    }
    LOG_INF("State -> FAULT");
}

static enum smf_state_result ac_fault_run(void *obj)
{
    struct ac_sm_ctx *ctx = obj;
    enum ac_charge_event ev = ac_take_event_locked();

    /* Consume clear events while retrying. A driver acknowledgement
     * cannot verify the electrical state of the pilot.
     */
    if (ctx->pwm_error < 0) {
        command_pwm(ctx, 0);
        if (ctx->pwm_error == 0) {
            LOG_WRN("Pilot stop accepted on retry. FAULT remains latched");
        }
    } else if (!ctx->stop_failed && ev == AC_CHARGE_EVENT_FAULT_CLEARED) {
        ac_set_state(ctx, AC_SM_IDLE);
    }

    return SMF_EVENT_HANDLED;
}

static const struct smf_state ac_states[AC_SM_COUNT] = {
    [AC_SM_IDLE] = SMF_CREATE_STATE(ac_idle_entry, ac_idle_run, NULL, NULL, NULL),
    [AC_SM_CONNECTED] = SMF_CREATE_STATE(ac_connected_entry, ac_connected_run, NULL, NULL, NULL),
    [AC_SM_READY] = SMF_CREATE_STATE(ac_ready_entry, ac_ready_run, NULL, NULL, NULL),
    [AC_SM_VENTILATION] = SMF_CREATE_STATE(ac_vent_entry, ac_vent_run, NULL, NULL, NULL),
    [AC_SM_FAULT] = SMF_CREATE_STATE(ac_fault_entry, ac_fault_run, NULL, NULL, NULL),
};

/* Handle entry-action errors after SMF has finished the transition. */
static int check_pwm_locked(void)
{
    int ret = g_sm.pwm_error;

    if (ret < 0 && g_sm.state != AC_CHARGE_STATE_FAULT) {
        ac_set_state(&g_sm, AC_SM_FAULT);
        /* Report a failed fallback stop in preference to the first error. */
        if (g_sm.pwm_error < 0) {
            return g_sm.pwm_error;
        }
    }
    return ret;
}

int ac_charge_sm_init(void)
{
    k_mutex_lock(&g_sm_lock, K_FOREVER);
    if (g_sm.state == AC_CHARGE_STATE_FAULT && g_sm.pwm_error < 0) {
        int error = g_sm.pwm_error;
        k_mutex_unlock(&g_sm_lock);
        return error;
    }
    g_sm.stop_failed = false;
    g_sm.pending_event = AC_CHARGE_EVENT_NONE;
    g_sm.pending_event_set = false;
    g_sm.command.percent = UINT8_MAX;
    g_sm.pwm_error = 0;
    smf_set_initial(SMF_CTX(&g_sm), &ac_states[AC_SM_IDLE]);
    int ret = check_pwm_locked();
    k_mutex_unlock(&g_sm_lock);

    return ret;
}

int ac_charge_sm_post_event(enum ac_charge_event event)
{
    if ((event <= AC_CHARGE_EVENT_NONE) || (event >= AC_CHARGE_EVENT_COUNT)) {
        return -EINVAL;
    }

    if (event == AC_CHARGE_EVENT_EV_READY) {
        return -EPERM;
    }

    k_mutex_lock(&g_sm_lock, K_FOREVER);
    if (g_sm.pending_event != AC_CHARGE_EVENT_FAULT_DETECTED) {
        g_sm.pending_event = event;
        g_sm.pending_event_set = true;
    }
    k_mutex_unlock(&g_sm_lock);

    return 0;
}

int ac_charge_sm_step(void)
{
    k_mutex_lock(&g_sm_lock, K_FOREVER);
    int64_t now = k_uptime_get();
    if (g_sm.command.percent == CP_BENCH_DUTY_PERCENT && g_sm.state != AC_CHARGE_STATE_FAULT &&
        g_sm.pending_event != AC_CHARGE_EVENT_FAULT_DETECTED) {
        bool missing = g_sm.settle_until_ms && now >= g_sm.settle_until_ms;
        if (missing || (!g_sm.settle_until_ms && now - g_sm.last_capture_ms > CP_MAX_AGE_MS)) {
            LOG_ERR("Pilot fault: %s", cp_issue_name(missing ? CP_MISSING_PWM : CP_STALE));
            g_sm.pending_event = AC_CHARGE_EVENT_FAULT_DETECTED;
            g_sm.pending_event_set = true;
        }
    }
    int ret = smf_run_state(SMF_CTX(&g_sm));
    if (ret == 0) {
        ret = check_pwm_locked();
    }
    k_mutex_unlock(&g_sm_lock);

    return ret;
}

enum ac_charge_state ac_charge_sm_get_state(void)
{
    k_mutex_lock(&g_sm_lock, K_FOREVER);
    enum ac_charge_state state = g_sm.state;
    k_mutex_unlock(&g_sm_lock);

    return state;
}

static enum ac_charge_event pilot_fault(enum cp_issue issue)
{
    LOG_ERR("Pilot fault: %s", cp_issue_name(issue));
    return AC_CHARGE_EVENT_FAULT_DETECTED;
}

static enum ac_charge_event classify_cp(const struct cp_measurement *cp)
{
    int64_t now = k_uptime_get();
    if (!cp || cp->captured_ms > now || now - cp->captured_ms > CP_MAX_AGE_MS) {
        return pilot_fault(CP_STALE);
    }
    if (cp->command.generation != g_sm.command.generation ||
        cp->command.percent != g_sm.command.percent) {
        /* A burst may straddle an output change. It cannot confirm the
         * new command or extend its settling or freshness deadline.
         */
        LOG_WRN("Discarding capture from previous pilot command");
        return AC_CHARGE_EVENT_NONE;
    }
    if (cp->captured_ms <= g_sm.last_capture_ms) {
        /* Replaying an old burst must never requalify READY. */
        return AC_CHARGE_EVENT_NONE;
    }
    if (g_sm.last_capture_ms >= 0 && cp->captured_ms - g_sm.last_capture_ms > CP_MAX_AGE_MS &&
        g_sm.command.percent == CP_BENCH_DUTY_PERCENT) {
        return pilot_fault(CP_STALE);
    }
    if (g_sm.settle_until_ms && cp->captured_ms >= g_sm.settle_until_ms) {
        return pilot_fault(CP_MISSING_PWM);
    }
    g_sm.last_capture_ms = cp->captured_ms;
    enum cp_level level = cp_level_from_mv(cp->high_mv);
    if (cp->issue == CP_MISSING_PWM && g_sm.settle_until_ms && level == CP_LEVEL_B) {
        LOG_INF("Waiting for pilot PWM");
        return AC_CHARGE_EVENT_NONE;
    }
    if (cp->issue == CP_LEVEL_CHANGE && !g_sm.changing_level) {
        /* One burst can span a load change. Drop readiness immediately,
         * then require a clean burst before another transition.
         */
        g_sm.changing_level = true;
        LOG_WRN("Pilot level changing");
        return AC_CHARGE_EVENT_EV_NOT_READY;
    }
    if (!cp->valid || cp->issue != CP_OK) {
        return pilot_fault(cp->issue == CP_OK ? CP_INCOMPLETE : cp->issue);
    }

    bool pwm = g_sm.command.percent == CP_BENCH_DUTY_PERCENT;
    if (pwm && cp->cycles < CP_MIN_CYCLES) {
        return pilot_fault(CP_INCOMPLETE);
    }
    g_sm.changing_level = false;
    g_sm.settle_until_ms = 0;
    switch (level) {
    case CP_LEVEL_A:
        return AC_CHARGE_EVENT_EV_DISCONNECTED;
    case CP_LEVEL_B:
        return AC_CHARGE_EVENT_EV_CONNECTED;
    case CP_LEVEL_C:
        return pwm ? AC_CHARGE_EVENT_EV_READY : pilot_fault(CP_BAD_HIGH);
    case CP_LEVEL_D:
        return pwm ? AC_CHARGE_EVENT_VENTILATION_REQUIRED : pilot_fault(CP_BAD_HIGH);
    default:
        return pilot_fault(CP_BAD_HIGH);
    }
}

void ac_charge_sm_update_from_cp(const struct cp_measurement *cp)
{
    k_mutex_lock(&g_sm_lock, K_FOREVER);
    if (g_sm.state != AC_CHARGE_STATE_FAULT &&
        g_sm.pending_event != AC_CHARGE_EVENT_FAULT_DETECTED) {
        enum ac_charge_event event = classify_cp(cp);
        if (event != AC_CHARGE_EVENT_NONE) {
            g_sm.pending_event = event;
            g_sm.pending_event_set = true;
        }
    }
    k_mutex_unlock(&g_sm_lock);
}
