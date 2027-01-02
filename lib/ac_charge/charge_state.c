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
#define CP_PWM_SETTLE_MS  250
/* The Nordic stop is asynchronous. Skip bursts starting within two periods. */
#define CP_STOP_SETTLE_MS 2

struct ac_sm_ctx {
    struct smf_ctx smf;
    enum ac_charge_state state;
    enum ac_charge_event pending_event;
    bool pending_event_set;
    int pwm_error;      /* In FAULT, a negative value means the stop is pending. */
    bool fault_latched; /* Failed stop or watchdog boot requires a restart. */
    bool reassert_stop;
    enum ac_stop_status stop_status;
    int64_t stopped_ms;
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
    if (percent == 0) {
        ctx->stopped_ms = k_uptime_get();
    } else {
        ctx->stop_status = AC_STOP_INACTIVE;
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
    ctx->stop_status = AC_STOP_PENDING;
    if (ctx->pwm_error < 0) {
        ctx->fault_latched = true;
        LOG_ERR("Pilot stop failed, output unknown. FAULT latched");
    }
    LOG_INF("State -> FAULT");
}

static void reject_stop(struct ac_sm_ctx *ctx, enum cp_issue issue)
{
    if (ctx->stop_status != AC_STOP_UNVERIFIED) {
        LOG_ERR("Pilot shutdown unverified: %s. FAULT latched", cp_issue_name(issue));
        ctx->stop_status = AC_STOP_UNVERIFIED;
        ctx->fault_latched = true;
        /* Only the state machine step should issue the next write. */
        ctx->reassert_stop = true;
    }
}

static void check_stop_timeout(struct ac_sm_ctx *ctx)
{
    int64_t since = ctx->last_capture_ms < 0 ? ctx->stopped_ms : ctx->last_capture_ms;
    if (ctx->pwm_error == 0 && k_uptime_get() - since > CP_MAX_AGE_MS) {
        reject_stop(ctx, CP_STALE);
    }
}

static void observe_stop(const struct cp_measurement *cp)
{
    if (g_sm.pwm_error < 0 || g_sm.stop_status == AC_STOP_UNVERIFIED) {
        return;
    }
    check_stop_timeout(&g_sm);
    if (g_sm.stop_status == AC_STOP_UNVERIFIED) {
        return;
    }
    if (!cp) {
        reject_stop(&g_sm, CP_INCOMPLETE);
        return;
    }
    if (cp->command.generation != g_sm.command.generation || cp->command.percent != 0 ||
        cp->captured_ms < g_sm.stopped_ms + CP_STOP_SETTLE_MS ||
        cp->captured_ms <= g_sm.last_capture_ms) {
        return;
    }
    int64_t age = k_uptime_get() - cp->captured_ms;
    if (age < 0 || age > CP_MAX_AGE_MS) {
        reject_stop(&g_sm, CP_STALE);
    } else if (!cp->valid || cp->issue != CP_OK || cp->frequency_hz || cp->cycles ||
               cp->low_mv != cp->high_mv || !cp_negative_plateau(cp->low_mv)) {
        reject_stop(&g_sm, cp->issue == CP_OK ? CP_BAD_LOW : cp->issue);
    } else {
        if (g_sm.stop_status != AC_STOP_OBSERVED) {
            LOG_INF("Pilot stop observed at %d mV", (int)cp->low_mv);
        }
        g_sm.stop_status = AC_STOP_OBSERVED;
        g_sm.last_capture_ms = cp->captured_ms;
    }
}

static enum smf_state_result ac_fault_run(void *obj)
{
    struct ac_sm_ctx *ctx = obj;
    enum ac_charge_event ev = ac_take_event_locked();

    /* Consume clear events while retrying. A driver acknowledgement
     * cannot verify the electrical state of the pilot.
     */
    check_stop_timeout(ctx);
    if (ctx->pwm_error < 0 || ctx->reassert_stop) {
        ctx->reassert_stop = false;
        command_pwm(ctx, 0);
        if (ctx->pwm_error == 0) {
            LOG_WRN("Pilot stop accepted on retry. FAULT remains latched");
        }
    } else if (!ctx->fault_latched && ctx->stop_status == AC_STOP_OBSERVED &&
               ev == AC_CHARGE_EVENT_FAULT_CLEARED) {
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

static int init_state(bool start_in_fault)
{
    k_mutex_lock(&g_sm_lock, K_FOREVER);
    if (g_sm.state == AC_CHARGE_STATE_FAULT && g_sm.pwm_error < 0) {
        int error = g_sm.pwm_error;
        k_mutex_unlock(&g_sm_lock);
        return error;
    }
    g_sm.fault_latched = start_in_fault;
    g_sm.reassert_stop = false;
    g_sm.stop_status = AC_STOP_INACTIVE;
    g_sm.pending_event = AC_CHARGE_EVENT_NONE;
    g_sm.pending_event_set = false;
    g_sm.command.percent = UINT8_MAX;
    g_sm.pwm_error = 0;
    smf_set_initial(SMF_CTX(&g_sm), &ac_states[start_in_fault ? AC_SM_FAULT : AC_SM_IDLE]);
    int ret = check_pwm_locked();
    k_mutex_unlock(&g_sm_lock);

    return ret;
}

int ac_charge_sm_init(void)
{
    return init_state(false);
}

int ac_charge_sm_init_fault(void)
{
    return init_state(true);
}

enum ac_stop_status ac_charge_sm_stop_status(void)
{
    k_mutex_lock(&g_sm_lock, K_FOREVER);
    enum ac_stop_status status = g_sm.stop_status;
    k_mutex_unlock(&g_sm_lock);
    return status;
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
    if (event == AC_CHARGE_EVENT_FAULT_CLEARED && g_sm.state == AC_CHARGE_STATE_FAULT &&
        (g_sm.fault_latched || g_sm.stop_status != AC_STOP_OBSERVED)) {
        /* Do not queue a clear while waiting for a later capture. */
        k_mutex_unlock(&g_sm_lock);
        return 0;
    }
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
    if (g_sm.state == AC_CHARGE_STATE_FAULT) {
        observe_stop(cp);
    } else if (g_sm.pending_event != AC_CHARGE_EVENT_FAULT_DETECTED) {
        enum ac_charge_event event = classify_cp(cp);
        if (event != AC_CHARGE_EVENT_NONE) {
            g_sm.pending_event = event;
            g_sm.pending_event_set = true;
        }
    }
    k_mutex_unlock(&g_sm_lock);
}
