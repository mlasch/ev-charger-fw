/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(charge_state, CONFIG_AC_CHARGE_LOG_LEVEL);

#include <zephyr/kernel.h>
#include <zephyr/smf.h>

#include "cp_control.h"

struct ac_sm_ctx {
    struct smf_ctx smf;
    enum ac_charge_state state;
    enum ac_charge_event pending_event;
    bool pending_event_set;
    int pwm_error; /* In FAULT, a negative value means the stop is pending. */
    bool stop_failed; /* Latched even after a successful retry. */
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

static void command_pwm(struct ac_sm_ctx *ctx, uint8_t percent)
{
    ctx->pwm_error = cp_pwm_write(percent);
    if (ctx->pwm_error < 0) {
        LOG_ERR_RATELIMIT("Failed to set PWM to %u%%: %d", percent, ctx->pwm_error);
    }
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
    command_pwm(ctx, 50);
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

/* Provisional bench windows, with gaps between adjacent states.
 * A static pilot cannot establish READY or VENTILATION.
 */
static enum ac_charge_event classify_cp(const struct cp_measurement *cp)
{
    if (!cp || !cp->valid) {
        return AC_CHARGE_EVENT_FAULT_DETECTED;
    }
    int32_t mv = cp->high_mv;
    if (mv >= 11000 && mv <= 13000) {
        return AC_CHARGE_EVENT_EV_DISCONNECTED;
    }
    if (mv >= 8000 && mv <= 10000) {
        return AC_CHARGE_EVENT_EV_CONNECTED;
    }
    if (cp->frequency_hz && mv >= 5000 && mv <= 7000) {
        return AC_CHARGE_EVENT_EV_READY;
    }
    if (cp->frequency_hz && mv >= 2000 && mv <= 4000) {
        return AC_CHARGE_EVENT_VENTILATION_REQUIRED;
    }
    return AC_CHARGE_EVENT_FAULT_DETECTED;
}

void ac_charge_sm_update_from_cp(const struct cp_measurement *cp)
{
    (void)ac_charge_sm_post_event(classify_cp(cp));
}
