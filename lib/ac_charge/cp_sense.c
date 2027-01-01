/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(cp_sense, CONFIG_AC_CHARGE_LOG_LEVEL);

#include "cp_control.h"
#include "cp_decode.h"

#include <zephyr/drivers/adc.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#define CP_ADC_NODE DT_ALIAS(cp_adc)

#define CP_UPDATE_INTERVAL_MS 100U
#define CP_THREAD_STACK_SIZE  3072U
#define CP_THREAD_PRIORITY    8

/*
 * All mutable module state lives in this context struct. A single static
 * instance is used for the (single) CP channel; passing the context as the
 * first argument to the helpers keeps the implementation testable and avoids
 * scattered file-scope globals.
 */
struct cp_sense_ctx {
    /* Hardware configuration (const after init). */
    const struct adc_dt_spec *adc;

    /* Sampling buffer used by cp_capture_samples / cp_decode. */
    int16_t *samples;
    size_t sample_count;

    /*
     * Reusable ADC sequence. Initialized once in cp_sense_init() via
     * adc_sequence_init_dt() and reused on every capture; only the
     * `calibrate` flag is mutated per call to request a periodic SAADC
     * offset calibration.
     */
    struct adc_sequence_options seq_options;
    struct adc_sequence sequence;

    /* Latest decoded measurement, protected by `lock`. */
    struct k_mutex lock;
    struct cp_measurement latest;
    int status;

    /* Background sampling thread. */
    struct k_thread thread;
    k_thread_stack_t *thread_stack;
    size_t thread_stack_size;
    bool thread_started;

    /*
     * Number of remaining captures for which the SAADC offset calibration
     * should be requested. The nRF SAADC needs an explicit offset
     * calibration for accurate readings; we request it on the first
     * capture after init and then periodically to compensate for
     * temperature drift.
     */
    uint16_t calibrate_countdown;
};

/* Re-run SAADC calibration roughly every 30 s @ 100 ms update interval. */
#define CP_CALIBRATE_EVERY_N_CAPTURES (30U * 1000U / CP_UPDATE_INTERVAL_MS)

#if IS_ENABLED(CONFIG_ADC) && DT_NODE_EXISTS(CP_ADC_NODE)

static const struct adc_dt_spec cp_adc_spec = ADC_DT_SPEC_GET(CP_ADC_NODE);
static int16_t cp_samples[CP_SAMPLE_COUNT];
/*
 * The thread stack must remain at file scope because K_THREAD_STACK_DEFINE
 * places it in a dedicated linker section; only a pointer to it lives in the
 * context struct.
 */
static K_THREAD_STACK_DEFINE(cp_thread_stack, CP_THREAD_STACK_SIZE);

static struct cp_sense_ctx cp_ctx = {
    .adc = &cp_adc_spec,
    .samples = cp_samples,
    .sample_count = CP_SAMPLE_COUNT,
    .thread_stack = cp_thread_stack,
    .thread_stack_size = K_THREAD_STACK_SIZEOF(cp_thread_stack),
};

static int cp_sequence_setup(struct cp_sense_ctx *ctx)
{
    ctx->seq_options = (struct adc_sequence_options){
        .interval_us = CP_SAMPLE_INTERVAL_US,
        .extra_samplings = ctx->sample_count - 1U,
    };

    /*
     * Pre-fill the sequence with explicit resolution / oversampling so the
     * driver does not inherit any leftover state. This mirrors what the
     * Zephyr `adc_sequence` sample does and gives more deterministic
     * conversions on the nRF SAADC.
     */
    ctx->sequence = (struct adc_sequence){
        .buffer = ctx->samples,
        .buffer_size = ctx->sample_count * sizeof(ctx->samples[0]),
        .resolution = ctx->adc->resolution,
        .oversampling = ctx->adc->oversampling,
        .options = &ctx->seq_options,
    };

    /*
     * adc_sequence_init_dt() only fills in fields derived from the DT spec
     * (channels mask, resolution, oversampling). It is therefore safe to
     * call exactly once at startup; the remaining fields above are static
     * for the lifetime of the context.
     */
    return adc_sequence_init_dt(ctx->adc, &ctx->sequence);
}

static int cp_capture_samples(struct cp_sense_ctx *ctx)
{
    /*
     * Request an SAADC offset calibration on the first capture and then
     * periodically. Without this, the SAADC offset can drift (especially
     * with temperature) by 10s of LSB and bias every CP voltage estimate.
     */
    if (ctx->calibrate_countdown == 0U) {
        ctx->sequence.calibrate = true;
        ctx->calibrate_countdown = CP_CALIBRATE_EVERY_N_CAPTURES;
    } else {
        ctx->sequence.calibrate = false;
        ctx->calibrate_countdown--;
    }

    return adc_read_dt(ctx->adc, &ctx->sequence);
}

static void cp_measure_once(struct cp_sense_ctx *ctx)
{
    struct cp_measurement next = {0};
    struct cp_command command = cp_command_get();
    int64_t started_ms = k_uptime_get();
    int ret = cp_capture_samples(ctx);

    if (ret == 0) {
        cp_decode(ctx->samples, CONFIG_CP_BIAS_MV, command, &next);
        next.captured_ms = started_ms;
        int32_t min_mv = next.min_raw;
        int32_t max_mv = next.max_raw;
        ret = adc_raw_to_millivolts_dt(ctx->adc, &min_mv);
        if (ret == 0) {
            ret = adc_raw_to_millivolts_dt(ctx->adc, &max_mv);
        }
        if (ret == 0) {
            LOG_INF("CP %s cmd=%u%% cycles=%u %u Hz duty=%u/1000 raw[%d..%d] "
                    "pin_mv[%d..%d] model_mv[%d..%d]",
                    cp_issue_name(next.issue), command.percent, next.cycles, next.frequency_hz,
                    next.duty_per_mille, next.min_raw, next.max_raw, (int)min_mv, (int)max_mv,
                    (int)next.low_mv, (int)next.high_mv);
        }
    }
    if (ret < 0) {
        LOG_ERR("ADC capture or conversion failed: %d", ret);
    }

    k_mutex_lock(&ctx->lock, K_FOREVER);
    ctx->status = ret;
    ctx->latest = next;
    k_mutex_unlock(&ctx->lock);
}

static void cp_measure_thread(void *arg1, void *arg2, void *arg3)
{
    struct cp_sense_ctx *ctx = arg1;
    ARG_UNUSED(arg2);
    ARG_UNUSED(arg3);

    while (true) {
        cp_measure_once(ctx);
        k_sleep(K_MSEC(CP_UPDATE_INTERVAL_MS));
    }
}

int cp_sense_init(void)
{
    struct cp_sense_ctx *ctx = &cp_ctx;

    if (ctx->adc->resolution != 12 || ctx->adc->channel_cfg.gain != ADC_GAIN_1_6 ||
        ctx->adc->channel_cfg.reference != ADC_REF_INTERNAL || ctx->adc->channel_cfg.differential) {
        return -EINVAL;
    }
    k_mutex_init(&ctx->lock);
    ctx->status = -EAGAIN;

    if (!adc_is_ready_dt(ctx->adc)) {
        LOG_ERR("CP ADC device not ready (alias: cp-adc)");
        return -ENODEV;
    }

    int ret = adc_channel_setup_dt(ctx->adc);
    if (ret < 0) {
        LOG_ERR("CP ADC channel setup failed: %d", ret);
        return ret;
    }

    ret = cp_sequence_setup(ctx);
    if (ret < 0) {
        LOG_ERR("CP ADC sequence init failed: %d", ret);
        return ret;
    }

    if (!ctx->thread_started) {
        k_tid_t tid = k_thread_create(&ctx->thread, ctx->thread_stack, ctx->thread_stack_size,
                                      cp_measure_thread, ctx, NULL, NULL,
                                      K_PRIO_PREEMPT(CP_THREAD_PRIORITY), 0, K_NO_WAIT);
        k_thread_name_set(tid, "cp_sense");
        ctx->thread_started = true;
    }

    LOG_INF("CP sensing started (%u ksps, %u ms window)",
            (1000000U / CP_SAMPLE_INTERVAL_US) / 1000U,
            (1000U * CP_SAMPLE_COUNT) / (1000000U / CP_SAMPLE_INTERVAL_US));

    return 0;
}

int cp_sense_get_latest(struct cp_measurement *out)
{
    if (out == NULL) {
        return -EINVAL;
    }

    struct cp_sense_ctx *ctx = &cp_ctx;

    k_mutex_lock(&ctx->lock, K_FOREVER);
    int status = ctx->status;
    *out = ctx->latest;
    k_mutex_unlock(&ctx->lock);

    if (status == 0 && k_uptime_get() - out->captured_ms > CP_MAX_AGE_MS) {
        return -ETIMEDOUT;
    }
    return status;
}

#else

int cp_sense_init(void)
{
    LOG_WRN("CP sensing disabled: enable CONFIG_ADC and DT alias 'cp-adc'");
    return -ENOTSUP;
}

int cp_sense_get_latest(struct cp_measurement *out)
{
    ARG_UNUSED(out);
    return -ENOTSUP;
}

#endif
