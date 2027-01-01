/*
 * Copyright (c) 2024 Centro de Inovacao EDGE
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/drivers/adc.h>
#include <zephyr/kernel.h>

/* ADC node from the devicetree. */
#define ADC_NODE DT_ALIAS(adc0)

/* Auxiliary macro to obtain channel vref, if available. */
#define CHANNEL_VREF(node_id) DT_PROP_OR(node_id, zephyr_vref_mv, 0)

/* Data of ADC device specified in devicetree. */
static const struct device *adc = DEVICE_DT_GET(ADC_NODE);

/* Data array of ADC channels for the specified ADC. */
static const struct adc_channel_cfg channel_cfgs[] = {
    DT_FOREACH_CHILD_SEP(ADC_NODE, ADC_CHANNEL_CFG_DT, (, ))};

/* Data array of ADC channel voltage references. */
static uint32_t vrefs_mv[] = {DT_FOREACH_CHILD_SEP(ADC_NODE, CHANNEL_VREF, (, ))};

/* Get the number of channels defined on the DTS. */
#define CHANNEL_COUNT ARRAY_SIZE(channel_cfgs)

struct cp_sense_ctx {
    /* Background sampling thread. */
    struct k_thread thread;
    k_thread_stack_t *thread_stack;
    size_t thread_stack_size;
    bool thread_started;
};

static K_THREAD_STACK_DEFINE(cp_thread_stack, 3072);

static struct cp_sense_ctx cp_ctx = {

    .thread_stack = cp_thread_stack,
    .thread_stack_size = K_THREAD_STACK_SIZEOF(cp_thread_stack),
};

static void cp_measure_thread(void *arg1, void *arg2, void *arg3)
{
    int err;
    uint32_t burst_count = 0;

    uint16_t channel_reading[CONFIG_SEQUENCE_SAMPLES][CHANNEL_COUNT];

    /* Options for the sequence sampling. */
    /* Note: Most ADC drivers do not support interval_us > 0.
     * Using burst mode (interval_us = 0) and collecting multiple reads
     * to achieve ~20 kHz effective sampling rate.
     */
    const struct adc_sequence_options options = {
        .extra_samplings = CONFIG_SEQUENCE_SAMPLES - 1,
        .interval_us = 50, // 20kHz
    };

    /* Configure the sampling sequence to be made. */
    struct adc_sequence sequence = {
        .buffer = channel_reading,
        /* buffer size in bytes, not number of samples */
        .buffer_size = sizeof(channel_reading),
        .resolution = CONFIG_SEQUENCE_RESOLUTION,
        .oversampling = 0,
        .options = &options,
    };

    if (!device_is_ready(adc)) {
        printf("ADC controller device %s not ready\n", adc->name);
        return;
    }

    /* Configure channels individually prior to sampling. */
    for (size_t i = 0U; i < CHANNEL_COUNT; i++) {
        sequence.channels |= BIT(channel_cfgs[i].channel_id);
        err = adc_channel_setup(adc, &channel_cfgs[i]);
        if (err < 0) {
            printf("Could not setup channel #%d (%d)\n", i, err);
            return;
        }
        if ((vrefs_mv[i] == 0) && (channel_cfgs[i].reference == ADC_REF_INTERNAL)) {
            vrefs_mv[i] = adc_ref_internal(adc);
        }
    }

    /* For 20 kHz burst sampling: collect CONFIG_SEQUENCE_SAMPLES per burst.
     * Bursts happen as fast as the ADC can acquire (no interval delay between samples).
     * To approximate continuous 20 kHz, collect bursts with minimal delay.
     */
    while (1) {
        // printf("ADC burst [%u]:\n", burst_count++);

        err = adc_read(adc, &sequence);
        if (err < 0) {
            printf("Could not read (%d)\n", err);
            k_msleep(1000);
            continue;
        }

        for (size_t channel_index = 0U; channel_index < CHANNEL_COUNT; channel_index++) {
            int32_t val_mv;

            printf("- %s, channel %" PRId32 ", %" PRId32 " sequence samples:\n", adc->name,
                   channel_cfgs[channel_index].channel_id, CONFIG_SEQUENCE_SAMPLES);

            int32_t min_raw = channel_reading[0][channel_index];
            int32_t max_raw = channel_reading[0][channel_index];

            for (size_t i = 1; i < CONFIG_SEQUENCE_SAMPLES; i++) {
                if (channel_reading[i][channel_index] < min_raw) {
                    min_raw = channel_reading[i][channel_index];
                }
                if (channel_reading[i][channel_index] > max_raw) {
                    max_raw = channel_reading[i][channel_index];
                }
            }
            printf("min: %" PRId32 ", max: %" PRId32 "", min_raw, max_raw);

            err = adc_raw_to_millivolts(vrefs_mv[channel_index],
                                        channel_cfgs[channel_index].gain, CONFIG_SEQUENCE_RESOLUTION, &min_raw);
            if ((err < 0) || vrefs_mv[channel_index] == 0) {
                printf(" (value in mV not available)\n");
            }
            err = adc_raw_to_millivolts(vrefs_mv[channel_index],
                            channel_cfgs[channel_index].gain, CONFIG_SEQUENCE_RESOLUTION, &max_raw);
            if ((err < 0) || vrefs_mv[channel_index] == 0) {
                printf(" (value in mV not available)\n");
            }

            printf("min: %" PRId32 ", max: %" PRId32 "\n", min_raw, max_raw);

            for (size_t sample_index = 0U; sample_index < CONFIG_SEQUENCE_SAMPLES; sample_index++) {
                uint8_t res = CONFIG_SEQUENCE_RESOLUTION;

                val_mv = channel_reading[sample_index][channel_index];

                printf("- - %" PRId32, val_mv);
                err = adc_raw_to_millivolts(vrefs_mv[channel_index],
                                            channel_cfgs[channel_index].gain, res, &val_mv);

                /* conversion to mV may not be supported, skip if not */
                if ((err < 0) || vrefs_mv[channel_index] == 0) {
                    printf(" (value in mV not available)\n");
                } else {
                    printf(" = %" PRId32 "mV\n", val_mv);
                }
            }
        }
    }
}

int cp_sense_init(void)
{
    struct cp_sense_ctx *ctx = &cp_ctx;
    k_tid_t tid =
        k_thread_create(&ctx->thread, ctx->thread_stack, ctx->thread_stack_size, cp_measure_thread,
                        ctx, NULL, NULL, K_PRIO_PREEMPT(8), 0, K_NO_WAIT);
    return 0;
}
