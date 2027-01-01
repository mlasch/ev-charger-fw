/* SPDX-License-Identifier: Apache-2.0 */
#include "cp_decode.h"

#include <zephyr/sys/util.h>

/* Invert the proposed divider using kOhms. This is a model, not a measured fit. */
int32_t cp_from_pin_mv(int32_t pin_mv, int32_t bias_mv)
{
    return pin_mv + DIV_ROUND_CLOSEST((pin_mv - bias_mv) * 470, 56) +
           DIV_ROUND_CLOSEST(pin_mv * 470, 100);
}

/* Both board overlays use 12-bit single-ended SAADC, internal 600 mV, gain 1/6. */
static int32_t mean_mv(int32_t sum, unsigned int count)
{
    return DIV_ROUND_CLOSEST((int64_t)sum * 3600, 4096 * (int32_t)count);
}

void cp_decode(const int16_t samples[CP_SAMPLE_COUNT], int32_t bias_mv,
               struct cp_measurement *out)
{
    *out = (struct cp_measurement){.min_raw = samples[0], .max_raw = samples[0]};
    int32_t sum = 0;

    for (unsigned int i = 0; i < CP_SAMPLE_COUNT; ++i) {
        out->min_raw = MIN(out->min_raw, samples[i]);
        out->max_raw = MAX(out->max_raw, samples[i]);
        sum += samples[i];
    }
    if (out->min_raw <= 0 || out->max_raw >= 4095) {
        return;
    }

    /* A and B can be static before the first PWM command. */
    int span = out->max_raw - out->min_raw;
    if (span < 64) {
        out->high_mv = cp_from_pin_mv(mean_mv(sum, CP_SAMPLE_COUNT), bias_mv);
        out->low_mv = out->high_mv;
        out->valid = true;
        return;
    }

    /* Expect 20 cycles at 1 kHz. Ignore samples near switching edges
     * when estimating plateaus, and reject incomplete / irregular bursts.
     */
    int lower = out->min_raw + span / 5;
    int upper = out->max_raw - span / 5;
    int32_t high_sum = 0, low_sum = 0;
    unsigned int highs = 0, lows = 0, rises = 0, first = 0, last = 0;
    bool high = samples[0] >= upper;

    for (unsigned int i = 0; i < CP_SAMPLE_COUNT; ++i) {
        if (samples[i] <= lower) {
            low_sum += samples[i];
            lows++;
            high = false;
        } else if (samples[i] >= upper) {
            high_sum += samples[i];
            highs++;
            if (!high) {
                if (rises == 0) {
                    first = i;
                } else if (i - last < 18 || i - last > 22) {
                    return;
                }
                last = i;
                rises++;
                high = true;
            }
        }
    }
    if (rises < 18 || highs < 160 || lows < 160) {
        return;
    }
    out->frequency_hz = (rises - 1) * 1000000U / ((last - first) * CP_SAMPLE_INTERVAL_US);
    out->duty_per_mille = highs * 1000U / (highs + lows);
    out->high_mv = cp_from_pin_mv(mean_mv(high_sum, highs), bias_mv);
    out->low_mv = cp_from_pin_mv(mean_mv(low_sum, lows), bias_mv);
    out->valid = out->frequency_hz >= 950 && out->frequency_hz <= 1050 &&
                 out->low_mv >= -13000 && out->low_mv <= -10000;
}
