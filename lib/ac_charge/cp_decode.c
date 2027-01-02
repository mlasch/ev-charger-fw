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

/* Provisional bench windows. The gaps must not be averaged into a state. */
enum cp_level cp_level_from_mv(int32_t mv)
{
    if (mv >= 11000 && mv <= 13000) {
        return CP_LEVEL_A;
    }
    if (mv >= 8000 && mv <= 10000) {
        return CP_LEVEL_B;
    }
    if (mv >= 5000 && mv <= 7000) {
        return CP_LEVEL_C;
    }
    if (mv >= 2000 && mv <= 4000) {
        return CP_LEVEL_D;
    }
    return CP_LEVEL_INVALID;
}

const char *cp_issue_name(enum cp_issue issue)
{
    static const char *const names[] = {
        [CP_OK] = "ok",
        [CP_CLIPPED] = "clipped ADC",
        [CP_BAD_PERIOD] = "period",
        [CP_BAD_DUTY] = "duty",
        [CP_BAD_HIGH] = "positive plateau",
        [CP_BAD_LOW] = "negative plateau",
        [CP_LEVEL_CHANGE] = "level transition",
        [CP_MISSING_PWM] = "missing PWM",
        [CP_UNEXPECTED_PWM] = "unexpected PWM",
        [CP_INCOMPLETE] = "incomplete burst",
        [CP_STALE] = "stale capture",
    };
    return (unsigned int)issue < ARRAY_SIZE(names) ? names[issue] : "unknown";
}

#define PERIOD_SAMPLES (1000U / CP_SAMPLE_INTERVAL_US)
#define EDGE_GUARD     1U

bool cp_negative_plateau(int32_t mv)
{
    return mv >= -13000 && mv <= -10000;
}

/* Check every interior sample, even in a partial first or last plateau.
 * One sample at either end may be settling. Never use edge samples for
 * voltage or discard a bad plateau by pooling it with other cycles.
 */
static enum cp_issue check_plateau(const int16_t *samples, unsigned int length, bool high,
                                   int32_t bias_mv, struct cp_measurement *out)
{
    if (length <= 2 * EDGE_GUARD) {
        return CP_OK; /* Only possible at a capture boundary after width checks. */
    }

    int32_t sum = 0;
    enum cp_level level = cp_level_from_mv(out->high_mv);
    bool changed = false;
    for (unsigned int i = EDGE_GUARD; i < length - EDGE_GUARD; i++) {
        int32_t mv = cp_from_pin_mv(mean_mv(samples[i], 1), bias_mv);
        if (high) {
            enum cp_level observed = cp_level_from_mv(mv);
            if (observed == CP_LEVEL_INVALID) {
                return CP_BAD_HIGH;
            }
            if (level != CP_LEVEL_INVALID && observed != level) {
                changed = true;
            }
            level = observed;
        } else if (!cp_negative_plateau(mv)) {
            return CP_BAD_LOW;
        }
        sum += samples[i];
    }
    if (changed) {
        return CP_LEVEL_CHANGE;
    }
    int32_t mv = cp_from_pin_mv(mean_mv(sum, length - 2 * EDGE_GUARD), bias_mv);
    if (high) {
        out->high_mv = mv;
    } else {
        out->low_mv = mv;
    }
    return CP_OK;
}

static enum cp_issue decode_pwm(const int16_t *samples, int32_t bias_mv, struct cp_measurement *out)
{
    /* This decoder only supports the 50% bench waveform at 20 ksps. */
    if (out->command.percent != CP_BENCH_DUTY_PERCENT) {
        return CP_UNEXPECTED_PWM;
    }

    int midpoint = (out->min_raw + out->max_raw) / 2;
    unsigned int start = 0, previous = 0, elapsed = 0, positive = 0;
    bool high = samples[0] > midpoint;
    bool changed = false;
    const unsigned int expected = PERIOD_SAMPLES * out->command.percent / 100U;

    for (unsigned int i = 1; i <= CP_SAMPLE_COUNT; ++i) {
        bool end = i == CP_SAMPLE_COUNT;
        if (!end && (samples[i] > midpoint) == high) {
            continue;
        }

        unsigned int length = i - start;
        bool complete = start != 0 && !end;
        /* Each edge is quantized to one 50 us sample. Partial runs can
         * be shorter, but cannot overrun the commanded pulse width.
         */
        unsigned int width = high ? expected : PERIOD_SAMPLES - expected;
        if (length > width + 1 || (complete && length + 1 < width)) {
            return CP_BAD_DUTY;
        }

        enum cp_issue issue = check_plateau(&samples[start], length, high, bias_mv, out);
        if (issue == CP_LEVEL_CHANGE) {
            changed = true; /* Keep checking for harder faults in later cycles. */
        } else if (issue != CP_OK) {
            return issue;
        }

        /* Check both rise-to-rise and fall-to-fall spacing. Count only
         * complete rise/fall/rise cycles for the published diagnostics.
         */
        if (complete && previous != 0) {
            unsigned int period = previous + length;
            if (period + 1 < PERIOD_SAMPLES || period > PERIOD_SAMPLES + 1) {
                return CP_BAD_PERIOD;
            }
            if (!high) {
                elapsed += period;
                positive += previous;
                out->cycles++;
            }
        }
        previous = complete ? length : 0;
        high = !high;
        start = i;
    }
    if (changed) {
        return CP_LEVEL_CHANGE;
    }
    if (out->cycles < CP_MIN_CYCLES) {
        return CP_INCOMPLETE;
    }
    out->frequency_hz = out->cycles * 1000000U / (elapsed * CP_SAMPLE_INTERVAL_US);
    out->duty_per_mille = positive * 1000U / elapsed;
    if (out->frequency_hz < 950 || out->frequency_hz > 1050) {
        return CP_BAD_PERIOD;
    }
    return CP_OK;
}

void cp_decode(const int16_t samples[CP_SAMPLE_COUNT], int32_t bias_mv, struct cp_command command,
               struct cp_measurement *out)
{
    *out =
        (struct cp_measurement){.command = command, .min_raw = samples[0], .max_raw = samples[0]};
    int32_t sum = 0;

    for (unsigned int i = 0; i < CP_SAMPLE_COUNT; ++i) {
        out->min_raw = MIN(out->min_raw, samples[i]);
        out->max_raw = MAX(out->max_raw, samples[i]);
        sum += samples[i];
    }
    if (out->min_raw <= 0 || out->max_raw >= 4095) {
        out->issue = CP_CLIPPED;
    } else if (out->max_raw - out->min_raw < 64) {
        out->high_mv = cp_from_pin_mv(mean_mv(sum, CP_SAMPLE_COUNT), bias_mv);
        out->low_mv = out->high_mv;
        if (command.percent == 0) {
            /* The divider model is monotonic. Both extrema must be in
             * the negative window, even for a nearly flat burst.
             */
            if (!cp_negative_plateau(cp_from_pin_mv(mean_mv(out->min_raw, 1), bias_mv)) ||
                !cp_negative_plateau(cp_from_pin_mv(mean_mv(out->max_raw, 1), bias_mv))) {
                out->issue = CP_BAD_LOW;
            }
        } else if (command.percent < 100) {
            out->issue = CP_MISSING_PWM;
        }
    } else {
        out->issue = decode_pwm(samples, bias_mv, out);
    }
    out->valid = out->issue == CP_OK;
}
