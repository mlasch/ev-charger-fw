/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include <lib/ac_charge.h>

#define CP_SAMPLE_INTERVAL_US 50U
#define CP_SAMPLE_COUNT       400U

/* The bench drives 1 kHz at 50%. A 20 ms window can start mid-cycle. */
#define CP_BENCH_DUTY_PERCENT 50U
#define CP_MIN_CYCLES         18U
#define CP_MAX_AGE_MS         500

enum cp_level {
    CP_LEVEL_INVALID,
    CP_LEVEL_A,
    CP_LEVEL_B,
    CP_LEVEL_C,
    CP_LEVEL_D,
};

bool cp_negative_plateau(int32_t mv);
enum cp_level cp_level_from_mv(int32_t mv);
const char *cp_issue_name(enum cp_issue issue);
int32_t cp_from_pin_mv(int32_t pin_mv, int32_t bias_mv);
void cp_decode(const int16_t samples[CP_SAMPLE_COUNT], int32_t bias_mv, struct cp_command command,
               struct cp_measurement *out);
