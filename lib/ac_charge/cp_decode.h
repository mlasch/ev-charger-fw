/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include <lib/ac_charge.h>

#define CP_SAMPLE_INTERVAL_US 50U
#define CP_SAMPLE_COUNT 400U

int32_t cp_from_pin_mv(int32_t pin_mv, int32_t bias_mv);
void cp_decode(const int16_t samples[CP_SAMPLE_COUNT], int32_t bias_mv,
               struct cp_measurement *out);
