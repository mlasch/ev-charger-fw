/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include <lib/ac_charge.h>

/* Only the state machine writes the output. */
int cp_pwm_write(uint8_t percent);
