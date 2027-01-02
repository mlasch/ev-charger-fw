/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(pwm, CONFIG_AC_CHARGE_LOG_LEVEL);

#include "cp_control.h"

#include <zephyr/drivers/pwm.h>
#include <zephyr/kernel.h>

static const struct pwm_dt_spec cp_pwm = PWM_DT_SPEC_GET(DT_ALIAS(cp_pwm));

#define PWM_PERIOD_NS 1000000U /* 1 ms = 1 kHz */

int cp_pwm_write(uint8_t percent)
{
    if (percent > 100) {
        return -EINVAL;
    }

    uint32_t pulse_ns = (PWM_PERIOD_NS * percent) / 100U;

    return pwm_set_dt(&cp_pwm, PWM_PERIOD_NS, pulse_ns);
}

int init_ac_charge(bool start_in_fault)
{
    int ret;
    if (!pwm_is_ready_dt(&cp_pwm)) {
        LOG_ERR("PWM device not ready");
        return -ENODEV;
    }

    ret = cp_sense_init();
    if (ret < 0) {
        return ret;
    }

    return start_in_fault ? ac_charge_sm_init_fault() : ac_charge_sm_init();
}
