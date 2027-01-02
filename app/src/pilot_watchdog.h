/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include <zephyr/device.h>

/* Return the feed channel or a negative errno. Any failure requires FAULT. */
int pilot_watchdog_start(const struct device *watchdog, bool *start_in_fault);
