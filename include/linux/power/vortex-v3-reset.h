/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_POWER_VORTEX_V3_RESET_H
#define _LINUX_POWER_VORTEX_V3_RESET_H

#include <linux/types.h>

struct regmap;

/* Vortex V3 reset record and charging kill switch; see drivers/power/reset/vortex-v3-reset.c. All of it may sleep. */

/* -EPROBE_DEFER until the RTC that holds the record is there; then 0, for good. */
int vortex_v3_reset_ready(struct regmap *pmic);
const char *vortex_v3_reset_reason(void);
bool vortex_v3_charge_killed(void);
/* True when the kill switch is also stored where it outlives a forced restart. */
bool vortex_v3_charge_kill_stored(void);
/* Latch it. Nothing can undo this before the next orderly restart. */
int vortex_v3_charge_kill(void);
/* The charger is confirmed off and the kernel is going down in order. */
int vortex_v3_reset_orderly(void);

#endif
