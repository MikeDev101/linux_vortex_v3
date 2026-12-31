// SPDX-License-Identifier: GPL-2.0-only

#ifndef _LINUX_POWER_MT6357_CHARGER_H
#define _LINUX_POWER_MT6357_CHARGER_H

#include <linux/kconfig.h>
#include <linux/types.h>

#if IS_REACHABLE(CONFIG_BATTERY_MT6357)
void mt6357_usb_set_budget(unsigned int ma, bool configured);
#else
static inline void mt6357_usb_set_budget(unsigned int ma, bool configured)
{
}
#endif

#endif
