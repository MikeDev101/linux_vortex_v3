/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Vortex V3 charging guard: decides when charging has become abnormal.
 *
 * The charge policy (mt6357-vendor-linear.h) already pauses for a hot battery, a weak or missing supply, a full
 * battery and so on. This guard is the check on that policy and on the hardware: it trips only when a protection did
 * not do its job or the readings make no sense. A trip latches the kill switch. Losing USB power, a sagging supply and
 * reconnecting never trip it.
 *
 * Every limit needs several passes in a row, because single readings are noisy: the charger-path current is the
 * difference of two ADC conversions and was seen at 1054 mA for one sample while the fuel gauge read 386 mA.
 *
 * Pure code, shared with the host tests.
 */
#ifndef VORTEX_V3_CHARGE_GUARD_H
#define VORTEX_V3_CHARGE_GUARD_H

enum vortex_guard_trip {
	VORTEX_TRIP_NONE = 0,
	VORTEX_TRIP_USER,		/* asked for through sysfs */
	VORTEX_TRIP_TEMPERATURE,	/* at the hard limit while charging or soon after */
	VORTEX_TRIP_OVERVOLTAGE,	/* battery above what the CV loop allows */
	VORTEX_TRIP_OVERCURRENT,	/* above the programmed current */
	VORTEX_TRIP_CURRENT_WHEN_OFF,	/* charging although switched off */
	VORTEX_TRIP_CHARGE_TIME,	/* safety timer ran out */
	VORTEX_TRIP_NO_TERMINATION,	/* still absorbing current when top-off timed out */
	VORTEX_TRIP_SENSORS,		/* readings failing while charging is wanted */
	VORTEX_TRIP_STUCK_READINGS,	/* readings frozen while charging */
	VORTEX_TRIP_CONTROL,		/* charger does not follow its registers */
	VORTEX_TRIP_WATCHDOG,		/* safety loop missed the charger watchdog */
	VORTEX_TRIP_COUNT,
};

struct vortex_guard_config {
	int temp_limit_0p1c;
	unsigned int temp_window_sec;	/* still counts as charging heat this long after it stopped */
	int vbat_limit_uv;
	int gauge_limit_ua;
	int path_limit_ua;
	int off_current_ua;
	unsigned int max_charge_sec;
	int full_current_ua;
};

struct vortex_guard_input {
	int valid;			/* voltage, current and temperature were all read */
	int wanted;			/* charging is permitted and USB was there at the last good reading */
	int online;
	int commanded_on;		/* the last pass left the charger on */
	int chr_en;			/* CHR_EN as the hardware reports it now */
	int vbat_uv;
	int gauge_ua;			/* into the battery, positive */
	int path_ua;			/* out of the charger, positive */
	int path_valid;
	int temp_0p1c;
	int control_failed;		/* enabling or the protection settings did not verify */
	int disable_failed;		/* CHR_EN would not clear */
	int watchdog_expired;
	int battery_full;
	int topoff_timeout;		/* full was declared by time, not by current */
	int policy_timeout;
	int raw_signature;		/* changes when any raw reading changes */
};

struct vortex_guard {
	unsigned int charge_sec;
	unsigned int since_on_sec;
	unsigned int off_sec;
	unsigned int hot, high, over_gauge, over_path, off_current, sensors, control, stuck_sec;
	int last_signature;
	int full_current_ua;		/* slow average of the gauge, for the top-off verdict */
};

static inline unsigned int vortex_guard_add(unsigned int a, unsigned int b)
{
	return a > ~0U - b ? ~0U : a + b;
}

static inline void vortex_guard_init(struct vortex_guard *g)
{
	*g = (struct vortex_guard){ .since_on_sec = ~0U };
}

/* One pass of the safety loop, before the charger is fed or switched. @dt: seconds since the last pass. */
static inline enum vortex_guard_trip vortex_guard_step(struct vortex_guard *g, const struct vortex_guard_config *c,
						       const struct vortex_guard_input *in, unsigned int dt)
{
	if (in->watchdog_expired)
		return VORTEX_TRIP_WATCHDOG;
	if (in->disable_failed)
		return VORTEX_TRIP_CONTROL;
	/* With USB gone a failed enable is expected; only count it while power is there. */
	if (in->control_failed && in->online) {
		if (++g->control >= 5)
			return VORTEX_TRIP_CONTROL;
	} else if (in->commanded_on || !in->online) {
		g->control = 0;
	}

	if (in->commanded_on) {
		g->since_on_sec = 0;
		g->off_sec = 0;
		g->charge_sec = vortex_guard_add(g->charge_sec, dt);
	} else {
		g->since_on_sec = vortex_guard_add(g->since_on_sec, dt);
		g->off_sec = vortex_guard_add(g->off_sec, dt);
	}

	if (!in->valid) {
		/* Charging is already off without readings; failing over and over is what is abnormal. */
		g->sensors = in->wanted ? g->sensors + 1 : 0;
		return g->sensors >= 10 ? VORTEX_TRIP_SENSORS : VORTEX_TRIP_NONE;
	}
	g->sensors = 0;

	g->hot = in->temp_0p1c >= c->temp_limit_0p1c && g->since_on_sec <= c->temp_window_sec ? g->hot + 1 : 0;
	if (g->hot >= 3)
		return VORTEX_TRIP_TEMPERATURE;

	g->high = in->vbat_uv > c->vbat_limit_uv ? g->high + 1 : 0;
	if (g->high >= 3)
		return VORTEX_TRIP_OVERVOLTAGE;

	g->over_gauge = in->gauge_ua > c->gauge_limit_ua ? g->over_gauge + 1 : 0;
	g->over_path = in->path_valid && in->path_ua > c->path_limit_ua ? g->over_path + 1 : 0;
	if (g->over_gauge >= 3 || g->over_path >= 5)
		return VORTEX_TRIP_OVERCURRENT;

	/* The gauge averages over a moment, so leave it 3 s after switching off. */
	g->off_current = !in->commanded_on && g->off_sec >= 3 && (in->chr_en || in->gauge_ua > c->off_current_ua) ?
			 g->off_current + 1 : 0;
	if (g->off_current >= 5)
		return VORTEX_TRIP_CURRENT_WHEN_OFF;

	/* Off for a second every ten is part of charging. */
	if (in->raw_signature != g->last_signature || g->off_sec >= 3)
		g->stuck_sec = 0;
	else
		g->stuck_sec = vortex_guard_add(g->stuck_sec, dt);
	g->last_signature = in->raw_signature;
	if (g->stuck_sec >= 60)
		return VORTEX_TRIP_STUCK_READINGS;

	if (in->commanded_on)
		g->full_current_ua += (in->gauge_ua - g->full_current_ua) / 8;

	if (in->battery_full) {
		if (in->topoff_timeout && g->full_current_ua > c->full_current_ua)
			return VORTEX_TRIP_NO_TERMINATION;
		g->charge_sec = 0;
		g->full_current_ua = 0;
	} else if (!in->online) {
		g->charge_sec = 0;
		g->full_current_ua = 0;
	}
	if (in->policy_timeout || g->charge_sec > c->max_charge_sec)
		return VORTEX_TRIP_CHARGE_TIME;

	return VORTEX_TRIP_NONE;
}

#define VORTEX_STALL_SEC	30
#define VORTEX_STALL_UA		50000

/*
 * Switched on, but nothing comes through the charger: not dangerous, so never a trip, but it must not be called
 * charging. Judged by the charger's own path, because the battery can drain under load with a working charger. One second in ten
 * without current is part of charging. *since is 0 while not charging.
 */
static inline int vortex_charge_stalled(long long *since, int charging, int path_valid, int path_ua, long long now)
{
	if (!charging) {
		*since = 0;
		return 0;
	}
	if (!*since || !path_valid || path_ua >= VORTEX_STALL_UA)
		*since = now;
	return now - *since >= VORTEX_STALL_SEC;
}

#endif
