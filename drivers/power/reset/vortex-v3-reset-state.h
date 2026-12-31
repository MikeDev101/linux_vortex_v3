/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Vortex V3: what the last reset was, and whether the charging kill switch outlives it. Pure code, shared with the
 * host tests.
 *
 * The state byte is RTC_AL_DOW[15:8] of the MT6357 ("RTC_NEW_SPARE2", reserved in the vendor kernel). It lives in the
 * RTC supply domain, so it outlives a watchdog bite, a panic, a long press and a PMIC reset, and is lost (0) only when
 * the battery is taken out long enough. One byte holds both facts, so they can never disagree.
 */
#ifndef VORTEX_V3_RESET_STATE_H
#define VORTEX_V3_RESET_STATE_H

/* Four values that differ from each other, from 0x00 and from 0xff in at least four bits. */
#define VORTEX_STATE_NONE		0x00
#define VORTEX_STATE_RUNNING		0xa5
#define VORTEX_STATE_ORDERLY		0x5a
#define VORTEX_STATE_RUNNING_KILLED	0x96
#define VORTEX_STATE_ORDERLY_KILLED	0x69

enum vortex_reset_reason {
	VORTEX_RESET_NORMAL = 0,	/* the kernel shut down in order */
	VORTEX_RESET_POWER_LOSS,	/* no record: battery was out, or the first boot of this kernel */
	VORTEX_RESET_WATCHDOG,
	VORTEX_RESET_PANIC,
	VORTEX_RESET_LONG_PRESS,
	VORTEX_RESET_FORCED,		/* restarted without shutting down (SysRq-B, emergency restart) */
	VORTEX_RESET_UNKNOWN,		/* forced, no record of how */
};

/* What the previous kernel left in the reserved RAM, if it outlived the reset. */
enum vortex_reset_note {
	VORTEX_NOTE_NONE = 0,		/* RAM lost, or never written */
	VORTEX_NOTE_RUNNING,
	VORTEX_NOTE_PANIC,
	VORTEX_NOTE_RESTART,
};

struct vortex_reset_verdict {
	enum vortex_reset_reason reason;
	int killed;
};

static inline struct vortex_reset_verdict vortex_reset_classify(unsigned int state, enum vortex_reset_note note,
								int long_press)
{
	struct vortex_reset_verdict v = { VORTEX_RESET_UNKNOWN, 0 };
	int orderly = state == VORTEX_STATE_ORDERLY || state == VORTEX_STATE_ORDERLY_KILLED;

	if (state == VORTEX_STATE_NONE) {
		v.reason = VORTEX_RESET_POWER_LOSS;
		return v;
	}
	if (note == VORTEX_NOTE_PANIC)
		v.reason = VORTEX_RESET_PANIC;
	else if (long_press)
		v.reason = VORTEX_RESET_LONG_PRESS;
	else if (note == VORTEX_NOTE_RUNNING)
		/* RAM kept, and neither a panic nor the restart path ran: the hardware reset a kernel that was gone. */
		v.reason = VORTEX_RESET_WATCHDOG;
	else if (orderly)
		v.reason = VORTEX_RESET_NORMAL;
	else if (note == VORTEX_NOTE_RESTART)
		v.reason = VORTEX_RESET_FORCED;

	/* Only a verified orderly restart clears the kill switch; a byte nobody wrote counts as killed. */
	v.killed = v.reason != VORTEX_RESET_NORMAL && state != VORTEX_STATE_RUNNING && state != VORTEX_STATE_ORDERLY;
	return v;
}

/* A crash of the boot loader itself, as its SRAM console tells it. */
enum vortex_boot_loader_crash {
	VORTEX_BL_CRASH_NONE = 0,
	VORTEX_BL_CRASH_OLD,		/* copied back from a record on the eMMC: happened long ago */
	VORTEX_BL_CRASH_NEW,		/* since the last start of this kernel */
};

#define VORTEX_BL_EXP_LK_CRASH		6
#define VORTEX_BL_EXP_NONE		0xffffffffU	/* no valid crash type in the word */

/* @marked: what this kernel wrote into the console at its last start is still there. */
static inline enum vortex_boot_loader_crash vortex_boot_loader_crash(unsigned int exp_type, int marked)
{
	if (exp_type != VORTEX_BL_EXP_LK_CRASH)
		return VORTEX_BL_CRASH_NONE;
	return marked ? VORTEX_BL_CRASH_NEW : VORTEX_BL_CRASH_OLD;
}

#endif
