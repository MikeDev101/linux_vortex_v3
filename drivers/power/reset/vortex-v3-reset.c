// SPDX-License-Identifier: GPL-2.0-only
/*
 * Vortex V3: why the phone last restarted, and the charging kill switch that outlives a forced restart.
 *
 * The boot chain cannot tell: it reports "lk_crash" on every boot, and has cleared the TOPRGU and MT6357 reset
 * status registers before Linux runs. So the kernel keeps its own record:
 *  - one byte in the RTC domain of the MT6357 (vortex-v3-reset-state.h) says "running" from boot on and "orderly"
 *    once the charger driver has shut down with the charger off, and carries the kill switch;
 *  - a note in the reserved RAM at 0x44400000, next to ramoops, says how a forced restart came about. It can be
 *    written from a panic, where the PMIC cannot be reached safely. It only explains; the byte decides.
 * The PMIC's own long-press flag is read as well.
 */
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/kobject.h>
#include <linux/mfd/mt6397/rtc.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/panic_notifier.h>
#include <linux/power/vortex-v3-reset.h>
#include <linux/reboot.h>
#include <linux/regmap.h>
#include <linux/sysfs.h>

#include "vortex-v3-reset-state.h"

#define NOTE_PHYS	0x44400000	/* /reserved-memory/ram-console@44400000 */
#define NOTE_MAGIC	0x56335253	/* "V3RS" */

/* The preloader's copy of the TOPRGU status in SRAM (stock ram_console header). Shown for diagnosis only. */
#define PRELOADER_PHYS	0x0010dc00
#define PRELOADER_SIG	0x43474244

#define MT6357_STRUP_CON4	0x0a1c
#define MT6357_JUST_PWRKEY_RST	BIT(14)
#define MT6357_CLR_JUST_RST	BIT(4)

static const char * const reason_names[] = {
	[VORTEX_RESET_NORMAL] = "normal",
	[VORTEX_RESET_POWER_LOSS] = "power_loss_or_first_boot",
	[VORTEX_RESET_WATCHDOG] = "watchdog",
	[VORTEX_RESET_PANIC] = "panic",
	[VORTEX_RESET_LONG_PRESS] = "long_press",
	[VORTEX_RESET_FORCED] = "forced_restart",
	[VORTEX_RESET_UNKNOWN] = "unknown_forced",
};

struct reset_note {
	u32 magic;
	u32 note;
	u32 inverse;
};

static DEFINE_MUTEX(state_lock);
static bool ready, killed, kill_stored;
static struct vortex_reset_verdict verdict;
static enum vortex_reset_note last_note;
static unsigned int last_state, last_strup;
static u32 last_preloader = ~0U;
static struct reset_note __iomem *note_mem;

static void write_note(enum vortex_reset_note note)
{
	if (!note_mem)
		return;
	writel(0, &note_mem->magic);
	writel(note, &note_mem->note);
	writel(~(u32)note, &note_mem->inverse);
	writel(note == VORTEX_NOTE_NONE ? 0 : NOTE_MAGIC, &note_mem->magic);
	/* Push it out to RAM before a reset can follow. */
	(void)readl(&note_mem->magic);
}

static enum vortex_reset_note read_note(void)
{
	u32 note;

	if (!note_mem || readl(&note_mem->magic) != NOTE_MAGIC)
		return VORTEX_NOTE_NONE;
	note = readl(&note_mem->note);
	if (note != ~readl(&note_mem->inverse) || note > VORTEX_NOTE_RESTART)
		return VORTEX_NOTE_NONE;
	return note;
}

static int on_panic(struct notifier_block *nb, unsigned long action, void *data)
{
	write_note(VORTEX_NOTE_PANIC);
	return NOTIFY_DONE;
}

static struct notifier_block panic_nb = { .notifier_call = on_panic, .priority = INT_MAX };

/* Runs in the restart path right before the watchdog driver resets the phone. A panic that restarts stays a panic. */
static int on_restart(struct sys_off_data *data)
{
	if (read_note() != VORTEX_NOTE_PANIC)
		write_note(VORTEX_NOTE_RESTART);
	return NOTIFY_DONE;
}

static int store_state(bool orderly)
{
	u8 want = orderly ? (killed ? VORTEX_STATE_ORDERLY_KILLED : VORTEX_STATE_ORDERLY) :
			    (killed ? VORTEX_STATE_RUNNING_KILLED : VORTEX_STATE_RUNNING);
	u8 got;
	int ret = mt6397_rtc_vortex_write(want);

	if (!ret)
		ret = mt6397_rtc_vortex_read(&got);
	if (!ret && got != want)
		ret = -EIO;
	if (killed)
		kill_stored = !ret;
	if (ret)
		pr_err("vortex-reset: cannot store the reset record: %d\n", ret);
	return ret;
}

int vortex_v3_reset_ready(struct regmap *pmic)
{
	u8 state;
	int ret = 0;

	mutex_lock(&state_lock);
	if (ready)
		goto out;
	ret = mt6397_rtc_vortex_read(&state);
	if (!ret)
		ret = regmap_read(pmic, MT6357_STRUP_CON4, &last_strup);
	if (ret)
		goto out;
	/* The flag stays set until cleared; a later restart must not be taken for a long press. */
	if (last_strup & MT6357_JUST_PWRKEY_RST) {
		regmap_set_bits(pmic, MT6357_STRUP_CON4, MT6357_CLR_JUST_RST);
		regmap_clear_bits(pmic, MT6357_STRUP_CON4, MT6357_CLR_JUST_RST);
	}
	last_state = state;
	verdict = vortex_reset_classify(state, last_note, !!(last_strup & MT6357_JUST_PWRKEY_RST));
	killed = verdict.killed;
	ready = true;
	write_note(VORTEX_NOTE_RUNNING);
	(void)store_state(false);
	pr_notice("vortex-reset: last restart: %s; charging kill switch: %s (state=0x%02x note=%d strup4=0x%04x preloader=0x%x)\n",
		  reason_names[verdict.reason], killed ? "STILL LATCHED" : "clear",
		  last_state, last_note, last_strup, last_preloader);
out:
	mutex_unlock(&state_lock);
	return ret;
}

const char *vortex_v3_reset_reason(void)
{
	return READ_ONCE(ready) ? reason_names[verdict.reason] : "not_read";
}

/* Without a record there is no way to know, so the answer is the safe one. */
bool vortex_v3_charge_killed(void)
{
	return !READ_ONCE(ready) || READ_ONCE(killed);
}

bool vortex_v3_charge_kill_stored(void)
{
	return READ_ONCE(kill_stored);
}

int vortex_v3_charge_kill(void)
{
	int ret;

	mutex_lock(&state_lock);
	WRITE_ONCE(killed, true);
	ret = ready ? store_state(false) : -ENODEV;
	mutex_unlock(&state_lock);
	return ret;
}

int vortex_v3_reset_orderly(void)
{
	int ret = -ENODEV;

	mutex_lock(&state_lock);
	if (ready)
		ret = store_state(true);
	/* After a power-off the RAM may or may not fade; leave no note to misread. */
	if (!ret && system_state != SYSTEM_RESTART)
		write_note(VORTEX_NOTE_NONE);
	mutex_unlock(&state_lock);
	return ret;
}

static ssize_t reason_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%s\n", vortex_v3_reset_reason());
}

static ssize_t detail_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "reason=%s\nstate=0x%02x\nnote=%d\nstrup_con4=0x%04x\npreloader_status=0x%x\n",
			  vortex_v3_reset_reason(), last_state, last_note, last_strup, last_preloader);
}

static struct kobj_attribute reason_attr = __ATTR_RO(reason);
static struct kobj_attribute detail_attr = __ATTR_RO(detail);
static struct attribute *reset_attrs[] = { &reason_attr.attr, &detail_attr.attr, NULL };
static const struct attribute_group reset_group = { .name = "vortex_reset", .attrs = reset_attrs };

static int __init vortex_v3_reset_init(void)
{
	u32 __iomem *preloader;

	if (!of_machine_is_compatible("vortex,v3"))
		return 0;

	preloader = ioremap(PRELOADER_PHYS, 0x100);
	if (preloader) {
		u32 offset = readl(&preloader[1]);

		if (readl(&preloader[0]) == PRELOADER_SIG && offset >= 0x20 && offset <= 0xfc && !(offset & 3))
			last_preloader = readl(&preloader[offset / 4]);
		iounmap(preloader);
	}

	note_mem = ioremap(NOTE_PHYS, sizeof(*note_mem));
	if (!note_mem)
		pr_err("vortex-reset: no memory for the restart note\n");
	last_note = read_note();

	atomic_notifier_chain_register(&panic_notifier_list, &panic_nb);
	if (IS_ERR(register_sys_off_handler(SYS_OFF_MODE_RESTART, 255, on_restart, NULL)))
		pr_err("vortex-reset: no restart handler; a forced restart will look like a watchdog\n");

	return sysfs_create_group(kernel_kobj, &reset_group);
}

/* Before the charger driver, so the note is read before anything can overwrite it. */
subsys_initcall(vortex_v3_reset_init);
