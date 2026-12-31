// SPDX-License-Identifier: GPL-2.0-only
/*
 * Vortex V3: why the phone last restarted, and the charging kill switch that outlives a forced restart.
 *
 * The boot chain cannot tell: it has cleared the TOPRGU and MT6357 reset status registers before Linux runs. So the
 * kernel keeps its own record:
 *  - one byte in the RTC domain of the MT6357 (vortex-v3-reset-state.h) says "running" from boot on and "orderly"
 *    once the charger driver has shut down with the charger off, and carries the kill switch;
 *  - a note in the reserved RAM at 0x44400000, next to ramoops, says how a forced restart came about. It can be
 *    written from a panic, where the PMIC cannot be reached safely. It only explains; the byte decides.
 * What the boot loader leaves of the PMIC's own long-press flag is read as well (vortex_reset_long_press()).
 *
 * The boot loader keeps a word in SRAM for the kind of the last crash (struct last_reboot_reason in the vendor's
 * ram_console) and turns it into androidboot.bootreason. Its own crash handler writes 6 (lk_crash) there; it is cleared
 * here, as the vendor kernel does. That is not enough: the boot loader once saved the whole console to the expdb
 * partition, and copies it back at every start for as long as it differs from the live one, which only the vendor's
 * crash daemon ends (it empties expdb). bootreason=lk_crash is then about that old crash, every time. The copy also
 * wipes a mark that this kernel leaves at the end of the console, and a crash that really happens does not:
 * vortex_reset/boot_loader_crash tells the two apart.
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

/* The boot chain's ram_console header in SRAM (/chosen ram_console), as 32-bit words. */
#define RAMCON_PHYS		0x0010dc00
#define RAMCON_SIZE		0x800
#define RAMCON_SIG		0x43474244
#define RAMCON_HEADER_SIZE	64
#define RAMCON_W_SIG		0
#define RAMCON_W_OFF_PL		1	/* preloader: its copy of the TOPRGU status, shown for diagnosis only */
#define RAMCON_W_SZ_LK		6
#define RAMCON_W_OFF_LLK	5
#define RAMCON_W_OFF_LINUX	11	/* fiq_step, exp_type, ... */
#define RAMCON_EXP_MAGIC	0xaeedead0
#define RAMCON_W_MARK		(RAMCON_SIZE / 4 - 1)	/* ours; unused by the boot chain */
#define RAMCON_MARK		0x56334c4b

#define MT6357_STRUP_CON4	0x0a1c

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
static u32 last_exp_type = VORTEX_BL_EXP_NONE;	/* crash type the boot loader read at this boot; 0: none */
static enum vortex_boot_loader_crash last_bl_crash;
static const char * const bl_crash_names[] = { "none", "old_record", "new" };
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
	/* Both stay set until cleared; a later restart must not be taken for a long press. */
	if (vortex_reset_long_press(last_strup) &&
	    (regmap_set_bits(pmic, MT6357_STRUP_CON4, VORTEX_STRUP_CLR_JUST_RST) ||
	     regmap_clear_bits(pmic, MT6357_STRUP_CON4, VORTEX_STRUP_CLR_JUST_RST)))
		pr_err("vortex-reset: cannot clear the long-press flag\n");
	last_state = state;
	verdict = vortex_reset_classify(state, last_note, vortex_reset_long_press(last_strup));
	killed = verdict.killed;
	ready = true;
	write_note(VORTEX_NOTE_RUNNING);
	(void)store_state(false);
	pr_notice("vortex-reset: last restart: %s; charging kill switch: %s (state=0x%02x note=%d strup4=0x%04x preloader=0x%x boot_loader_crash=%s)\n",
		  reason_names[verdict.reason], killed ? "STILL LATCHED" : "clear",
		  last_state, last_note, last_strup, last_preloader, bl_crash_names[last_bl_crash]);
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
	return sysfs_emit(buf, "reason=%s\nstate=0x%02x\nnote=%d\nstrup_con4=0x%04x\npreloader_status=0x%x\nboot_loader_exp_type=%d\n",
			  vortex_v3_reset_reason(), last_state, last_note, last_strup, last_preloader, (int)last_exp_type);
}

static ssize_t boot_loader_crash_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%s\n", bl_crash_names[last_bl_crash]);
}

static struct kobj_attribute reason_attr = __ATTR_RO(reason);
static struct kobj_attribute detail_attr = __ATTR_RO(detail);
static struct kobj_attribute boot_loader_crash_attr = __ATTR_RO(boot_loader_crash);
static struct attribute *reset_attrs[] = { &reason_attr.attr, &detail_attr.attr, &boot_loader_crash_attr.attr, NULL };
static const struct attribute_group reset_group = { .name = "vortex_reset", .attrs = reset_attrs };

/* Nothing is written unless the header is exactly what the boot loader itself insists on before it reads the word. */
static void __init read_ram_console(void)
{
	u32 __iomem *rc = ioremap(RAMCON_PHYS, RAMCON_SIZE);
	u32 off, exp;

	if (!rc)
		return;
	if (readl(&rc[RAMCON_W_SIG]) != RAMCON_SIG || readl(&rc[RAMCON_W_OFF_PL]) != RAMCON_HEADER_SIZE)
		goto out;
	last_preloader = readl(&rc[RAMCON_HEADER_SIZE / 4]);

	off = readl(&rc[RAMCON_W_OFF_LINUX]);
	if (off < RAMCON_HEADER_SIZE || off > RAMCON_SIZE - 12 || (off & 3) ||
	    off != readl(&rc[RAMCON_W_OFF_LLK]) + ALIGN(readl(&rc[RAMCON_W_SZ_LK]), 64))
		goto out;
	exp = readl(&rc[off / 4 + 1]);
	if ((exp ^ RAMCON_EXP_MAGIC) < 16)
		last_exp_type = exp ^ RAMCON_EXP_MAGIC;
	else if (!exp)
		last_exp_type = 0;
	last_bl_crash = vortex_boot_loader_crash(last_exp_type, readl(&rc[RAMCON_W_MARK]) == RAMCON_MARK);
	writel(0, &rc[off / 4]);
	writel(0, &rc[off / 4 + 1]);
	writel(RAMCON_MARK, &rc[RAMCON_W_MARK]);
	if (readl(&rc[off / 4 + 1]) || readl(&rc[RAMCON_W_MARK]) != RAMCON_MARK)
		pr_err("vortex-reset: cannot write the boot loader's console\n");
out:
	iounmap(rc);
}

static int __init vortex_v3_reset_init(void)
{
	if (!of_machine_is_compatible("vortex,v3"))
		return 0;

	read_ram_console();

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
