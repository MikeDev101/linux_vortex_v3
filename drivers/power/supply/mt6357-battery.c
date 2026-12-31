// SPDX-License-Identifier: GPL-2.0-only

#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/iio/consumer.h>
#include <linux/math64.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/mutex.h>
#include <linux/atomic.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <linux/jiffies.h>
#include <linux/pm.h>
#include <linux/interrupt.h>
#include <linux/power/mt6357-charger.h>
#include <linux/mfd/mt6397/rtc.h>
#include <linux/power/vortex-v3-reset.h>
#include <linux/wait.h>
#include "mt6357-charge-policy.h"
#include "mt6357-vendor-linear.h"
#include "vortex-v3-charge-guard.h"
#include "vortex-v3-battery-soc.h"

#define MT6357_CHR_TOP_CON0	0x0a88
#define MT6357_CHR_CON1		0x0b8a
#define MT6357_CHR_TOP_CON3	0x0a8e
#define MT6357_CHR_TOP_CON5	0x0a92
#define MT6357_CHR_CON0		0x0b88
#define MT6357_CHR_CON2		0x0b8c
#define MT6357_CHR_CON6		0x0b94
#define MT6357_CHR_CON8		0x0b98
#define MT6357_CHR_CON9		0x0b9a
#define MT6357_BATON_ANA_CON0	0x0e08
#define MT6357_TOP_RST_MISC	0x014c
#define MT6357_RG_WDTRSTB_EN	BIT(0)
#define MT6357_RG_WDTRSTB_DEB	BIT(5)

#define MT6357_CHRDET		BIT(4)
#define MT6357_CHR_EN		BIT(12)
#define MT6357_CHRWDT_EN	BIT(6)
#define MT6357_CHRWDT_WR	BIT(7)
#define MT6357_CHRWDT_TD	GENMASK(5, 2)
#define MT6357_CHRWDT_32S	(3U << 2)
#define MT6357_CHRWDT_4S	(0U << 2)
#define MT6357_CHRWDT_OUT	BIT(0)
#define MT6357_BATON_UNDET	BIT(1)
#define MT6357_USBDL_SET	BIT(2)
#define MT6357_USBDL_RST	BIT(1)
#define MT6357_BC11_RST		BIT(10)
#define MT6357_BC11_BB_CTRL	BIT(9)

/* Charger configuration fields verified against vendor definitions. */
#define MT6357_CS_VTH		GENMASK(3, 0)
#define MT6357_CS_EN		BIT(4)
#define MT6357_VBAT_OV_EN	BIT(5)
#define MT6357_VBAT_CV_EN	BIT(7)
#define MT6357_VCDT_HV_EN	BIT(11)
#define MT6357_CSDAC_MODE	BIT(7)
#define MT6357_HWCV_EN		BIT(9)
#define MT6357_ULC_DET_EN	BIT(10)
#define MT6357_CSDAC_EN		BIT(11)
#define MT6357_VBAT_CV_VTH	GENMASK(4, 0)
#define MT6357_VBAT_OV_VTH	GENMASK(13, 11)
#define MT6357_VCDT_HV_VTH	GENMASK(10, 6)

/* Step 2 vendor-equivalent charging profile (450mA / 4.40V CV / 4.45V OV / 6.0V VBUS OV). */
#define MT6357_DIAG_CS_SELECTOR	12U
#define MT6357_DIAG_CV_SELECTOR	21U
#define MT6357_DIAG_OV_SELECTOR	4U
#define MT6357_DIAG_HV_SELECTOR	11U

/*
 * USB gadget requested current budget.
 * Zero until explicitly supplied by the USB controller.
 *
 * This is authorization information, not measured input current.
 */
#define MT6357_USB_BUDGET_MASK	0xffffU
#define MT6357_USB_CONFIGURED	BIT(16)

/* JEITA 0-10 C and 45-50 C: 4.2375 V, the step at or below the stock 4.24 V */
#define MT6357_JEITA_CV_SELECTOR	8U

/* A supply that sags under load is tried again after this long, for as long as it is there. */
#define MT6357_SAG_HOLD_SEC	30

/* After USB power arrives (or a boot with it) charging must follow within a second: look again this soon, this long. */
#define MT6357_START_RETRY_MS	50
#define MT6357_START_WINDOW_MS	3000

/* 50 C: the policy stops here by itself; still at it for three passes means that did not help. */
#define MT6357_GUARD_TEMP_0P1C	500

/* Hypothetical diagnostic values, not validated hardware limits. */
#define MT6357_DIAG_RESERVE_UA	400000U
#define MT6357_DIAG_LIMIT_UA	70000U

/*
 * Low 32 bits: USB budget and configured flag.
 * High 32 bits: generation incremented on every state change.
 *
 * The spinlock serializes publication and protects the lifetime
 * of the optional delayed-work notification target.
 */
static atomic64_t mt6357_usb_state = ATOMIC64_INIT(0);
static DEFINE_SPINLOCK(mt6357_usb_lock);
static struct delayed_work *mt6357_usb_notify;

static u64 mt6357_usb_snapshot(void)
{
	return atomic64_read(&mt6357_usb_state);
}

void mt6357_usb_set_budget(unsigned int ma, bool configured)
{
	unsigned int state = min(ma, MT6357_USB_BUDGET_MASK);
	unsigned long flags;
	u64 old, next;

	if (configured && ma > 100 && ma <= 500)
		state |= MT6357_USB_CONFIGURED;

	spin_lock_irqsave(&mt6357_usb_lock, flags);

	old = mt6357_usb_snapshot();

	if ((u32)old != state) {
		next = ((u64)((u32)(old >> 32) + 1) << 32) |
			state;

		atomic64_set(&mt6357_usb_state, next);

		if (mt6357_usb_notify)
			mod_delayed_work(system_wq,
				mt6357_usb_notify, 0);
	}

	spin_unlock_irqrestore(&mt6357_usb_lock, flags);
}
EXPORT_SYMBOL_GPL(mt6357_usb_set_budget);

/* Set by the first sign of a USB host, cleared when USB power goes away. Only names the source. */
static atomic_t mt6357_usb_host = ATOMIC_INIT(0);

void mt6357_usb_host_seen(void)
{
	atomic_set(&mt6357_usb_host, 1);
}
EXPORT_SYMBOL_GPL(mt6357_usb_host_seen);

/*
 * For a phone that must not charge right after boot: time to switch charging off (charge_auto). Not needed for safety: the
 * charger stays off until this kernel has checked everything, the kill switch outlives a restart, and a kernel that dies
 * stops feeding CHRWDT, which ends the charge after 32 s.
 */
static unsigned int charge_boot_hold_sec;
module_param(charge_boot_hold_sec, uint, 0444);
MODULE_PARM_DESC(charge_boot_hold_sec, "Seconds after boot before automatic charging starts");

static bool watchdog_test;
module_param(watchdog_test, bool, 0400);
MODULE_PARM_DESC(watchdog_test,
	"Test charger watchdog with charging disabled");

/*
 * Supervised charger-watchdog cutoff test.
 *
 * Question it answers: when CHRWDT expires while CHR_EN=1 and current is
 * flowing, does the PMIC stop the charge by itself? Every software path that
 * would clear CHR_EN is held off for the test window, so a fall in the
 * charger-path current (ISENSE - BATADC across the 56 mOhm sense resistor),
 * confirmed by the fuel-gauge battery current, while no software disable has
 * run can only come from the hardware.
 *
 * Bounded: the window is 4 s; the test disables at 7 s if the watchdog has
 * not expired, or 2 s after expiry if the current has not stopped; and it
 * aborts on VBAT > 4.43 V, a temperature outside 0..45 C, a read error,
 * lost authorization or any software disable. VBAT_OV, VCDT_HV and the CV
 * loop stay armed throughout. It always ends with charging disabled and the
 * supervised authorization revoked.
 */
enum mt6357_wdt_cut_result {
	MT6357_WDT_CUT_NONE,
	MT6357_WDT_CUT_RUNNING,
	MT6357_WDT_CUT_PASS,
	MT6357_WDT_CUT_FAIL_NO_EXPIRY,
	MT6357_WDT_CUT_FAIL_CURRENT,
	MT6357_WDT_CUT_INCONCLUSIVE,
	MT6357_WDT_CUT_ABORTED,
};

static const char * const mt6357_wdt_cut_names[] = {
	[MT6357_WDT_CUT_NONE] = "none",
	[MT6357_WDT_CUT_RUNNING] = "running",
	[MT6357_WDT_CUT_PASS] = "pass",
	[MT6357_WDT_CUT_FAIL_NO_EXPIRY] = "fail_no_expiry",
	[MT6357_WDT_CUT_FAIL_CURRENT] = "fail_current_after_expiry",
	[MT6357_WDT_CUT_INCONCLUSIVE] = "inconclusive",
	[MT6357_WDT_CUT_ABORTED] = "aborted",
};

#define MT6357_WDT_CUT_POLL_MS		100
#define MT6357_WDT_CUT_TD_MS		4000
/* An expiry earlier than this is not the programmed 4 s window. */
#define MT6357_WDT_CUT_EARLY_MS		3000
#define MT6357_WDT_CUT_DEADLINE_MS	7000
/*
 * The same test on the real thing ("stall"): the safety loop's work item is blocked and the watchdog keeps its 32 s,
 * counted from the loop's last feed up to about a second before the start.
 */
#define MT6357_WDT_STALL_TD_MS		32000
#define MT6357_WDT_STALL_EARLY_MS	25000
#define MT6357_WDT_STALL_DEADLINE_MS	40000
/* After expiry, the current must fall within this time. */
#define MT6357_WDT_CUT_HOLD_MS		2000
/* Enough charge current that a cut moves the battery current by > 200 mA. */
#define MT6357_WDT_CUT_MIN_START_UA	250000
/*
 * ISENSE - BATADC comes from two separate ADC conversions on rails that move
 * with system load, so single readings swing by +-100 mA or more while
 * charging (321..535 mA seen at a 450 mA setting). The cut is therefore
 * judged on several consecutive readings, and confirmed by the fuel-gauge
 * battery current, which is measured on its own sense resistor.
 */
#define MT6357_WDT_CUT_OFF_UA		60000
#define MT6357_WDT_CUT_CONFIRM_POLLS	3
#define MT6357_WDT_CUT_LOW_POLLS	2
#define MT6357_WDT_CUT_FG_DROP_UA	200000
#define MT6357_WDT_CUT_VBAT_ABORT_MV	4430
#define MT6357_WDT_CUT_TEMP_LO_0P1C	0
#define MT6357_WDT_CUT_TEMP_HI_0P1C	450
#define MT6357_WDT_CUT_MIN_AUTH_SEC	10

struct mt6357_wdt_cut {
	bool active;
	bool stall;
	enum mt6357_wdt_cut_result result;
	const char *reason;
	int error;
	ktime_t start;
	unsigned long disables_at_start;
	unsigned int out_ms;
	unsigned int cut_ms;
	int ichg_before_ua;
	int ichg_last_before_out_ua;
	int ichg_min_after_out_ua;
	int fg_last_before_out_ua;
	int fg_min_after_out_ua;
	unsigned int low_polls;
	int vbat_max_mv;
	int temp_max_0p1c;
	unsigned int polls;
};

struct mt6357_battery {
	struct regmap *regmap;
	struct iio_channel *batadc;
	struct iio_channel *isense;
	struct iio_channel *vcdt;
	struct iio_channel *bat_temp;
	struct mutex fg_lock;
	struct mutex charge_lock;
	struct mutex soc_lock;
	struct vortex_v3_soc_state soc_state;
	bool soc_valid;
	ktime_t soc_time;
	int soc_vbat_uv;
	int soc_current_ua;
	int soc_cic2_ua;
	int soc_temp_0p1c;
	int soc_car_uah;
	u64 soc_nter;
	/* The level kept in the RTC over a restart, see mt6357_soc_save(). */
	ktime_t soc_start;
	int soc_saved;			/* last value written, -1: none yet */
	int soc_found;			/* what the last boot left */
	enum vortex_v3_soc_saved soc_restore;
	bool soc_save_failed;
	struct mt6357_charge_fsm shadow_fsm;
	struct mt6357_vl_ctx vl_ctx;
	struct mt6357_vl_action vl_last_act;
	bool vl_pulse_active;
	time64_t vl_pulse_until_sec;
	int vl_last_ichg_ua;
	int vl_last_ichg_valid;
	int vl_last_isense_raw;
	int vl_last_batadc_raw;
	int vl_last_isense_mv;
	int vl_last_batadc_mv;
	time64_t vl_last_term_reset_sec;
	unsigned int vl_last_term_reset_reason;
	enum mt6357_charge_fsm_state shadow_prev_state;
	time64_t shadow_last_sec;
	time64_t shadow_auth_until_sec;
	time64_t supervised_auth_until_sec;
	bool hw_charge_authorized;
	bool hw_shutdown_fault;
	struct delayed_work charge_work;
	unsigned int blockers;
	bool monitoring;
	unsigned long sample_count;
	unsigned int sampled_usb_budget;
	u32 sampled_usb_generation;
	unsigned long usb_generation_rejects;
	bool sampled_usb_configured;
	bool plain_charger;
	ktime_t power_at;		/* USB power arrived, or this driver started with it */
	int start_ms, current_ms;	/* from there to the charger on, and to its current; -1: not yet */
	struct delayed_work start_work;
	long long plain_since_sec;
	bool source_valid;
	int candidate_selector;
	bool config_diagnostic;
	bool config_valid;
	int config_error;
	unsigned long config_apply_count;
	unsigned long config_mismatch_count;
	int chrdet_irq;
	int vbus_ov_irq;
	int watchdog_irq;
	unsigned long chrdet_irq_count;
	unsigned long vbus_ov_irq_count;
	unsigned long watchdog_irq_count;
	int control_error;
	unsigned int watchdog_phase;
	int watchdog_test_error;
	unsigned long watchdog_deadline;
	/*
	 * Counts mt6357_charger_disable() calls; the cutoff test uses it to
	 * tell a software disable from a hardware one.
	 */
	unsigned long charger_disable_calls;
	struct mt6357_wdt_cut wdt_cut;
	wait_queue_head_t stall_wait;
	/* The charger was left on by the last pass; any disable clears it. */
	bool hw_on;
	bool charge_auto;
	bool control_failed;
	bool watchdog_expired;
	time64_t watchdog_ignore_until_sec;
	time64_t sag_hold_until_sec;
	unsigned long sag_count;
	bool last_online;
	int guard_temp_limit_0p1c;
	struct vortex_guard guard;
	long long stall_since_sec;
	bool stalled;
	enum vortex_guard_trip trip;
	enum vortex_guard_trip late_trip;
	struct mt6357_charge_sample last_sample;
	int last_gauge_ua;
	const char *last_state_name;
	struct delayed_work wdt_cut_work;
	struct power_supply *battery;
	struct power_supply *usb;
};

static const int mt6357_ntc_table[] = {
	195652, 148171, 113347, 87559,
	68237, 53650, 42506, 33892,
	27219, 22021, 17926, 14674,
	12081, 10000, 8315, 6948,
	5834, 4917, 4161, 3535, 3014,
};

/*
 * Convert thermistor voltage in millivolts to
 * battery temperature in tenths of a degree Celsius.
 */
static int mt6357_ntc_temperature(int mv, int *temp)
{
	int resistance;
	int i;

	if (mv <= 0 || mv >= 1800)
		return -ERANGE;

	resistance = div_s64(16900LL * mv, 1800 - mv);

	if (resistance > mt6357_ntc_table[0] ||
	    resistance < mt6357_ntc_table[
		    ARRAY_SIZE(mt6357_ntc_table) - 1])
		return -ERANGE;

	for (i = 1; i < ARRAY_SIZE(mt6357_ntc_table); i++) {
		int high = mt6357_ntc_table[i - 1];
		int low = mt6357_ntc_table[i];

		if (resistance >= low) {
			*temp = -400 + (i - 1) * 50 +
				(high - resistance) * 50 /
				(high - low);
			return 0;
		}
	}

	return -ERANGE;
}

#define MT6357_FGADC_CON0	0x0d08
#define MT6357_FGADC_CON1	0x0d0a
#define MT6357_FGADC_CON3	0x0d0e
#define MT6357_FGADC_CON4	0x0d10
#define MT6357_FGADC_CAR_CON0	0x0d12
#define MT6357_FGADC_CAR_CON1	0x0d14
#define MT6357_FGADC_CAR_CON2	0x0d16
#define MT6357_FGADC_NTER_CON0	0x0d20
#define MT6357_FGADC_NTER_CON1	0x0d22
#define MT6357_FGADC_NTER_CON2	0x0d24
#define MT6357_FGADC_SON_CON0	0x0d26
#define MT6357_FGADC_SON_CON1	0x0d28
#define MT6357_FGADC_SON_CON2	0x0d2a
#define MT6357_FGADC_SON_CON3	0x0d2c
#define MT6357_FGADC_R_CON0	0x0d88
#define MT6357_FGADC_CUR_CON0	0x0d8a
#define MT6357_FGADC_CUR_CON3	0x0d90
#define MT6357_FGADC_OFFSET_CON0	0x0d92
#define MT6357_FGADC_OFFSET_CON1	0x0d94
#define MT6357_FGADC_GAIN_CON0	0x0d96
#define MT6357_FGADC_TEST_CON0	0x0d98

#define FG_CON0_SON_SLP_EN	BIT(8)
#define FG_COMMAND_MASK		GENMASK(3, 0)
#define FG_COMMAND_READ		BIT(0)
#define FG_COMMAND_CLEAR	BIT(3)
#define FG_DATA_READY		BIT(15)

struct mt6357_fg_snapshot {
	int current_ua;
	int cic2_ua;
	int car_counts;
	int car_uah;
	unsigned int current_raw;
	unsigned int cic2_raw;
	unsigned int r_curr_raw;
	unsigned int car_low;
	unsigned int car_high;
	unsigned int car_ext;
	u64 nter;
};

static int mt6357_fg_decode_current_ua(unsigned int raw)
{
	int counts;

	raw &= 0xffff;
	counts = raw > 32767 ? (int)raw - 65535 : raw;
	return div_s64((s64)counts * 314331, 1000);
}

static int mt6357_read_fg(
	struct mt6357_battery *bat,
	struct mt6357_fg_snapshot *sample,
	bool read_car)
{
	unsigned int status, raw = 0;
	unsigned int cic2_raw = 0, r_curr_raw = 0;
	unsigned int car_low = 0, car_high = 0, car_ext = 0, car;
	unsigned int nter_low = 0, nter_high = 0, nter_ext = 0;
	int ret, cleanup, idle, counts;

	mutex_lock(&bat->fg_lock);

	ret = regmap_read(bat->regmap,
		MT6357_FGADC_CON1, &status);
	if (ret)
		goto out;

	if (status & (FG_COMMAND_MASK | FG_DATA_READY)) {
		ret = -EBUSY;
		goto out;
	}

	ret = regmap_update_bits(bat->regmap,
		MT6357_FGADC_CON1,
		FG_COMMAND_MASK, FG_COMMAND_READ);

	if (!ret)
		ret = regmap_read_poll_timeout(
			bat->regmap, MT6357_FGADC_CON1,
			status, status & FG_DATA_READY,
			100, 20000);

	if (!ret)
		ret = regmap_read(bat->regmap,
			MT6357_FGADC_CUR_CON0, &raw);

	if (!ret && read_car)
		ret = regmap_read(bat->regmap,
			MT6357_FGADC_CUR_CON3, &cic2_raw);

	if (!ret && read_car)
		ret = regmap_read(bat->regmap,
			MT6357_FGADC_R_CON0, &r_curr_raw);

	if (!ret && read_car)
		ret = regmap_read(bat->regmap,
			MT6357_FGADC_CAR_CON0, &car_low);

	if (!ret && read_car)
		ret = regmap_read(bat->regmap,
			MT6357_FGADC_CAR_CON1, &car_high);

	if (!ret && read_car)
		ret = regmap_read(bat->regmap,
			MT6357_FGADC_CAR_CON2, &car_ext);

	if (!ret && read_car)
		ret = regmap_read(bat->regmap,
			MT6357_FGADC_NTER_CON0, &nter_low);

	if (!ret && read_car)
		ret = regmap_read(bat->regmap,
			MT6357_FGADC_NTER_CON1, &nter_high);

	if (!ret && read_car)
		ret = regmap_read(bat->regmap,
			MT6357_FGADC_NTER_CON2, &nter_ext);

	cleanup = regmap_update_bits(bat->regmap,
		MT6357_FGADC_CON1,
		FG_COMMAND_MASK, FG_COMMAND_CLEAR);

	if (!cleanup)
		cleanup = regmap_read_poll_timeout(
			bat->regmap, MT6357_FGADC_CON1,
			status, !(status & FG_DATA_READY),
			100, 20000);

	idle = regmap_update_bits(bat->regmap,
		MT6357_FGADC_CON1,
		FG_COMMAND_MASK, 0);

	if (!ret)
		ret = cleanup;

	if (!ret)
		ret = idle;

	if (ret)
		goto out;

	sample->current_raw = raw & 0xffff;
	sample->current_ua = mt6357_fg_decode_current_ua(raw);

	if (read_car) {
		car_low &= 0xffff;
		car_high &= 0xffff;
		car_ext &= 0x7;

		car = (car_low >> 11) |
			((car_high & 0x7fff) << 5);

		/* Preserve the vendor counter encoding. */
		if (!car || car == 0xfffff)
			counts = 0;
		else if (car_high & BIT(15))
			counts = (int)car - 0xfffff;
		else
			counts = car;

		sample->cic2_raw = cic2_raw & 0xffff;
		sample->cic2_ua = mt6357_fg_decode_current_ua(cic2_raw);
		sample->r_curr_raw = r_curr_raw & 0xffff;
		sample->car_low = car_low;
		sample->car_high = car_high;
		sample->car_ext = car_ext;
		sample->car_counts = counts;
		sample->nter = ((u64)(nter_ext & 0x1) << 32) |
			((u64)(nter_high & 0xffff) << 16) |
			(u64)(nter_low & 0xffff);

		/*
		 * Nominal 11.176 uAh/count.
		 * Preserve precision beyond the vendor's 0.1 mAh
		 * output quantization.
		 */
		sample->car_uah =
			div_s64((s64)counts * 11176, 1000);
	}

out:
	mutex_unlock(&bat->fg_lock);
	return ret;
}

static int mt6357_read_current(
	struct mt6357_battery *bat, int *ua)
{
	struct mt6357_fg_snapshot sample;
	int ret;

	ret = mt6357_read_fg(bat, &sample, false);
	if (!ret)
		*ua = sample.current_ua;

	return ret;
}

/*
 * Board-specific thermistor compensation.
 * Positive current indicates charging.
 */
static int mt6357_read_temperature(
	struct mt6357_battery *bat,
	int *uncompensated,
	int *compensated)
{
	int raw, ua, uv, correction, ret;

	ret = iio_read_channel_raw(bat->bat_temp, &raw);
	if (ret < 0)
		return ret;

	if (raw <= 0 || raw >= 4096)
		return -ERANGE;

	uv = div_s64((s64)raw * 1800000, 4096);

	ret = mt6357_ntc_temperature(
		uv / 1000, uncompensated);
	if (ret)
		return ret;

	ret = mt6357_read_current(bat, &ua);
	if (ret)
		return ret;

	correction = div_s64((s64)ua * 17500, 1000000);

	return mt6357_ntc_temperature(
		(uv - correction) / 1000, compensated);
}

static int mt6357_charger_apply_hw_state(struct mt6357_battery *bat,
					 const struct mt6357_vl_action *act,
					 time64_t now_sec);

static int mt6357_charger_disable(struct mt6357_battery *bat);

static const char * const mt6357_trip_names[VORTEX_TRIP_COUNT] = {
	[VORTEX_TRIP_NONE] = "none",
	[VORTEX_TRIP_USER] = "requested",
	[VORTEX_TRIP_TEMPERATURE] = "temperature",
	[VORTEX_TRIP_OVERVOLTAGE] = "overvoltage",
	[VORTEX_TRIP_OVERCURRENT] = "overcurrent",
	[VORTEX_TRIP_CURRENT_WHEN_OFF] = "current_when_off",
	[VORTEX_TRIP_CHARGE_TIME] = "charge_time",
	[VORTEX_TRIP_NO_TERMINATION] = "no_termination",
	[VORTEX_TRIP_SENSORS] = "sensors_failing",
	[VORTEX_TRIP_STUCK_READINGS] = "stuck_readings",
	[VORTEX_TRIP_CONTROL] = "charger_not_obeying",
	[VORTEX_TRIP_WATCHDOG] = "charger_watchdog_expired",
};

/*
 * Switch charging off until the next orderly restart. Caller holds charge_lock. The charger goes off first; with the
 * switch latched nothing feeds CHRWDT any more either, so the hardware ends the charge even if that write failed.
 */
static void mt6357_kill_charging(struct mt6357_battery *bat, enum vortex_guard_trip trip)
{
	const struct mt6357_charge_sample *s = &bat->last_sample;
	bool again = vortex_v3_charge_killed();
	int off, stored;

	bat->supervised_auth_until_sec = 0;
	bat->hw_charge_authorized = false;
	bat->vl_pulse_active = false;
	off = mt6357_charger_disable(bat);

	if (again) {
		if (trip == VORTEX_TRIP_USER || bat->late_trip == trip)
			return;
		bat->late_trip = trip;
		stored = 0;
	} else {
		bat->trip = trip;
		stored = vortex_v3_charge_kill();
	}
	pr_crit("mt6357-battery: CHARGING %s: %s (vbat_uv=%d gauge_ua=%d path_ua=%d temp_0p1c=%d vbus_uv=%d charger_off=%d stored=%d)\n",
		again ? "STILL ABNORMAL AFTER THE KILL SWITCH" : "STOPPED UNTIL THE NEXT ORDERLY RESTART",
		mt6357_trip_names[trip], s->vbat_uv, bat->last_gauge_ua, bat->vl_last_ichg_ua,
		s->compensated_temp, s->vbus_uv, off, stored);

	/* From here the guard looks for trouble that goes on with the charger off, on fresh evidence. */
	vortex_guard_init(&bat->guard);
	bat->guard.since_on_sec = 0;
}

/* The checks every pass must survive before the charger may be fed or switched on. Caller holds charge_lock. */
static void mt6357_guard_run(struct mt6357_battery *bat, const struct mt6357_charge_sample *s, int gauge_ua,
			     int path_ua, int path_valid, int signature, unsigned int dt_sec)
{
	const struct vortex_guard_config cfg = {
		.temp_limit_0p1c = bat->guard_temp_limit_0p1c,
		.temp_window_sec = 600,
		.vbat_limit_uv = 4450000,
		.gauge_limit_ua = 520000,
		.path_limit_ua = 600000,
		.off_current_ua = 60000,
		.max_charge_sec = 43200 + 300,	/* the policy's own timer comes first */
		.full_current_ua = 150000,
	};
	unsigned int con1 = 0;
	bool con1_ok = !regmap_read(bat->regmap, MT6357_CHR_CON1, &con1);
	bool supply_ok = s->valid && s->online && !s->hardware_fault && s->vbus_uv >= 4600000;
	struct vortex_guard_input in = {
		.valid = s->valid && con1_ok,
		.wanted = bat->last_online && (bat->charge_auto || bat->hw_charge_authorized),
		.online = s->online,
		.commanded_on = bat->hw_on,
		.chr_en = !!(con1 & MT6357_CHR_EN),
		.vbat_uv = s->vbat_uv,
		.gauge_ua = gauge_ua,
		.path_ua = path_ua,
		.path_valid = path_valid,
		.temp_0p1c = max(s->raw_temp, s->compensated_temp),
		.control_failed = bat->control_failed ||
			(supply_ok && con1_ok && bat->hw_on && !(con1 & MT6357_CHR_EN)),
		.disable_failed = bat->hw_shutdown_fault,
		.watchdog_expired = bat->watchdog_expired || (bat->hw_on && s->watchdog_fault),
		.battery_full = bat->vl_ctx.batfull_latched,
		.topoff_timeout = bat->vl_ctx.batfull_reason == MT6357_VL_FULL_TOPOFF_TIMEOUT,
		.policy_timeout = bat->vl_ctx.safety_timeout_latched,
		.raw_signature = signature,
	};
	enum vortex_guard_trip trip;

	bat->watchdog_expired = false;
	bat->control_failed = false;
	if (s->valid)
		bat->last_online = s->online;

	trip = vortex_guard_step(&bat->guard, &cfg, &in, dt_sec);
	if (trip != VORTEX_TRIP_NONE)
		mt6357_kill_charging(bat, trip);
}

/*
 * May this pass charge? Either automatically or by the bench authorization, and never with the kill switch latched.
 * A lost or sagging supply only pauses: it is tried again by itself, forever. Caller holds charge_lock.
 */
static void mt6357_authorize(struct mt6357_battery *bat, const struct mt6357_charge_sample *s, time64_t now_sec)
{
	bool supervised;

	if (s->valid && s->online && s->vbus_uv < 4600000 && bat->hw_on) {
		bat->sag_hold_until_sec = now_sec + MT6357_SAG_HOLD_SEC;
		bat->sag_count++;
	} else if (s->valid && !s->online) {
		bat->sag_hold_until_sec = 0;
	}

	/* The bench authorization needs a fresh one after every physical disconnect. */
	supervised = s->online && now_sec < bat->supervised_auth_until_sec;
	if (!supervised)
		bat->supervised_auth_until_sec = 0;

	/* config_valid: the limits were written and read back since the last connection, with the charger off. */
	bat->hw_charge_authorized = !vortex_v3_charge_killed() && !bat->hw_shutdown_fault &&
		(supervised ||
		 (bat->charge_auto && s->valid && s->online && bat->config_valid &&
		  now_sec >= charge_boot_hold_sec && now_sec >= bat->sag_hold_until_sec));
	if (!bat->hw_charge_authorized)
		bat->vl_pulse_active = false;
}

static const char *mt6357_state_name(struct mt6357_battery *bat, time64_t now_sec)
{
	const struct mt6357_charge_sample *s = &bat->last_sample;

	if (vortex_v3_charge_killed())
		return "killed";
	if (!s->valid)
		return "sensor_error";
	if (!s->online)
		return "no_usb";
	if (!bat->charge_auto && !bat->supervised_auth_until_sec)
		return "off";
	if (!bat->supervised_auth_until_sec && now_sec < charge_boot_hold_sec)
		return "boot_wait";
	if (now_sec < bat->sag_hold_until_sec || s->vbus_uv < 4600000)
		return "weak_supply";
	switch (bat->vl_ctx.state) {
	case MT6357_VL_CC:
		return bat->stalled ? "stalled" : "charging";
	case MT6357_VL_TOPOFF:
		return "topping_off";
	case MT6357_VL_BATFULL:
		return "full";
	case MT6357_VL_ERROR:
		if (bat->vl_ctx.jeita_zone == MT6357_JEITA_BELOW_T0)
			return "too_cold";
		if (bat->vl_ctx.jeita_zone == MT6357_JEITA_ABOVE_T4)
			return "too_hot";
		return "fault_pause";
	default:
		return "usb_not_ready";
	}
}

/* One kernel message per change; the console is kept in ramoops, so this outlives a forced restart. */
static void mt6357_log_state(struct mt6357_battery *bat, time64_t now_sec)
{
	const struct mt6357_charge_sample *s = &bat->last_sample;
	const char *name = mt6357_state_name(bat, now_sec);

	if (name == bat->last_state_name)
		return;
	pr_notice("mt6357-battery: charge state %s -> %s (vbat_uv=%d gauge_ua=%d temp_0p1c=%d vbus_uv=%d full_reason=%u charge_sec=%u)\n",
		  bat->last_state_name ?: "start", name, s->vbat_uv, bat->last_gauge_ua, s->compensated_temp,
		  s->vbus_uv, bat->vl_ctx.batfull_reason, bat->vl_ctx.total_charge_sec);
	bat->last_state_name = name;
}

/* Start from the level of the last boot where the voltage allows it. Once, after the first estimate; holds soc_lock. */
static void mt6357_soc_restore(struct mt6357_battery *bat, int vbat_uv)
{
	static const char * const verdicts[] = { "none", "voltage disagrees", "used" };
	int first = bat->soc_state.soc_0p1pct;
	u8 percent = 0;
	int ret = mt6397_rtc_vortex_soc_read(&percent);

	bat->soc_start = ktime_get_boottime();
	bat->soc_saved = -1;
	bat->soc_found = ret ? ret : percent;
	if (!ret)
		bat->soc_restore = vortex_v3_soc_restore(&bat->soc_state, vbat_uv, percent);
	pr_notice("mt6357-battery: saved level %d%% (read %d): %s; voltage says %d.%d%%, starting from %d%%\n",
		  percent, ret, verdicts[bat->soc_restore], first / 10, first % 10, bat->soc_state.soc_0p1pct / 10);
}

/* Keep the level where the next boot finds it: on every change. */
static void mt6357_soc_save(struct mt6357_battery *bat)
{
	int percent, ret;

	mutex_lock(&bat->soc_lock);
	if (!bat->soc_state.initialized) {
		mutex_unlock(&bat->soc_lock);
		return;
	}
	percent = vortex_v3_soc_to_save(&bat->soc_state, ktime_ms_delta(ktime_get_boottime(), bat->soc_start));
	mutex_unlock(&bat->soc_lock);

	/* An unsettled level (0) leaves the old value alone: it may still be the better one. */
	if (!percent || percent == bat->soc_saved)
		return;
	ret = mt6397_rtc_vortex_soc_write(percent);
	if (!ret) {
		bat->soc_saved = percent;
	} else if (!bat->soc_save_failed) {
		pr_warn("mt6357-battery: cannot save the battery level: %d\n", ret);
	}
	bat->soc_save_failed = !!ret;
}

static unsigned int mt6357_evaluate_hardware(
	struct mt6357_battery *bat)
{
	struct mt6357_charge_sample s = {};
	struct mt6357_fg_snapshot fg = {};
	unsigned int chr, baton, comparator, usb_state;
	u64 usb_before, usb_after;
	int raw, ret;
	bool fg_ok = false;

	usb_before = mt6357_usb_snapshot();

	ret = regmap_read(bat->regmap,
		MT6357_CHR_TOP_CON0, &chr);
	if (ret)
		goto done;

	ret = regmap_read(bat->regmap,
		MT6357_BATON_ANA_CON0, &baton);
	if (ret)
		goto done;

	ret = regmap_read(bat->regmap,
		MT6357_CHR_CON2, &comparator);
	if (ret)
		goto done;

	/* Presence detection must be enabled. */
	s.present = !!(baton & BIT(0)) &&
		!(baton & MT6357_BATON_UNDET);

	s.online = !!(chr & MT6357_CHRDET);
	s.watchdog_fault = !!(chr & BIT(0));

	/* Battery overvoltage or charger overvoltage. */
	s.hardware_fault = !!(chr & BIT(2)) ||
		!!(comparator & BIT(4));

	ret = iio_read_channel_raw(bat->batadc, &raw);
	if (ret < 0 || raw < 0 || raw >= 32768)
		goto done;

	s.vbat_uv = div_s64(
		(s64)raw * 5400000, 32768);

	ret = iio_read_channel_raw(bat->vcdt, &raw);
	if (ret < 0 || raw < 0 || raw >= 4096)
		goto done;

	s.vbus_uv = div_s64(
		(s64)raw * 1800000 * 369,
		4096 * 39);

	ret = mt6357_read_fg(bat, &fg, true);
	if (ret)
		goto done;
	s.current_ua = fg.current_ua;
	fg_ok = true;

	ret = mt6357_read_temperature(bat,
		&s.raw_temp, &s.compensated_temp);
	if (ret)
		goto done;

	s.valid = 1;

done:
	/*
	 * Update diagnostic SOC estimator independently of charging
	 * authorization, using CIC2 for load compensation and CAR/NTER
	 * for coulomb tracking.
	 */
	mutex_lock(&bat->soc_lock);
	if (s.valid && s.present && fg_ok) {
		ktime_t now = ktime_get_boottime();
		bool first = !bat->soc_state.initialized;

		vortex_v3_soc_update(&bat->soc_state,
			s.vbat_uv, fg.cic2_ua,
			s.compensated_temp / 10, 3400000,
			fg.car_uah, fg.nter,
			clamp_t(s64, ktime_ms_delta(now, bat->soc_time),
				0, 86400 * MSEC_PER_SEC));
		if (first)
			mt6357_soc_restore(bat, s.vbat_uv);
		bat->soc_time = now;
		bat->soc_valid = true;
		bat->soc_vbat_uv = s.vbat_uv;
		bat->soc_current_ua = fg.current_ua;
		bat->soc_cic2_ua = fg.cic2_ua;
		bat->soc_temp_0p1c = s.compensated_temp;
		bat->soc_car_uah = fg.car_uah;
		bat->soc_nter = fg.nter;
	} else {
		if (bat->soc_valid)
			bat->soc_state.discontinuity_count++;
		bat->soc_valid = false;
	}
	mutex_unlock(&bat->soc_lock);
	/*
	 * Capture one coherent USB budget/configuration snapshot.
	 * Independent PMIC VBUS checks remain mandatory.
	 */
	usb_after = mt6357_usb_snapshot();
	usb_state = (u32)usb_before;

	bat->sampled_usb_generation = (u32)(usb_before >> 32);

	bat->sampled_usb_budget =
		usb_state & MT6357_USB_BUDGET_MASK;
	bat->sampled_usb_configured =
		!!(usb_state & MT6357_USB_CONFIGURED);

	/* Without a good reading keep what is known; charging is off anyway. */
	if (s.valid) {
		if (!s.online)
			atomic_set(&mt6357_usb_host, 0);
		bat->plain_charger = mt6357_plain_charger(&bat->plain_since_sec, s.online,
			bat->sampled_usb_configured, ktime_get_boottime_seconds());
	}
	if (mt6357_no_host(s.valid && s.online, bat->sampled_usb_configured)) {
		bat->sampled_usb_budget = MT6357_PLAIN_CHARGER_MA;
		bat->sampled_usb_configured = true;
	}

	s.source_valid = mt6357_usb_source_eligible(
		&s, bat->sampled_usb_budget,
		bat->sampled_usb_configured);

	/*
	 * Measurements spanning a USB state transition cannot
	 * qualify the new USB session.
	 */
	if (usb_before != usb_after) {
		s.source_valid = 0;
		bat->usb_generation_rejects++;
	}

	bat->source_valid = s.source_valid;
	bat->candidate_selector = -1;

	/*
	 * Update diagnostic shadow FSM using elapsed boottime seconds.
	 * Never enables physical charging or overrides hardware authorization.
	 */
	{
		static const struct mt6357_charge_fsm_cfg shadow_cfg = {
			.topoff_uv = 4100000,
			.recharge_offset_uv = 150000,
			.full_charge_ua = 120000,
			.term_duration_sec = 10,
			.max_charge_sec = 86400,
		};
		time64_t now_sec = ktime_get_boottime_seconds();
		unsigned int dt_sec = 0;
		struct mt6357_charge_sample shadow_s = s;
		int ichg_ua = 0, ichg_valid = 0;
		int v_isense_mv = 0, v_bat_mv = 0;
		int isense_raw = 0, batadc_raw = 0;

		if (bat->shadow_last_sec > 0 && now_sec > bat->shadow_last_sec)
			dt_sec = (unsigned int)min_t(time64_t,
				now_sec - bat->shadow_last_sec, 3600);

		if (!IS_ERR_OR_NULL(bat->isense)) {
			(void)iio_read_channel_raw(bat->isense, &isense_raw);
			(void)iio_read_channel_raw(bat->batadc, &batadc_raw);
			if (iio_read_channel_processed(bat->isense, &v_isense_mv) >= 0 &&
			    iio_read_channel_processed(bat->batadc, &v_bat_mv) >= 0) {
				/* Vendor pmic_get_charging_current(): (ISENSE - BATADC) / 56 mOhm */
				ichg_ua = (v_isense_mv - v_bat_mv) * 1000000 / 56;
				ichg_valid = 1;
			}
		}

		if (s.valid) {
			bat->last_sample = s;
			bat->last_gauge_ua = fg.cic2_ua;
		}
		bat->last_sample.valid = s.valid;
		mt6357_guard_run(bat, &s, fg.cic2_ua, ichg_ua, ichg_valid,
				 isense_raw ^ (batadc_raw << 8) ^ (fg.cic2_ua << 4), dt_sec);

		mt6357_authorize(bat, &s, now_sec);

		if (bat->shadow_auth_until_sec > 0 && now_sec < bat->shadow_auth_until_sec) {
			shadow_s.profile_valid = 1;
			shadow_s.enabled = 1;
		} else {
			bat->shadow_auth_until_sec = 0;
		}

		bat->shadow_last_sec = now_sec;
		bat->shadow_prev_state = bat->shadow_fsm.state;
		mt6357_charge_fsm_step(&bat->shadow_fsm, &shadow_cfg, &shadow_s, dt_sec);
		{
			static const struct mt6357_vl_config vl_cfg = {
				.battery_cv_uv = 4400000,
				.topoff_uv = 4350000,
				.recharge_uv = 4150000,
				.min_vbus_uv = 4600000,
				.max_vbus_uv = 6500000,
				.max_ichg_ua = 450000,
				.term_current_ua = 120000,
				.topoff_timeout_sec = 10800,
				.max_charge_sec = 43200,
				.t0_0p1c = 0,
				.t1_0p1c = 0,
				.t2_0p1c = 100,
				.t2_hyst_0p1c = 160,
				.t3_0p1c = 450,
				.t3_hyst_0p1c = 390,
				.t4_0p1c = 500,
				.t4_hyst_0p1c = 470,
				.cv_t1_t2_uv = 4240000,
				.cv_t2_t3_uv = 4400000,
				.cv_t3_t4_uv = 4240000,
			};
			unsigned int prev_reset_reason = bat->vl_ctx.last_term_reset_reason;
			unsigned int prev_full_cnt = bat->vl_ctx.full_check_count;
			bat->vl_last_ichg_ua = ichg_ua;
			bat->vl_last_ichg_valid = ichg_valid;
			bat->vl_last_isense_raw = isense_raw;
			bat->vl_last_batadc_raw = batadc_raw;
			bat->vl_last_isense_mv = v_isense_mv;
			bat->vl_last_batadc_mv = v_bat_mv;
			struct mt6357_vl_input vl_in = {
				.valid = shadow_s.valid,
				.present = shadow_s.present,
				.online = shadow_s.online,
				.authorized = bat->hw_charge_authorized ? 1 : shadow_s.enabled,
				.source_valid = shadow_s.source_valid,
				.hw_fault = shadow_s.hardware_fault || bat->hw_shutdown_fault,
				.wdt_fault = shadow_s.watchdog_fault,
				.vbus_uv = shadow_s.vbus_uv,
				.vbat_unloaded_uv = shadow_s.vbat_uv,
				.ichg_ua = ichg_ua,
				.temp_0p1c = shadow_s.raw_temp,
				.usb_budget_ua = (int)bat->sampled_usb_budget * 1000,
				.unloaded_pulse_active = bat->vl_pulse_active,
				.ichg_valid = ichg_valid,
			};
			unsigned int prev_term_acc = bat->vl_ctx.term_sample_accum_sec;
			mt6357_vl_step(&bat->vl_ctx, &vl_cfg, &vl_in, dt_sec,
				       &bat->vl_last_act);
			if ((bat->vl_ctx.full_check_count == 0 && prev_full_cnt > 0) ||
			    bat->vl_ctx.last_term_reset_reason != prev_reset_reason) {
				bat->vl_last_term_reset_sec = now_sec;
				bat->vl_last_term_reset_reason = bat->vl_ctx.last_term_reset_reason;
			}
			if (bat->hw_charge_authorized &&
			    (bat->vl_ctx.state == MT6357_VL_TOPOFF ||
			     bat->vl_ctx.state == MT6357_VL_BATFULL) &&
			    prev_term_acc + dt_sec >= 10 &&
			    bat->vl_ctx.term_sample_accum_sec == 0) {
				pr_info("mt6357-battery: vl_term: st=%d ichg=%d valid=%d cnt=%u rsn=%u vbat=%d\n",
					bat->vl_ctx.state, ichg_ua, ichg_valid,
					bat->vl_ctx.full_check_count,
					bat->vl_ctx.last_term_reset_reason,
					shadow_s.vbat_uv);
			}
			/* Near the voltage limit the current may fade out without a fault. */
			bat->stalled = vortex_charge_stalled(&bat->stall_since_sec,
				bat->hw_charge_authorized && bat->vl_ctx.state == MT6357_VL_CC &&
				s.vbat_uv < bat->vl_last_act.target_cv_uv - 100000,
				ichg_valid, ichg_ua, now_sec);
			(void)mt6357_charger_apply_hw_state(bat, &bat->vl_last_act,
							    now_sec);
			mt6357_log_state(bat, now_sec);
		}
	}

	/*
	 * Calculate a hypothetical budget-limited current.
	 * This is not permission to program or enable the charger.
	 */
	if (s.source_valid)
		bat->candidate_selector =
			mt6357_select_budgeted_ichg(
				bat->sampled_usb_budget,
				MT6357_DIAG_RESERVE_UA,
				MT6357_DIAG_LIMIT_UA);

	/* Charging and battery profile authorization remain disabled. */
	s.enabled = 0;
	s.profile_valid = 0;

	return mt6357_charge_evaluate(&s);
}

/*
 * Periodic safety evaluation independent of sysfs readers.
 * Charging authorization remains disabled at this stage.
 */
static int mt6357_regmap_update_cb(void *ctx, unsigned int reg,
				   unsigned int mask, unsigned int val)
{
	return regmap_update_bits((struct regmap *)ctx, reg, mask, val);
}

static int mt6357_regmap_read_cb(void *ctx, unsigned int reg, unsigned int *val)
{
	return regmap_read((struct regmap *)ctx, reg, val);
}

static const struct mt6357_chr_reg_ops mt6357_kernel_reg_ops = {
	.update_bits = mt6357_regmap_update_cb,
	.read = mt6357_regmap_read_cb,
};

/*
 * Disable charging and verify the hardware state before
 * disabling the charger watchdog, using the shared host-tested sequencer.
 *
 * Caller must hold charge_lock.
 */
static int mt6357_charger_disable(struct mt6357_battery *bat)
{
	int ret;

	bat->charger_disable_calls++;
	bat->hw_on = false;
	ret = mt6357_chr_hw_disable_seq(&mt6357_kernel_reg_ops, bat->regmap);

	if (ret)
		bat->hw_shutdown_fault = true;
	return ret;
}

/*
 * As stock: keep the charger out of its USB download mode and its own USB type detection off. Both settings were found
 * missing after USB power had been lost, and the charger then twice stopped passing current with everything switched on.
 * Setting them again brought the current back.
 */
static int mt6357_charger_leave_download_mode(struct mt6357_battery *bat)
{
	unsigned int con6, con8;
	int ret;

	ret = regmap_update_bits(bat->regmap, MT6357_CHR_CON6, MT6357_USBDL_SET | MT6357_USBDL_RST, MT6357_USBDL_RST);
	if (!ret)
		ret = regmap_update_bits(bat->regmap, MT6357_CHR_CON8, MT6357_BC11_RST | MT6357_BC11_BB_CTRL,
					 MT6357_BC11_RST | MT6357_BC11_BB_CTRL);
	if (!ret)
		ret = regmap_read(bat->regmap, MT6357_CHR_CON6, &con6);
	if (!ret)
		ret = regmap_read(bat->regmap, MT6357_CHR_CON8, &con8);
	if (ret)
		return ret;
	if ((con6 & (MT6357_USBDL_SET | MT6357_USBDL_RST)) != MT6357_USBDL_RST ||
	    (con8 & (MT6357_BC11_RST | MT6357_BC11_BB_CTRL)) != (MT6357_BC11_RST | MT6357_BC11_BB_CTRL))
		return -EIO;
	return 0;
}

/*
 * Program this pass's voltage and current (temperature zone, USB budget), never above the verified 4.40 V / 450 mA,
 * and check that the overvoltage protections are still set. Caller holds charge_lock.
 */
static int mt6357_charger_set_limits(struct mt6357_battery *bat, const struct mt6357_vl_action *act)
{
	unsigned int cv = act->target_cv_uv >= 4400000 ? MT6357_DIAG_CV_SELECTOR : MT6357_JEITA_CV_SELECTOR;
	int cs = mt6357_select_ichg(act->target_ichg_ua);
	unsigned int con0, con3, con5;
	int ret;

	if (act->target_cv_uv < 4237500 || cs < (int)MT6357_DIAG_CS_SELECTOR)
		return -ERANGE;

	ret = mt6357_charger_leave_download_mode(bat);
	if (!ret)
		ret = regmap_update_bits(bat->regmap, MT6357_CHR_TOP_CON5, MT6357_VBAT_CV_VTH, cv);
	if (!ret)
		ret = regmap_update_bits(bat->regmap, MT6357_CHR_CON0, MT6357_CS_VTH, cs);
	if (!ret)
		ret = regmap_read(bat->regmap, MT6357_CHR_TOP_CON5, &con5);
	if (!ret)
		ret = regmap_read(bat->regmap, MT6357_CHR_CON0, &con0);
	if (!ret)
		ret = regmap_read(bat->regmap, MT6357_CHR_TOP_CON3, &con3);
	if (ret)
		return ret;
	if ((con5 & MT6357_VBAT_CV_VTH) != cv || (con0 & MT6357_CS_VTH) != cs ||
	    (con0 & (MT6357_VBAT_OV_EN | MT6357_VCDT_HV_EN)) != (MT6357_VBAT_OV_EN | MT6357_VCDT_HV_EN) ||
	    (con3 & MT6357_VBAT_OV_VTH) != MT6357_DIAG_OV_SELECTOR << 11)
		return -EIO;
	return 0;
}

/*
 * Single authoritative hardware charging control path driven by
 * mt6357_vl_step() (vendor-derived linear policy) and the shared fail-closed
 * WDT-armed register sequencer. Physical activation remains strictly gated on
 * hw_charge_authorized (default false, unreachable from shadow_auth_until_sec)
 * and !hw_shutdown_fault. Caller must hold charge_lock.
 */
static int mt6357_charger_apply_hw_state(struct mt6357_battery *bat,
					 const struct mt6357_vl_action *act,
					 time64_t now_sec)
{
	int rb_fail = 0;
	int ret;

	/* Emergency shutdown, unauthorized, fault, or policy-off always wins immediately. */
	if (!bat->hw_charge_authorized || bat->hw_shutdown_fault ||
	    !act || !act->enable_hw_charger) {
		bat->vl_pulse_active = false;
		return mt6357_charger_disable(bat);
	}

	/*
	 * The cutoff test owns CHR_CON9 for its window: no kick, no re-arm,
	 * no pulse. Any disable above still wins and ends the test.
	 */
	if (bat->wdt_cut.active)
		return 0;

	/* Nonblocking 1-second unloaded-VBAT pulse (CHR_CC only; never carries into TOPOFF). */
	if (act->state != MT6357_VL_CC) {
		bat->vl_pulse_active = false;
	} else if (bat->vl_pulse_active) {
		if (now_sec < bat->vl_pulse_until_sec)
			return mt6357_charger_disable(bat);
		bat->vl_pulse_active = false;
	} else if (act->request_unloaded_pulse) {
		bat->vl_pulse_active = true;
		bat->vl_pulse_until_sec = now_sec + 1;
		mod_delayed_work(system_wq, &bat->charge_work, HZ);
		return mt6357_charger_disable(bat);
	}

	ret = mt6357_charger_set_limits(bat, act);
	if (ret) {
		/* The next unauthorized pass writes the whole protection set again. */
		bat->config_valid = false;
		bat->control_failed = true;
		(void)mt6357_charger_disable(bat);
		return ret;
	}

	ret = mt6357_chr_hw_arm_and_enable_seq(&mt6357_kernel_reg_ops,
					       bat->regmap, &rb_fail);
	if (rb_fail)
		bat->hw_shutdown_fault = true;
	bat->hw_on = !ret;
	if (ret)
		bat->control_failed = true;
	return ret;
}

/*
 * Configuration of a disabled charger.
 *
 * Do not enable current sensing, CV regulation, CSDAC,
 * charging, or the watchdog here.
 */
struct mt6357_config_field {
	unsigned int reg;
	unsigned int mask;
	unsigned int value;
};

static const struct mt6357_config_field mt6357_diag_config[] = {
	{
		MT6357_CHR_CON0,
		MT6357_CS_VTH |
		MT6357_VBAT_OV_EN |
		MT6357_VCDT_HV_EN,
		MT6357_DIAG_CS_SELECTOR |
		MT6357_VBAT_OV_EN |
		MT6357_VCDT_HV_EN,
	},
	{
		MT6357_CHR_TOP_CON5,
		MT6357_VBAT_CV_VTH,
		MT6357_DIAG_CV_SELECTOR,
	},
	{
		MT6357_CHR_TOP_CON3,
		MT6357_VBAT_OV_VTH | MT6357_VCDT_HV_VTH,
		(MT6357_DIAG_OV_SELECTOR << 11) |
		(MT6357_DIAG_HV_SELECTOR << 6),
	},
	{
		MT6357_CHR_CON9,
		MT6357_CHRWDT_TD | MT6357_CHRWDT_EN,
		MT6357_CHRWDT_32S,
	},
};

/*
 * Caller holds charge_lock.
 * Configuration validity does not imply battery safety or authorization.
 */
static int mt6357_configure_disabled(struct mt6357_battery *bat)
{
	const struct mt6357_config_field *f;
	unsigned int i, val, top, hv;
	bool mismatch = false;
	int ret;

	bat->config_valid = false;

	ret = regmap_read(bat->regmap, MT6357_CHR_TOP_CON0, &top);
	if (ret)
		return ret;

	if (!(top & MT6357_CHRDET))
		return 0;

	ret = regmap_read(bat->regmap, MT6357_CHR_CON1, &val);
	if (ret)
		return ret;

	if (val & MT6357_CHR_EN)
		return -EBUSY;

	/*
	 * Never raise an already lower VBUS protection threshold.
	 * Reject unknown selector encodings.
	 */
	ret = regmap_read(bat->regmap, MT6357_CHR_TOP_CON3, &val);
	if (ret)
		return ret;

	hv = (val & MT6357_VCDT_HV_VTH) >> 6;

	if (hv < MT6357_DIAG_HV_SELECTOR || hv > 20)
		return -ERANGE;

	for (i = 0; i < ARRAY_SIZE(mt6357_diag_config); i++) {
		f = &mt6357_diag_config[i];

		ret = regmap_read(bat->regmap, f->reg, &val);
		if (ret)
			return ret;

		if ((val & f->mask) != f->value)
			mismatch = true;
	}

	if (mismatch) {
		bat->config_mismatch_count++;

		for (i = 0; i < ARRAY_SIZE(mt6357_diag_config); i++) {
			f = &mt6357_diag_config[i];

			ret = regmap_update_bits(bat->regmap,
				f->reg, f->mask, f->value);
			if (ret)
				return ret;
		}
	}

	/* Verify all intended fields after the complete sequence. */
	for (i = 0; i < ARRAY_SIZE(mt6357_diag_config); i++) {
		f = &mt6357_diag_config[i];

		ret = regmap_read(bat->regmap, f->reg, &val);
		if (ret)
			return ret;

		if ((val & f->mask) != f->value)
			return -EIO;
	}

	ret = regmap_read(bat->regmap, MT6357_CHR_CON1, &val);
	if (ret)
		return ret;

	if (val & MT6357_CHR_EN)
		return -EIO;

	ret = regmap_read(bat->regmap, MT6357_CHR_TOP_CON0, &top);
	if (ret)
		return ret;

	if (!(top & MT6357_CHRDET))
		return 0;

	if (mismatch)
		bat->config_apply_count++;

	bat->config_valid = true;

	return 0;
}

/*
 * Issue a watchdog refresh command.
 * Do not assume the command bit retains its written value.
 */
static int __maybe_unused mt6357_watchdog_refresh(
	struct mt6357_battery *bat)
{
	unsigned int val;
	int ret;

	ret = regmap_write_bits(bat->regmap,
		MT6357_CHR_CON9,
		MT6357_CHRWDT_WR,
		MT6357_CHRWDT_WR);
	if (ret)
		return ret;

	ret = regmap_read(bat->regmap,
		MT6357_CHR_TOP_CON0, &val);
	if (ret)
		return ret;

	if (val & MT6357_CHRWDT_OUT) {
		pr_err("mt6357: watchdog output asserted after refresh, TOP_CON0=%#x\n",
			val);
		return -EIO;
	}

	return 0;
}

/*
 * Prepare the charging watchdog while the charger is disabled.
 * This function must not enable battery charging.
 */
static int __maybe_unused mt6357_watchdog_prepare(
	struct mt6357_battery *bat)
{
	unsigned int val;
	int ret;

	ret = regmap_read(bat->regmap,
		MT6357_CHR_CON1, &val);
	if (ret)
		return ret;

	if (val & MT6357_CHR_EN)
		return -EBUSY;

	ret = regmap_update_bits(bat->regmap,
		MT6357_CHR_CON9,
		MT6357_CHRWDT_TD | MT6357_CHRWDT_EN,
		MT6357_CHRWDT_32S | MT6357_CHRWDT_EN);
	if (ret)
		return ret;

	ret = regmap_read(bat->regmap,
		MT6357_CHR_CON9, &val);
	if (ret)
		return ret;

	if ((val & (MT6357_CHRWDT_TD |
		    MT6357_CHRWDT_EN)) !=
	    (MT6357_CHRWDT_32S | MT6357_CHRWDT_EN))
		return -EIO;

	return mt6357_watchdog_refresh(bat);
}

/*
 * Watchdog-only diagnostic. Never enables charging.
 * Caller holds charge_lock.
 */
static int mt6357_watchdog_diagnostic(struct mt6357_battery *bat)
{
	unsigned int val;
	int ret;

	ret = regmap_read(bat->regmap, MT6357_CHR_CON1, &val);
	if (ret)
		goto fail;

	if (val & MT6357_CHR_EN) {
		ret = -EBUSY;
		goto fail;
	}

	switch (bat->watchdog_phase) {
	case 0:
		ret = mt6357_watchdog_prepare(bat);
		if (ret)
			goto fail;

		pr_info("mt6357: watchdog diagnostic started\n");
		bat->watchdog_deadline = jiffies + 40 * HZ;
		bat->watchdog_phase = 1;
		break;

	case 1:
		ret = mt6357_watchdog_refresh(bat);
		if (ret)
			goto fail;

		if (time_after_eq(jiffies, bat->watchdog_deadline)) {
			pr_info("mt6357: watchdog refresh test passed\n");
			bat->watchdog_deadline = jiffies + 45 * HZ;
			bat->watchdog_phase = 2;
		}
		break;

	case 2:
		ret = regmap_read(bat->regmap,
			MT6357_CHR_TOP_CON0, &val);
		if (ret)
			goto fail;

		if (val & MT6357_CHRWDT_OUT) {
			pr_info("mt6357: watchdog expiry observed\n");
			bat->watchdog_phase = 3;
		} else if (time_after_eq(jiffies,
					 bat->watchdog_deadline)) {
			ret = -ETIMEDOUT;
			goto fail;
		}
		break;

	case 3:
		/*
		 * An expired watchdog may require a disable/rearm
		 * cycle rather than another refresh command.
		 * Charging must remain disabled throughout.
		 */
		ret = mt6357_charger_disable(bat);
		if (ret) {
			pr_err("mt6357: watchdog recovery disable failed: %d\n",
				ret);
			goto fail;
		}

		ret = regmap_read(bat->regmap,
			MT6357_CHR_TOP_CON0, &val);
		if (ret)
			goto fail;

		pr_info("mt6357: watchdog disabled, TOP_CON0=%#x\n",
			val);

		if (val & MT6357_CHRWDT_OUT) {
			ret = -EIO;
			goto fail;
		}

		ret = mt6357_watchdog_prepare(bat);
		if (ret) {
			pr_err("mt6357: watchdog rearm failed: %d\n",
				ret);
			goto fail;
		}

		pr_info("mt6357: watchdog rearmed successfully\n");

		pr_info("mt6357: watchdog recovery passed\n");

		ret = mt6357_charger_disable(bat);
		if (ret)
			goto fail;

		bat->watchdog_phase = 4;
		pr_info("mt6357: watchdog diagnostic complete\n");
		break;

	default:
		return mt6357_charger_disable(bat);
	}

	return 0;

fail:
	bat->watchdog_test_error = ret;
	bat->watchdog_phase = 5;
	pr_err("mt6357: watchdog diagnostic failed: %d\n", ret);

	if (mt6357_charger_disable(bat))
		pr_crit("mt6357: diagnostic cleanup failed\n");

	return ret;
}

/* USB power arrived: time the start of the charge from here. Caller holds charge_lock. */
static void mt6357_power_arrived(struct mt6357_battery *bat, ktime_t at)
{
	bat->power_at = at;
	bat->start_ms = -1;
	bat->current_ms = -1;
}

/* How long the first current took after USB power. Reads only: the safety loop keeps its own pace. */
static void mt6357_start_worker(struct work_struct *work)
{
	struct mt6357_battery *bat = container_of(to_delayed_work(work), struct mt6357_battery, start_work);
	int isense_mv, bat_mv, path_ua = 0, ms;

	mutex_lock(&bat->charge_lock);
	ms = ktime_ms_delta(ktime_get_boottime(), bat->power_at);
	if (!bat->monitoring || !bat->hw_on || bat->current_ms >= 0 || !bat->isense)
		goto out;
	if (iio_read_channel_processed(bat->isense, &isense_mv) >= 0 &&
	    iio_read_channel_processed(bat->batadc, &bat_mv) >= 0)
		path_ua = (isense_mv - bat_mv) * 1000000 / 56;
	if (path_ua >= 100000) {
		bat->current_ms = ms;
		pr_notice("mt6357-battery: charger on %d ms and %d mA through it %d ms after USB power or boot\n",
			  bat->start_ms, path_ua / 1000, ms);
	} else if (ms < bat->start_ms + MT6357_START_WINDOW_MS) {
		schedule_delayed_work(&bat->start_work, msecs_to_jiffies(10));
	}
out:
	mutex_unlock(&bat->charge_lock);
}

/* When the safety loop looks again. Caller holds charge_lock. @had_config: config_valid before this pass. */
static unsigned long mt6357_next_pass(struct mt6357_battery *bat, bool had_config)
{
	const struct mt6357_charge_sample *s = &bat->last_sample;
	bool wanted = s->valid && s->online && bat->charge_auto && !bat->hw_on && !vortex_v3_charge_killed();

	/* The USB state changed during this pass, or the limits have just been verified, which was all that was missing. */
	if (bat->sampled_usb_generation != (u32)(mt6357_usb_snapshot() >> 32) ||
	    (wanted && !had_config && bat->config_valid))
		return 0;
	/* Just plugged in and the supply not up to its voltage yet. */
	if (wanted && !bat->source_valid && bat->start_ms < 0 &&
	    ktime_ms_delta(ktime_get_boottime(), bat->power_at) < MT6357_START_WINDOW_MS)
		return msecs_to_jiffies(MT6357_START_RETRY_MS);
	return msecs_to_jiffies(1000);
}

static void mt6357_charge_worker(struct work_struct *work)
{
	struct mt6357_battery *bat = container_of(
		to_delayed_work(work),
		struct mt6357_battery, charge_work);

	/* Stall test: hang here like a stuck safety loop would. Only the hardware can end the charge now. */
	if (READ_ONCE(bat->wdt_cut.active) && READ_ONCE(bat->wdt_cut.stall))
		wait_event_timeout(bat->stall_wait, !READ_ONCE(bat->wdt_cut.active), 60 * HZ);

	mutex_lock(&bat->charge_lock);

	if (bat->monitoring && bat->wdt_cut.active) {
		/*
		 * The cutoff test is running its own 100 ms safety loop. A
		 * policy pass now would see the expiry flag and disable in
		 * software, hiding what the hardware does.
		 */
		schedule_delayed_work(&bat->charge_work,
				      msecs_to_jiffies(1000));
		mutex_unlock(&bat->charge_lock);
		return;
	}

	if (bat->monitoring) {
		bool had_config = bat->config_valid;

		bat->blockers = mt6357_evaluate_hardware(bat);
		if (bat->hw_on && bat->start_ms < 0) {
			bat->start_ms = ktime_ms_delta(ktime_get_boottime(), bat->power_at);
			schedule_delayed_work(&bat->start_work, msecs_to_jiffies(10));
		}
		bat->sample_count++;
		mt6357_soc_save(bat);

		/*
		 * Charging is not authorized yet. Enforce the
		 * disabled state if the bootloader left it active.
		 */
		if (watchdog_test && bat->watchdog_phase < 4) {
			bat->control_error =
				mt6357_watchdog_diagnostic(bat);
			bat->config_error = 0;
			bat->config_valid = false;
		} else if (!bat->hw_charge_authorized) {
			bat->control_error =
				mt6357_charger_disable(bat);
			bat->config_error = 0;
			if (bat->config_diagnostic && !bat->control_error)
				bat->config_error =
					mt6357_configure_disabled(bat);
			else
				bat->config_valid = false;
		} else {
			/*
			 * Supervised hardware charging is authorized:
			 * mt6357_charger_apply_hw_state() inside
			 * mt6357_evaluate_hardware() is the sole authoritative
			 * hardware writer. Do not overwrite its state here.
			 */
			bat->control_error = 0;
			bat->config_error = 0;
		}

		if (bat->control_error || bat->config_error) {
			bat->config_valid = false;
			bat->blockers |= MT6357_BLOCK_HW_FAULT;

			/* Retry shutdown if configuration verification fails. */
			if (bat->config_error && !bat->control_error)
				bat->control_error =
					mt6357_charger_disable(bat);
		}

		/* Does not postpone an already queued USB notification. */
		schedule_delayed_work(&bat->charge_work, mt6357_next_pass(bat, had_config));
	}

	mutex_unlock(&bat->charge_lock);
}

/*
 * Nested PMIC interrupt handler.
 * Runs in sleepable context, not hard IRQ context.
 */
static irqreturn_t mt6357_charger_irq(int irq, void *data)
{
	struct mt6357_battery *bat = data;

	mutex_lock(&bat->charge_lock);

	if (irq == bat->chrdet_irq) {
		bat->chrdet_irq_count++;
		mt6357_power_arrived(bat, ktime_get_boottime());
	} else if (irq == bat->vbus_ov_irq)
		bat->vbus_ov_irq_count++;
	else if (irq == bat->watchdog_irq) {
		bat->watchdog_irq_count++;
		if (bat->hw_on && !bat->wdt_cut.active &&
		    ktime_get_boottime_seconds() >= bat->watchdog_ignore_until_sec)
			bat->watchdog_expired = true;
	}

	bat->config_valid = false;
	bat->source_valid = false;
	bat->candidate_selector = -1;
	bat->blockers |= MT6357_BLOCK_SOURCE;

	if (bat->monitoring) {
		/*
		 * The watchdog-only diagnostic owns its watchdog
		 * state machine. Do not interrupt its expiry test.
		 */
		if ((!watchdog_test || bat->watchdog_phase >= 4) &&
		    !(bat->wdt_cut.active && irq == bat->watchdog_irq)) {
			bat->control_error =
				mt6357_charger_disable(bat);

			if (bat->control_error)
				bat->blockers |= MT6357_BLOCK_HW_FAULT;
		}

		mod_delayed_work(system_wq, &bat->charge_work, 0);
	}

	mutex_unlock(&bat->charge_lock);

	return IRQ_HANDLED;
}

static int mt6357_request_charger_irqs(
	struct platform_device *pdev,
	struct mt6357_battery *bat)
{
	struct device *dev = &pdev->dev;
	int ret;

	bat->chrdet_irq = platform_get_irq_byname(pdev, "chrdet-edge");
	if (bat->chrdet_irq < 0)
		return bat->chrdet_irq;

	bat->vbus_ov_irq = platform_get_irq_byname(pdev, "vbus-ov");
	if (bat->vbus_ov_irq < 0)
		return bat->vbus_ov_irq;

	bat->watchdog_irq = platform_get_irq_byname(pdev, "watchdog");
	if (bat->watchdog_irq < 0)
		return bat->watchdog_irq;

	ret = devm_request_threaded_irq(dev, bat->chrdet_irq,
		NULL, mt6357_charger_irq, IRQF_ONESHOT,
		"mt6357-chrdet", bat);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, bat->vbus_ov_irq,
		NULL, mt6357_charger_irq, IRQF_ONESHOT,
		"mt6357-vbus-ov", bat);
	if (ret)
		return ret;

	return devm_request_threaded_irq(dev, bat->watchdog_irq,
		NULL, mt6357_charger_irq, IRQF_ONESHOT,
		"mt6357-charger-watchdog", bat);
}

/*
 * Charger-path current from the sense resistor, as the vendor
 * pmic_get_charging_current() computes it: (ISENSE - BATADC) / 56 mOhm.
 * Resolution is about 18 mA per mV of ADC reading.
 */
static int mt6357_read_charger_path_ua(struct mt6357_battery *bat,
				       int *ua, int *vbat_mv)
{
	int v_isense_mv, v_bat_mv, ret;

	if (IS_ERR_OR_NULL(bat->isense) || IS_ERR_OR_NULL(bat->batadc))
		return -ENODEV;

	ret = iio_read_channel_processed(bat->isense, &v_isense_mv);
	if (ret < 0)
		return ret;
	ret = iio_read_channel_processed(bat->batadc, &v_bat_mv);
	if (ret < 0)
		return ret;

	*ua = (v_isense_mv - v_bat_mv) * 1000000 / 56;
	*vbat_mv = v_bat_mv;
	return 0;
}

/* Caller holds charge_lock. Always leaves charging disabled. */
static void mt6357_wdt_cut_finish(struct mt6357_battery *bat,
				  enum mt6357_wdt_cut_result result,
				  const char *reason, int error)
{
	struct mt6357_wdt_cut *t = &bat->wdt_cut;

	WRITE_ONCE(t->active, false);
	wake_up_all(&bat->stall_wait);
	/* The expiry this test provoked must not count as a missed feed if its interrupt comes late. */
	bat->watchdog_ignore_until_sec = ktime_get_boottime_seconds() + 3;
	t->result = result;
	t->reason = reason;
	t->error = error;

	bat->supervised_auth_until_sec = 0;
	bat->hw_charge_authorized = false;
	bat->vl_pulse_active = false;
	bat->control_error = mt6357_charger_disable(bat);
	if (bat->control_error)
		bat->blockers |= MT6357_BLOCK_HW_FAULT;

	pr_info("mt6357-battery: wdt_cut: result=%s reason=%s err=%d out_ms=%u cut_ms=%u ichg_before_ua=%d ichg_last_before_out_ua=%d ichg_min_after_out_ua=%d fg_last_before_out_ua=%d fg_min_after_out_ua=%d vbat_max_mv=%d temp_max_0p1c=%d polls=%u disable_err=%d\n",
		mt6357_wdt_cut_names[result], reason, error, t->out_ms,
		t->cut_ms, t->ichg_before_ua, t->ichg_last_before_out_ua,
		t->ichg_min_after_out_ua, t->fg_last_before_out_ua,
		t->fg_min_after_out_ua, t->vbat_max_mv, t->temp_max_0p1c,
		t->polls, bat->control_error);

	if (bat->monitoring)
		mod_delayed_work(system_wq, &bat->charge_work, 0);
}

/*
 * Read everything one test step needs. Caller holds charge_lock.
 * Returns 0 or a negative error; on error nothing is reported valid.
 */
static int mt6357_wdt_cut_sample(struct mt6357_battery *bat,
				 unsigned int *top0, unsigned int *con1,
				 int *ichg_ua, int *fg_ua, int *vbat_mv,
				 int *temp_0p1c)
{
	int raw_temp;
	int ret;

	ret = regmap_read(bat->regmap, MT6357_CHR_TOP_CON0, top0);
	if (ret)
		return ret;
	ret = regmap_read(bat->regmap, MT6357_CHR_CON1, con1);
	if (ret)
		return ret;
	ret = mt6357_read_charger_path_ua(bat, ichg_ua, vbat_mv);
	if (ret)
		return ret;
	ret = mt6357_read_current(bat, fg_ua);
	if (ret)
		return ret;
	return mt6357_read_temperature(bat, &raw_temp, temp_0p1c);
}

static void mt6357_wdt_cut_worker(struct work_struct *work)
{
	struct mt6357_battery *bat = container_of(to_delayed_work(work),
		struct mt6357_battery, wdt_cut_work);
	struct mt6357_wdt_cut *t = &bat->wdt_cut;
	unsigned int top0 = 0, con1 = 0, elapsed;
	int ichg_ua = 0, fg_ua = 0, vbat_mv = 0, temp = 0;
	bool expired, chr_en, cut;
	int ret;

	mutex_lock(&bat->charge_lock);
	if (!t->active)
		goto out;

	elapsed = (unsigned int)ktime_ms_delta(ktime_get(), t->start);
	t->polls++;

	if (!bat->monitoring) {
		mt6357_wdt_cut_finish(bat, MT6357_WDT_CUT_ABORTED,
				      "monitor_stopped", -ECANCELED);
		goto out;
	}
	if (!bat->hw_charge_authorized || bat->hw_shutdown_fault) {
		mt6357_wdt_cut_finish(bat, MT6357_WDT_CUT_ABORTED,
				      "authorization_revoked", 0);
		goto out;
	}
	if (bat->charger_disable_calls != t->disables_at_start) {
		mt6357_wdt_cut_finish(bat, MT6357_WDT_CUT_ABORTED,
				      "software_disable_during_test", 0);
		goto out;
	}

	ret = mt6357_wdt_cut_sample(bat, &top0, &con1, &ichg_ua, &fg_ua,
				    &vbat_mv, &temp);
	if (ret) {
		mt6357_wdt_cut_finish(bat, MT6357_WDT_CUT_ABORTED,
				      "read_error", ret);
		goto out;
	}

	t->vbat_max_mv = max(t->vbat_max_mv, vbat_mv);
	t->temp_max_0p1c = max(t->temp_max_0p1c, temp);

	if (vbat_mv > MT6357_WDT_CUT_VBAT_ABORT_MV) {
		mt6357_wdt_cut_finish(bat, MT6357_WDT_CUT_ABORTED,
				      "vbat_high", 0);
		goto out;
	}
	if (temp < MT6357_WDT_CUT_TEMP_LO_0P1C ||
	    temp > MT6357_WDT_CUT_TEMP_HI_0P1C) {
		mt6357_wdt_cut_finish(bat, MT6357_WDT_CUT_ABORTED,
				      "temperature", 0);
		goto out;
	}

	expired = top0 & MT6357_CHRWDT_OUT;
	chr_en = con1 & MT6357_CHR_EN;

	if (!expired) {
		t->ichg_last_before_out_ua = ichg_ua;
		t->fg_last_before_out_ua = fg_ua;
		t->low_polls = ichg_ua <= MT6357_WDT_CUT_OFF_UA ?
			       t->low_polls + 1 : 0;
		if (!chr_en) {
			/* Charging stopped with no expiry and no software disable. */
			mt6357_wdt_cut_finish(bat, MT6357_WDT_CUT_INCONCLUSIVE,
					      "chr_en_cleared_before_expiry", 0);
		} else if (t->low_polls >= MT6357_WDT_CUT_LOW_POLLS) {
			/*
			 * Current stopped before the watchdog expired (contact,
			 * source or another fault). A later fall would prove
			 * nothing about the watchdog.
			 */
			mt6357_wdt_cut_finish(bat, MT6357_WDT_CUT_INCONCLUSIVE,
					      "current_fell_before_expiry", 0);
		} else if (elapsed >= (t->stall ? MT6357_WDT_STALL_DEADLINE_MS :
					       MT6357_WDT_CUT_DEADLINE_MS)) {
			mt6357_wdt_cut_finish(bat,
					      MT6357_WDT_CUT_FAIL_NO_EXPIRY,
					      "no_expiry_flag", 0);
		}
		goto reschedule;
	}

	if (!t->out_ms) {
		t->out_ms = max(elapsed, 1U);
		t->ichg_min_after_out_ua = ichg_ua;
		t->fg_min_after_out_ua = fg_ua;
		t->low_polls = 0;
	}
	t->ichg_min_after_out_ua = min(t->ichg_min_after_out_ua, ichg_ua);
	t->fg_min_after_out_ua = min(t->fg_min_after_out_ua, fg_ua);

	/* Both sensors must agree, on consecutive readings. */
	cut = ichg_ua <= MT6357_WDT_CUT_OFF_UA &&
	      fg_ua <= t->fg_last_before_out_ua - MT6357_WDT_CUT_FG_DROP_UA;
	t->low_polls = cut ? t->low_polls + 1 : 0;

	if (t->low_polls >= MT6357_WDT_CUT_CONFIRM_POLLS) {
		t->cut_ms = max(elapsed, 1U);
		if (t->out_ms < (t->stall ? MT6357_WDT_STALL_EARLY_MS : MT6357_WDT_CUT_EARLY_MS))
			mt6357_wdt_cut_finish(bat, MT6357_WDT_CUT_INCONCLUSIVE,
					      "expired_before_window", 0);
		else if (t->ichg_last_before_out_ua <
			 MT6357_WDT_CUT_MIN_START_UA)
			/* Not flowing at full strength right before expiry. */
			mt6357_wdt_cut_finish(bat, MT6357_WDT_CUT_INCONCLUSIVE,
					      "current_low_before_expiry", 0);
		else
			mt6357_wdt_cut_finish(bat, MT6357_WDT_CUT_PASS,
					      chr_en ? "hardware_cut_chr_en_still_set" :
						       "hardware_cut_chr_en_cleared",
					      0);
	} else if (elapsed - t->out_ms >= MT6357_WDT_CUT_HOLD_MS) {
		mt6357_wdt_cut_finish(bat, MT6357_WDT_CUT_FAIL_CURRENT,
				      "current_after_expiry", 0);
	}

reschedule:
	if (t->active)
		schedule_delayed_work(&bat->wdt_cut_work,
				      msecs_to_jiffies(MT6357_WDT_CUT_POLL_MS));
out:
	mutex_unlock(&bat->charge_lock);
}

/* Caller holds charge_lock. */
static int mt6357_wdt_cut_start(struct mt6357_battery *bat, bool stall)
{
	struct mt6357_wdt_cut *t = &bat->wdt_cut;
	unsigned int top0, con1, con9;
	int ichg_ua, fg_ua, vbat_mv, temp;
	time64_t now_sec = ktime_get_boottime_seconds();
	int ret;

	if (watchdog_test || t->active)
		return -EBUSY;
	if (!bat->monitoring || !bat->hw_charge_authorized ||
	    bat->hw_shutdown_fault)
		return -EPERM;
	if (bat->supervised_auth_until_sec <
	    now_sec + (stall ? MT6357_WDT_STALL_DEADLINE_MS / MSEC_PER_SEC : 0) + MT6357_WDT_CUT_MIN_AUTH_SEC)
		return -EAGAIN;
	if (bat->vl_pulse_active ||
	    (bat->vl_ctx.state != MT6357_VL_CC &&
	     bat->vl_ctx.state != MT6357_VL_TOPOFF))
		return -EAGAIN;

	ret = mt6357_wdt_cut_sample(bat, &top0, &con1, &ichg_ua, &fg_ua,
				    &vbat_mv, &temp);
	if (ret)
		return ret;
	ret = regmap_read(bat->regmap, MT6357_CHR_CON9, &con9);
	if (ret)
		return ret;

	if (!(con1 & MT6357_CHR_EN) || !(con9 & MT6357_CHRWDT_EN) ||
	    (top0 & MT6357_CHRWDT_OUT))
		return -EAGAIN;
	if (ichg_ua < MT6357_WDT_CUT_MIN_START_UA ||
	    vbat_mv > MT6357_WDT_CUT_VBAT_ABORT_MV ||
	    temp < MT6357_WDT_CUT_TEMP_LO_0P1C ||
	    temp > MT6357_WDT_CUT_TEMP_HI_0P1C)
		return -EAGAIN;

	/* WR loads the new TD into PCHR_DIG and restarts the timer. A stall leaves the watchdog exactly as it is. */
	if (!stall)
		ret = regmap_update_bits(bat->regmap, MT6357_CHR_CON9,
					 MT6357_CHRWDT_TD | MT6357_CHRWDT_WR,
					 MT6357_CHRWDT_4S | MT6357_CHRWDT_WR);
	if (!ret)
		ret = regmap_read(bat->regmap, MT6357_CHR_CON9, &con9);
	if (!ret && ((con9 & MT6357_CHRWDT_TD) != (stall ? MT6357_CHRWDT_32S : MT6357_CHRWDT_4S) ||
		     !(con9 & MT6357_CHRWDT_EN)))
		ret = -EIO;
	if (ret) {
		bat->control_error = mt6357_charger_disable(bat);
		return ret;
	}

	memset(t, 0, sizeof(*t));
	t->stall = stall;
	WRITE_ONCE(t->active, true);
	t->result = MT6357_WDT_CUT_RUNNING;
	t->reason = "running";
	t->start = ktime_get();
	t->disables_at_start = bat->charger_disable_calls;
	t->ichg_before_ua = ichg_ua;
	t->ichg_last_before_out_ua = ichg_ua;
	t->fg_last_before_out_ua = fg_ua;
	t->vbat_max_mv = vbat_mv;
	t->temp_max_0p1c = temp;

	pr_info("mt6357-battery: wdt_cut: start ichg_ua=%d fg_ua=%d vbat_mv=%d temp_0p1c=%d td_ms=%d\n",
		ichg_ua, fg_ua, vbat_mv, temp, stall ? MT6357_WDT_STALL_TD_MS : MT6357_WDT_CUT_TD_MS);

	mod_delayed_work(system_wq, &bat->wdt_cut_work,
			 msecs_to_jiffies(MT6357_WDT_CUT_POLL_MS));
	return 0;
}

static ssize_t chrwdt_cutoff_test_show(struct device *dev,
				       struct device_attribute *attr,
				       char *buf)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	struct mt6357_wdt_cut t;

	mutex_lock(&bat->charge_lock);
	t = bat->wdt_cut;
	mutex_unlock(&bat->charge_lock);

	return sysfs_emit(buf,
		"active=%u\nresult=%s\nreason=%s\nerror=%d\ntd_ms=%d\nout_ms=%u\ncut_ms=%u\nichg_before_ua=%d\nichg_last_before_out_ua=%d\nichg_min_after_out_ua=%d\nfg_last_before_out_ua=%d\nfg_min_after_out_ua=%d\nvbat_max_mv=%d\ntemp_max_0p1c=%d\npolls=%u\n",
		t.active ? 1U : 0U, mt6357_wdt_cut_names[t.result],
		t.reason ? t.reason : "none", t.error, t.stall ? MT6357_WDT_STALL_TD_MS : MT6357_WDT_CUT_TD_MS,
		t.out_ms, t.cut_ms, t.ichg_before_ua,
		t.ichg_last_before_out_ua, t.ichg_min_after_out_ua,
		t.fg_last_before_out_ua, t.fg_min_after_out_ua, t.vbat_max_mv, t.temp_max_0p1c,
		t.polls);
}

static ssize_t chrwdt_cutoff_test_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	bool stall = sysfs_streq(buf, "stall");
	int ret;

	if (!stall && !sysfs_streq(buf, "1"))
		return -EINVAL;

	mutex_lock(&bat->charge_lock);
	ret = mt6357_wdt_cut_start(bat, stall);
	mutex_unlock(&bat->charge_lock);

	return ret ? ret : count;
}

static DEVICE_ATTR_RW(chrwdt_cutoff_test);

/*
 * PMIC reset on AP watchdog (datasheet 3.2.13.2, TOP_RST_MISC 0x014c).
 *
 * With RG_WDTRSTB_EN set, a WDTRSTB pulse from the AP resets every PMIC
 * module to its initial state, and CHR_CON1 resets to 0x0104 (CHR_EN=0).
 * Combined with mtk_wdt.vortex_exrst=1, a hung kernel whose SoC watchdog
 * bites therefore also stops charging, independently of CHRWDT.
 *
 * Off by default and enabled only at runtime through this attribute, so a
 * wrong board assumption costs one reboot rather than a boot loop: the bit
 * resets to 0 with the PMIC. Writing 0 restores the reset default.
 */
static ssize_t pmic_wdtrstb_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	unsigned int val;
	int ret;

	ret = regmap_read(bat->regmap, MT6357_TOP_RST_MISC, &val);
	if (ret)
		return ret;

	return sysfs_emit(buf, "top_rst_misc=0x%04x\nwdtrstb_en=%u\nwdtrstb_deb=%u\n",
			  val, (val & MT6357_RG_WDTRSTB_EN) ? 1U : 0U,
			  (val & MT6357_RG_WDTRSTB_DEB) ? 1U : 0U);
}

static ssize_t pmic_wdtrstb_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	unsigned int want, val;
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	/* Debounce (1.6 ms) keeps a glitch on the pin from resetting the PMIC. */
	want = enable ? (MT6357_RG_WDTRSTB_EN | MT6357_RG_WDTRSTB_DEB) : 0;

	mutex_lock(&bat->charge_lock);
	ret = regmap_update_bits(bat->regmap, MT6357_TOP_RST_MISC,
				 MT6357_RG_WDTRSTB_EN | MT6357_RG_WDTRSTB_DEB,
				 want);
	if (!ret)
		ret = regmap_read(bat->regmap, MT6357_TOP_RST_MISC, &val);
	if (!ret && (val & (MT6357_RG_WDTRSTB_EN | MT6357_RG_WDTRSTB_DEB)) != want)
		ret = -EIO;
	mutex_unlock(&bat->charge_lock);

	if (ret)
		return ret;

	dev_info(dev, "PMIC reset on AP watchdog %s (TOP_RST_MISC=0x%04x)\n",
		 enable ? "enabled" : "disabled", val);
	return count;
}

static DEVICE_ATTR_RW(pmic_wdtrstb);

static void mt6357_monitor_stop(struct mt6357_battery *bat)
{
	unsigned long flags;

	mutex_lock(&bat->charge_lock);

	spin_lock_irqsave(&mt6357_usb_lock, flags);
	if (mt6357_usb_notify == &bat->charge_work)
		mt6357_usb_notify = NULL;
	spin_unlock_irqrestore(&mt6357_usb_lock, flags);

	bat->monitoring = false;
	bat->config_valid = false;
	bat->source_valid = false;
	bat->sampled_usb_budget = 0;
	bat->sampled_usb_configured = false;
	bat->candidate_selector = -1;
	bat->blockers |= MT6357_BLOCK_SOURCE;

	if (watchdog_test && bat->watchdog_phase < 4) {
		bat->watchdog_test_error = -ECANCELED;
		bat->watchdog_phase = 5;
	}
	if (bat->wdt_cut.active)
		mt6357_wdt_cut_finish(bat, MT6357_WDT_CUT_ABORTED,
				      "monitor_stopped", -ECANCELED);
	mutex_unlock(&bat->charge_lock);

	cancel_delayed_work_sync(&bat->wdt_cut_work);
	cancel_delayed_work_sync(&bat->charge_work);
	cancel_delayed_work_sync(&bat->start_work);

	mutex_lock(&bat->charge_lock);
	bat->control_error = mt6357_charger_disable(bat);
	bat->blockers |= MT6357_BLOCK_DISABLED;

	if (bat->control_error)
		bat->blockers |= MT6357_BLOCK_HW_FAULT;

	mutex_unlock(&bat->charge_lock);
}

static void mt6357_monitor_start(struct mt6357_battery *bat)
{
	unsigned long flags;

	mutex_lock(&bat->charge_lock);
	bat->monitoring = true;

	spin_lock_irqsave(&mt6357_usb_lock, flags);
	mt6357_usb_notify = &bat->charge_work;
	spin_unlock_irqrestore(&mt6357_usb_lock, flags);

	mod_delayed_work(system_wq, &bat->charge_work, 0);
	mutex_unlock(&bat->charge_lock);
}

static ssize_t charge_blockers_show(
	struct device *dev,
	struct device_attribute *attr,
	char *buf)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);

	unsigned int blockers;

	mutex_lock(&bat->charge_lock);
	blockers = bat->blockers;

	if (!bat->monitoring || !bat->source_valid ||
	    bat->sampled_usb_generation !=
		(u32)(mt6357_usb_snapshot() >> 32))
		blockers |= MT6357_BLOCK_SOURCE;

	mutex_unlock(&bat->charge_lock);

	return sysfs_emit(buf, "0x%08x\n", blockers);
}

static DEVICE_ATTR_RO(charge_blockers);

static ssize_t fg_snapshot_show(
	struct device *dev,
	struct device_attribute *attr,
	char *buf)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	struct mt6357_fg_snapshot sample;
	int ret;

	ret = mt6357_read_fg(bat, &sample, true);
	if (ret)
		return ret;

	return sysfs_emit(buf,
		"current_ua=%d\n"
		"current_raw=0x%04x\n"
		"cic2_ua=%d\n"
		"cic2_raw=0x%04x\n"
		"r_curr_raw=0x%04x\n"
		"car_low=0x%04x\n"
		"car_high=0x%04x\n"
		"car_ext=0x%01x\n"
		"car_counts=%d\n"
		"car_uah=%d\n"
		"nter=%llu\n",
		sample.current_ua,
		sample.current_raw,
		sample.cic2_ua,
		sample.cic2_raw,
		sample.r_curr_raw,
		sample.car_low,
		sample.car_high,
		sample.car_ext,
		sample.car_counts,
		sample.car_uah,
		sample.nter);
}

static DEVICE_ATTR_RO(fg_snapshot);

static ssize_t fg_hw_show(
	struct device *dev,
	struct device_attribute *attr,
	char *buf)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	unsigned int con0 = 0, con3 = 0, con4 = 0;
	unsigned int offset0 = 0, offset1 = 0, gain0 = 0, test0 = 0;
	unsigned int son0 = 0, son1 = 0, son2 = 0, son3 = 0;
	int ret;

	mutex_lock(&bat->fg_lock);
	ret = regmap_read(bat->regmap, MT6357_FGADC_CON0, &con0);
	if (!ret)
		ret = regmap_read(bat->regmap, MT6357_FGADC_CON3, &con3);
	if (!ret)
		ret = regmap_read(bat->regmap, MT6357_FGADC_CON4, &con4);
	if (!ret)
		ret = regmap_read(bat->regmap, MT6357_FGADC_OFFSET_CON0, &offset0);
	if (!ret)
		ret = regmap_read(bat->regmap, MT6357_FGADC_OFFSET_CON1, &offset1);
	if (!ret)
		ret = regmap_read(bat->regmap, MT6357_FGADC_GAIN_CON0, &gain0);
	if (!ret)
		ret = regmap_read(bat->regmap, MT6357_FGADC_TEST_CON0, &test0);
	if (!ret)
		ret = regmap_read(bat->regmap, MT6357_FGADC_SON_CON0, &son0);
	if (!ret)
		ret = regmap_read(bat->regmap, MT6357_FGADC_SON_CON1, &son1);
	if (!ret)
		ret = regmap_read(bat->regmap, MT6357_FGADC_SON_CON2, &son2);
	if (!ret)
		ret = regmap_read(bat->regmap, MT6357_FGADC_SON_CON3, &son3);
	mutex_unlock(&bat->fg_lock);

	if (ret)
		return ret;

	return sysfs_emit(buf,
		"con0=0x%04x fg_on=%u fg_cal=%u autocalrate=%u son_slp_en=%u zcv_det_en=%u auxadc_r=%u\n"
		"con3=0x%04x osr1=%u\n"
		"con4=0x%04x adj_offset_en=%u adc_autorst=%u adc_rstdetect=%u\n"
		"offset=0x%04x adj_offset=0x%04x gain=0x%04x test0=0x%04x\n"
		"son_cur_th=0x%04x son_slp_time=%u son_det_time=%u fp_ftime=%u\n",
		con0, con0 & 0x1, (con0 >> 2) & 0x3, (con0 >> 4) & 0x7,
		(con0 >> 8) & 0x1, (con0 >> 10) & 0x1, (con0 >> 11) & 0x1,
		con3, con3 & 0xf,
		con4, (con4 >> 2) & 0x1, (con4 >> 3) & 0x1, (con4 >> 4) & 0x1,
		offset0 & 0xffff, offset1 & 0xffff, gain0 & 0x1fff, test0 & 0xffff,
		son0 & 0xffff, son1 & 0x3ff, son2 & 0x3ff, son3 & 0xff);
}

static DEVICE_ATTR_RO(fg_hw);

static ssize_t soc_diag_show(
	struct device *dev,
	struct device_attribute *attr,
	char *buf)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	struct vortex_v3_soc_state st;
	bool valid;
	int vbat_uv, current_ua, cic2_ua, temp_0p1c, car_uah;
	u64 nter;
	int usable_rem_uah, settled;

	mutex_lock(&bat->soc_lock);
	st = bat->soc_state;
	valid = bat->soc_valid;
	vbat_uv = bat->soc_vbat_uv;
	current_ua = bat->soc_current_ua;
	cic2_ua = bat->soc_cic2_ua;
	temp_0p1c = bat->soc_temp_0p1c;
	car_uah = bat->soc_car_uah;
	nter = bat->soc_nter;
	settled = vortex_v3_soc_settled(&st, ktime_ms_delta(ktime_get_boottime(), bat->soc_start));
	mutex_unlock(&bat->soc_lock);

	usable_rem_uah = div_s64(
		(s64)VORTEX_V3_DESIGN_CAPACITY_UAH * st.soc_0p1pct, 1000);

	return sysfs_emit(buf,
		"valid=%d\n"
		"raw_soc_0p1pct=%d\n"
		"comp_soc_0p1pct=%d\n"
		"car_soc_0p1pct=%d\n"
		"filtered_soc_0p1pct=%d\n"
		"vbat_uv=%d\n"
		"current_ua=%d\n"
		"cic2_ua=%d\n"
		"temp_0p1c=%d\n"
		"car_uah=%d\n"
		"nter=%llu\n"
		"usable_rem_uah=%d\n"
		"reset_count=%u\n"
		"discontinuity_count=%u\n"
		"saved_found=%d\n"
		"saved_used=%d\n"
		"saved_now=%d\n"
		"settled=%d\n",
		valid ? 1 : 0,
		st.raw_v_soc_0p1pct,
		st.comp_v_soc_0p1pct,
		st.car_soc_0p1pct,
		st.soc_0p1pct,
		vbat_uv,
		current_ua,
		cic2_ua,
		temp_0p1c,
		car_uah,
		nter,
		usable_rem_uah,
		st.reset_count,
		st.discontinuity_count,
		bat->soc_found,
		bat->soc_restore == VORTEX_V3_SOC_SAVED_USED,
		bat->soc_saved,
		settled);
}

static DEVICE_ATTR_RO(soc_diag);

static const char *mt6357_fsm_state_name(enum mt6357_charge_fsm_state st)
{
	switch (st) {
	case MT6357_FSM_IDLE:
		return "IDLE";
	case MT6357_FSM_CHARGING:
		return "CHARGING";
	case MT6357_FSM_FULL:
		return "FULL";
	case MT6357_FSM_SAFETY_TIMEOUT:
		return "SAFETY_TIMEOUT";
	case MT6357_FSM_FAULT:
		return "FAULT";
	default:
		return "UNKNOWN";
	}
}

static ssize_t charge_fsm_shadow_show(
	struct device *dev,
	struct device_attribute *attr,
	char *buf)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	struct mt6357_charge_fsm fsm;
	enum mt6357_charge_fsm_state prev;
	u32 usb_gen;

	mutex_lock(&bat->charge_lock);
	fsm = bat->shadow_fsm;
	prev = bat->shadow_prev_state;
	usb_gen = bat->sampled_usb_generation;
	mutex_unlock(&bat->charge_lock);

	return sysfs_emit(buf,
		"state=%s\n"
		"prev_state=%s\n"
		"charge_elapsed_sec=%u\n"
		"term_elapsed_sec=%u\n"
		"safety_timeout_latched=%d\n"
		"blockers=0x%08x\n"
		"usb_generation=%u\n"
		"proposed_authorized=%d\n"
		"actual_hw_authorized=0\n",
		mt6357_fsm_state_name(fsm.state),
		mt6357_fsm_state_name(prev),
		fsm.charge_elapsed_sec,
		fsm.term_elapsed_sec,
		fsm.state == MT6357_FSM_SAFETY_TIMEOUT ? 1 : 0,
		fsm.last_blockers,
		usb_gen,
		fsm.state == MT6357_FSM_CHARGING ? 1 : 0);
}

static DEVICE_ATTR_RO(charge_fsm_shadow);

static ssize_t vendor_linear_shadow_show(
	struct device *dev,
	struct device_attribute *attr,
	char *buf)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	struct mt6357_vl_action act;
	struct mt6357_vl_ctx ctx;

	mutex_lock(&bat->charge_lock);
	act = bat->vl_last_act;
	ctx = bat->vl_ctx;
	mutex_unlock(&bat->charge_lock);

	return sysfs_emit(buf,
		"state=%d\n"
		"jeita_zone=%d\n"
		"enable_hw_charger=%d\n"
		"kick_wdt=%d\n"
		"request_unloaded_pulse=%d\n"
		"target_ichg_ua=%d\n"
		"target_cv_uv=%d\n"
		"total_charge_sec=%u\n"
		"safety_timeout_latched=%d\n"
		"actual_hw_authorized=%u\n"
		"ichg_ua=%d\n"
		"ichg_valid=%d\n"
		"full_check_count=%u\n"
		"term_sample_accum_sec=%u\n"
		"unloaded_pulse_active=%u\n"
		"isense_raw=%d\n"
		"batadc_raw=%d\n"
		"isense_mv=%d\n"
		"batadc_mv=%d\n"
		"last_term_reset_sec=%lld\n"
		"last_term_reset_reason=%u\n"
		"batfull_latched=%d\n"
		"batfull_reason=%u\n",
		act.state, act.jeita_zone, act.enable_hw_charger,
		act.kick_wdt, act.request_unloaded_pulse,
		act.target_ichg_ua, act.target_cv_uv,
		ctx.total_charge_sec, ctx.safety_timeout_latched,
		bat->hw_charge_authorized ? 1U : 0U,
		bat->vl_last_ichg_ua, bat->vl_last_ichg_valid,
		ctx.full_check_count, ctx.term_sample_accum_sec,
		bat->vl_pulse_active ? 1U : 0U,
		bat->vl_last_isense_raw, bat->vl_last_batadc_raw,
		bat->vl_last_isense_mv, bat->vl_last_batadc_mv,
		(long long)bat->vl_last_term_reset_sec,
		bat->vl_last_term_reset_reason,
		ctx.batfull_latched, ctx.batfull_reason);
}

static DEVICE_ATTR_RO(vendor_linear_shadow);

static ssize_t charge_supervised_auth_sec_show(
	struct device *dev,
	struct device_attribute *attr,
	char *buf)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	time64_t now_sec = ktime_get_boottime_seconds();
	long rem = 0;

	mutex_lock(&bat->charge_lock);
	if (bat->supervised_auth_until_sec > now_sec)
		rem = (long)(bat->supervised_auth_until_sec - now_sec);
	mutex_unlock(&bat->charge_lock);
	return sysfs_emit(buf, "%ld\n", rem);
}

static ssize_t charge_supervised_auth_sec_store(
	struct device *dev,
	struct device_attribute *attr,
	const char *buf,
	size_t count)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	unsigned int secs;
	int ret;

	ret = kstrtouint(buf, 10, &secs);
	if (ret || secs > 600)
		return -EINVAL;

	mutex_lock(&bat->charge_lock);
	if (secs == 0) {
		bat->supervised_auth_until_sec = 0;
		bat->hw_charge_authorized = false;
		bat->vl_pulse_active = false;
		(void)mt6357_charger_disable(bat);
	} else if (bat->hw_shutdown_fault || bat->wdt_cut.active || vortex_v3_charge_killed()) {
		mutex_unlock(&bat->charge_lock);
		return -EBUSY;
	} else {
		bat->supervised_auth_until_sec = ktime_get_boottime_seconds() + secs;
		bat->hw_charge_authorized = true;
	}
	bat->blockers = mt6357_evaluate_hardware(bat);
	mutex_unlock(&bat->charge_lock);
	return count;
}

static DEVICE_ATTR_RW(charge_supervised_auth_sec);

static ssize_t charge_shadow_auth_sec_show(
	struct device *dev,
	struct device_attribute *attr,
	char *buf)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	time64_t now_sec = ktime_get_boottime_seconds();
	time64_t rem = 0;

	mutex_lock(&bat->charge_lock);
	if (bat->shadow_auth_until_sec > now_sec)
		rem = bat->shadow_auth_until_sec - now_sec;
	mutex_unlock(&bat->charge_lock);

	return sysfs_emit(buf, "%lld\n", (long long)rem);
}

static ssize_t charge_shadow_auth_sec_store(
	struct device *dev,
	struct device_attribute *attr,
	const char *buf,
	size_t count)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	unsigned int secs;
	int ret;

	ret = kstrtouint(buf, 10, &secs);
	if (ret)
		return ret;
	if (secs > 300)
		return -EINVAL;

	mutex_lock(&bat->charge_lock);
	if (secs == 0)
		bat->shadow_auth_until_sec = 0;
	else
		bat->shadow_auth_until_sec = ktime_get_boottime_seconds() + secs;
	mutex_unlock(&bat->charge_lock);

	return count;
}

static DEVICE_ATTR_RW(charge_shadow_auth_sec);


static ssize_t charge_samples_show(
	struct device *dev,
	struct device_attribute *attr,
	char *buf)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	unsigned long count;

	mutex_lock(&bat->charge_lock);
	count = bat->sample_count;
	mutex_unlock(&bat->charge_lock);

	return sysfs_emit(buf, "%lu\n", count);
}

static DEVICE_ATTR_RO(charge_samples);

static ssize_t charge_control_error_show(
	struct device *dev,
	struct device_attribute *attr,
	char *buf)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	int error;

	mutex_lock(&bat->charge_lock);
	error = bat->control_error;
	mutex_unlock(&bat->charge_lock);

	return sysfs_emit(buf, "%d\n", error);
}

static DEVICE_ATTR_RO(charge_control_error);

static ssize_t watchdog_test_phase_show(
	struct device *dev,
	struct device_attribute *attr,
	char *buf)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	unsigned int phase;

	mutex_lock(&bat->charge_lock);
	phase = bat->watchdog_phase;
	mutex_unlock(&bat->charge_lock);

	return sysfs_emit(buf, "%u\n", phase);
}

static DEVICE_ATTR_RO(watchdog_test_phase);

static ssize_t watchdog_test_error_show(
	struct device *dev,
	struct device_attribute *attr,
	char *buf)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	int error;

	mutex_lock(&bat->charge_lock);
	error = bat->watchdog_test_error;
	mutex_unlock(&bat->charge_lock);

	return sysfs_emit(buf, "%d\n", error);
}

static DEVICE_ATTR_RO(watchdog_test_error);

static ssize_t usb_budget_ma_show(
	struct device *dev,
	struct device_attribute *attr,
	char *buf)
{
	return sysfs_emit(buf, "%d\n",
		(u32)mt6357_usb_snapshot() & MT6357_USB_BUDGET_MASK);
}

static DEVICE_ATTR_RO(usb_budget_ma);

static ssize_t charge_decision_show(
	struct device *dev,
	struct device_attribute *attr,
	char *buf)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	unsigned int live, candidate_ua = 0;
	unsigned int blockers;
	u32 generation;
	u64 snapshot;
	bool stale, source_valid;
	int selector;
	ssize_t len;

	mutex_lock(&bat->charge_lock);

	snapshot = mt6357_usb_snapshot();
	live = (u32)snapshot;
	generation = (u32)(snapshot >> 32);

	stale = !bat->monitoring ||
		generation != bat->sampled_usb_generation;

	source_valid = bat->source_valid && !stale;
	selector = source_valid ? bat->candidate_selector : -1;
	blockers = bat->blockers;

	if (!source_valid)
		blockers |= MT6357_BLOCK_SOURCE;

	if (selector >= 0)
		candidate_ua = mt6357_ichg_table[selector];

	len = sysfs_emit(buf,
		"monitoring=%u\n"
		"sample=%lu\n"
		"live_usb_budget_ma=%u\n"
		"live_usb_configured=%u\n"
		"sampled_usb_budget_ma=%u\n"
		"sampled_usb_configured=%u\n"
		"live_usb_generation=%u\n"
		"sampled_usb_generation=%u\n"
		"usb_sample_stale=%u\n"
		"usb_generation_rejects=%lu\n"
		"usb_source_valid=%u\n"
		"diagnostic_reserve_ua=%u\n"
		"diagnostic_limit_ua=%u\n"
		"charge_candidate_selector=%d\n"
		"charge_candidate_ua=%u\n"
		"charge_blockers=0x%08x\n"
		"charge_authorized=%d\n",
		bat->monitoring,
		bat->sample_count,
		live & MT6357_USB_BUDGET_MASK,
		!!(live & MT6357_USB_CONFIGURED),
		bat->sampled_usb_budget,
		bat->sampled_usb_configured,
		generation,
		bat->sampled_usb_generation,
		stale,
		bat->usb_generation_rejects,
		source_valid,
		MT6357_DIAG_RESERVE_UA,
		MT6357_DIAG_LIMIT_UA,
		selector,
		candidate_ua,
		blockers,
		bat->hw_charge_authorized);

	mutex_unlock(&bat->charge_lock);

	return len;
}

static DEVICE_ATTR_RO(charge_decision);

static ssize_t charger_config_show(
	struct device *dev,
	struct device_attribute *attr,
	char *buf)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	ssize_t len;

	mutex_lock(&bat->charge_lock);

	len = sysfs_emit(buf,
		"config_diagnostic=%u\n"
		"config_valid=%u\n"
		"config_error=%d\n"
		"config_apply_count=%lu\n"
		"config_mismatch_count=%lu\n"
		"chrdet_irq_count=%lu\n"
		"vbus_ov_irq_count=%lu\n"
		"watchdog_irq_count=%lu\n"
		"target_current_ua=70000\n"
		"target_cv_uv=4100000\n"
		"target_battery_ov_uv=4200000\n"
		"target_vbus_ov_uv=6000000\n"
		"target_watchdog_timeout_selector=3\n"
		"charge_authorized=0\n",
		bat->config_diagnostic,
		bat->config_valid,
		bat->config_error,
		bat->config_apply_count,
		bat->config_mismatch_count,
		bat->chrdet_irq_count,
		bat->vbus_ov_irq_count,
		bat->watchdog_irq_count);

	mutex_unlock(&bat->charge_lock);

	return len;
}

static DEVICE_ATTR_RO(charger_config);

static ssize_t charger_hw_show(
	struct device *dev,
	struct device_attribute *attr,
	char *buf)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	unsigned int top, con0, con1, con2, con9, cv, ov;
	ssize_t ret;

	mutex_lock(&bat->charge_lock);

#define READ_REG(addr, dest) do { \
	ret = regmap_read(bat->regmap, addr, &dest); \
	if (ret) \
		goto out; \
} while (0)

	READ_REG(MT6357_CHR_TOP_CON0, top);
	READ_REG(MT6357_CHR_CON0, con0);
	READ_REG(MT6357_CHR_CON1, con1);
	READ_REG(MT6357_CHR_CON2, con2);
	READ_REG(MT6357_CHR_CON9, con9);
	READ_REG(MT6357_CHR_TOP_CON5, cv);
	READ_REG(MT6357_CHR_TOP_CON3, ov);

#undef READ_REG

	ret = sysfs_emit(buf,
		"online=%u\n"
		"charger_enabled=%u\n"
		"current_sense_enabled=%u\n"
		"cv_enabled=%u\n"
		"hardware_cv_enabled=%u\n"
		"csdac_mode=%u\n"
		"csdac_enabled=%u\n"
		"ulc_det_enabled=%u\n"
		"battery_ov_enabled=%u\n"
		"vbus_ov_enabled=%u\n"
		"battery_ov_fault=%u\n"
		"vbus_ov_fault=%u\n"
		"hw_shutdown_fault=%u\n"
		"watchdog_enabled=%u\n"
		"watchdog_output=%u\n"
		"watchdog_timeout_selector=%u\n"
		"current_selector=%u\n"
		"configured_current_ua=%u\n"
		"cv_selector=%u\n"
		"battery_ov_selector=%u\n"
		"vbus_ov_selector=%u\n",
		!!(top & BIT(4)),
		!!(con1 & BIT(12)),
		!!(con0 & BIT(4)),
		!!(con0 & MT6357_VBAT_CV_EN),
		!!(con1 & MT6357_HWCV_EN),
		!!(con1 & MT6357_CSDAC_MODE),
		!!(con1 & MT6357_CSDAC_EN),
		!!(con1 & MT6357_ULC_DET_EN),
		!!(con0 & MT6357_VBAT_OV_EN),
		!!(con0 & BIT(11)),
		!!(top & BIT(2)),
		!!(con2 & BIT(4)),
		bat->hw_shutdown_fault ? 1U : 0U,
		!!(con9 & BIT(6)),
		!!(top & BIT(0)),
		(con9 >> 2) & 0xf,
		con0 & 0xf,
		mt6357_ichg_table[con0 & 0xf],
		cv & 0x1f,
		(ov >> 11) & 0x7,
		(ov >> 6) & 0x1f);

out:
	mutex_unlock(&bat->charge_lock);
	return ret;
}

static DEVICE_ATTR_RO(charger_hw);

static ssize_t charge_status_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	time64_t now_sec = ktime_get_boottime_seconds();
	unsigned int con1 = 0, con5 = 0;
	struct mt6357_charge_sample s;
	ssize_t len;
	int ret;

	mutex_lock(&bat->charge_lock);
	s = bat->last_sample;
	ret = regmap_read(bat->regmap, MT6357_CHR_CON1, &con1);
	if (!ret)
		ret = regmap_read(bat->regmap, MT6357_CHR_TOP_CON5, &con5);
	if (ret) {
		mutex_unlock(&bat->charge_lock);
		return ret;
	}
	len = sysfs_emit(buf,
		"state=%s\nkilled=%d\nkill_stored=%d\nkill_reason=%s\nabnormal_after_kill=%s\nlast_reset=%s\n"
		"auto=%d\nvalid=%d\nusb=%d\nsource=%s\ncharger_on=%d\nvbat_uv=%d\ngauge_ua=%d\npath_ua=%d\ntemp_0p1c=%d\nvbus_uv=%d\n"
		"cv_selector=%u\njeita_zone=%d\ncharge_sec=%u\ntopoff_sec=%u\nfull_reason=%s\nsag_count=%lu\n"
		"unplug_events=%lu\nwatchdog_expiries=%lu\npasses=%lu\npass_age_sec=%lld\ntemp_limit_0p1c=%d\n"
		"start_ms=%d\ncurrent_ms=%d\n",
		mt6357_state_name(bat, now_sec), vortex_v3_charge_killed(), vortex_v3_charge_kill_stored(),
		bat->trip == VORTEX_TRIP_NONE && vortex_v3_charge_killed() ?
			"kept_from_before_restart" : mt6357_trip_names[bat->trip],
		mt6357_trip_names[bat->late_trip], vortex_v3_reset_reason(),
		bat->charge_auto, s.valid, s.online, !s.online ? "none" :
			atomic_read(&mt6357_usb_host) ? "computer" : bat->plain_charger ? "charger" : "unknown", !!(con1 & MT6357_CHR_EN), s.vbat_uv, bat->last_gauge_ua,
		bat->vl_last_ichg_ua, s.compensated_temp, s.vbus_uv, (unsigned int)(con5 & MT6357_VBAT_CV_VTH),
		bat->vl_ctx.jeita_zone, bat->vl_ctx.total_charge_sec, bat->vl_ctx.topoff_sec,
		bat->vl_ctx.batfull_reason == MT6357_VL_FULL_NORMAL_CURRENT ? "current" :
		bat->vl_ctx.batfull_reason == MT6357_VL_FULL_TOPOFF_TIMEOUT ? "time" : "none",
		bat->sag_count, bat->chrdet_irq_count, bat->watchdog_irq_count, bat->sample_count,
		(long long)(now_sec - bat->shadow_last_sec), bat->guard_temp_limit_0p1c,
		bat->start_ms, bat->current_ms);
	mutex_unlock(&bat->charge_lock);
	return len;
}

static DEVICE_ATTR_RO(charge_status);

static ssize_t charge_kill_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n", vortex_v3_charge_killed());
}

/* One way only: there is no value that clears it. */
static ssize_t charge_kill_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);

	if (!sysfs_streq(buf, "1"))
		return -EPERM;
	mutex_lock(&bat->charge_lock);
	mt6357_kill_charging(bat, VORTEX_TRIP_USER);
	mutex_unlock(&bat->charge_lock);
	return count;
}

static DEVICE_ATTR_RW(charge_kill);

static ssize_t charge_auto_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(bat->charge_auto));
}

/* An ordinary pause, back on after every boot; not the kill switch. */
static ssize_t charge_auto_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	bool on;
	int ret = kstrtobool(buf, &on);

	if (ret)
		return ret;
	mutex_lock(&bat->charge_lock);
	bat->charge_auto = on;
	if (!on && !bat->supervised_auth_until_sec) {
		bat->hw_charge_authorized = false;
		bat->vl_pulse_active = false;
		ret = mt6357_charger_disable(bat);
	}
	if (bat->monitoring)
		mod_delayed_work(system_wq, &bat->charge_work, 0);
	mutex_unlock(&bat->charge_lock);
	return ret ?: count;
}

static DEVICE_ATTR_RW(charge_auto);

static ssize_t charge_temp_limit_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(bat->guard_temp_limit_0p1c));
}

/* The kill switch's temperature limit in 0.1 C. It can be lowered (to test the trip) and put back, never raised. */
static ssize_t charge_temp_limit_store(struct device *dev, struct device_attribute *attr, const char *buf,
				       size_t count)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	int limit;
	int ret = kstrtoint(buf, 10, &limit);

	if (ret)
		return ret;
	if (limit < 0 || limit > MT6357_GUARD_TEMP_0P1C)
		return -ERANGE;
	mutex_lock(&bat->charge_lock);
	bat->guard_temp_limit_0p1c = limit;
	mutex_unlock(&bat->charge_lock);
	return count;
}

static DEVICE_ATTR_RW(charge_temp_limit);

static struct attribute *mt6357_battery_attrs[] = {
	&dev_attr_charge_status.attr,
	&dev_attr_charge_kill.attr,
	&dev_attr_charge_auto.attr,
	&dev_attr_charge_temp_limit.attr,
	&dev_attr_charge_blockers.attr,
	&dev_attr_fg_snapshot.attr,
	&dev_attr_fg_hw.attr,
	&dev_attr_soc_diag.attr,
	&dev_attr_charge_fsm_shadow.attr,
	&dev_attr_vendor_linear_shadow.attr,
	&dev_attr_charge_supervised_auth_sec.attr,
	&dev_attr_charge_shadow_auth_sec.attr,
	&dev_attr_charge_samples.attr,
	&dev_attr_charge_control_error.attr,
	&dev_attr_watchdog_test_phase.attr,
	&dev_attr_watchdog_test_error.attr,
	&dev_attr_usb_budget_ma.attr,
	&dev_attr_charge_decision.attr,
	&dev_attr_charger_config.attr,
	&dev_attr_charger_hw.attr,
	&dev_attr_chrwdt_cutoff_test.attr,
	&dev_attr_pmic_wdtrstb.attr,
	NULL,
};

static const struct attribute_group mt6357_battery_group = {
	.attrs = mt6357_battery_attrs,
};

static enum power_supply_property battery_props[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CAPACITY_LEVEL,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
};

static enum power_supply_property usb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
};

static int mt6357_battery_get_property(
	struct power_supply *psy,
	enum power_supply_property prop,
	union power_supply_propval *val)
{
	struct mt6357_battery *bat =
		power_supply_get_drvdata(psy);
	unsigned int reg, charger;
	int raw, ret;

	switch (prop) {
	case POWER_SUPPLY_PROP_PRESENT:
		ret = regmap_read(bat->regmap,
			MT6357_BATON_ANA_CON0, &reg);
		if (ret)
			return ret;

		val->intval = !!(reg & BIT(0)) &&
			!(reg & MT6357_BATON_UNDET);
		return 0;

	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = iio_read_channel_raw(bat->batadc, &raw);
		if (ret < 0)
			return ret;

		val->intval = div_s64(
			(s64)raw * 5400000, 32768);
		return 0;


	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return mt6357_read_current(bat, &val->intval);

	case POWER_SUPPLY_PROP_TEMP:
		return mt6357_read_temperature(
			bat, &raw, &val->intval);

	case POWER_SUPPLY_PROP_STATUS:
		ret = regmap_read(bat->regmap,
			MT6357_CHR_TOP_CON0, &reg);
		if (ret)
			return ret;

		ret = regmap_read(bat->regmap,
			MT6357_CHR_CON1, &charger);
		if (ret)
			return ret;

		if (!(reg & MT6357_CHRDET))
			val->intval =
				POWER_SUPPLY_STATUS_DISCHARGING;
		else if (bat->vl_ctx.batfull_latched)
			val->intval =
				POWER_SUPPLY_STATUS_FULL;
		else if (!READ_ONCE(bat->stalled) && ((charger & MT6357_CHR_EN) || bat->vl_pulse_active))
			val->intval =
				POWER_SUPPLY_STATUS_CHARGING;
		else
			val->intval =
				POWER_SUPPLY_STATUS_NOT_CHARGING;

		return 0;

	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		return 0;

	case POWER_SUPPLY_PROP_CAPACITY: {
		bool valid;
		int soc_0p1pct;

		mutex_lock(&bat->soc_lock);
		valid = bat->soc_valid;
		soc_0p1pct = bat->soc_state.soc_0p1pct;
		mutex_unlock(&bat->soc_lock);

		if (!valid)
			return -ENODATA;

		val->intval = clamp((soc_0p1pct + 5) / 10, 0, 100);
		return 0;
	}

	case POWER_SUPPLY_PROP_CAPACITY_LEVEL: {
		bool valid;
		int pct;

		mutex_lock(&bat->soc_lock);
		valid = bat->soc_valid;
		pct = (bat->soc_state.soc_0p1pct + 5) / 10;
		mutex_unlock(&bat->soc_lock);

		if (!valid)
			return -ENODATA;

		if (pct >= 98)
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_FULL;
		else if (pct >= 75)
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_HIGH;
		else if (pct >= 20)
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_NORMAL;
		else if (pct >= 5)
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_LOW;
		else
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_CRITICAL;
		return 0;
	}

	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = VORTEX_V3_DESIGN_CAPACITY_UAH;
		return 0;

	default:
		return -EINVAL;
	}
}

static int mt6357_usb_get_property(
	struct power_supply *psy,
	enum power_supply_property prop,
	union power_supply_propval *val)
{
	struct mt6357_battery *bat =
		power_supply_get_drvdata(psy);
	unsigned int reg;
	int ret;


	if (prop == POWER_SUPPLY_PROP_VOLTAGE_NOW) {
		int raw;

		ret = iio_read_channel_raw(bat->vcdt, &raw);
		if (ret < 0)
			return ret;

		val->intval = div_s64(
			(s64)raw * 1800000 * 369,
			4096 * 39);
		return 0;
	}

	if (prop != POWER_SUPPLY_PROP_ONLINE)
		return -EINVAL;

	ret = regmap_read(bat->regmap,
		MT6357_CHR_TOP_CON0, &reg);
	if (ret)
		return ret;

	val->intval = !!(reg & MT6357_CHRDET);
	return 0;
}

static const struct power_supply_desc battery_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = battery_props,
	.num_properties = ARRAY_SIZE(battery_props),
	.get_property = mt6357_battery_get_property,
};

static const struct power_supply_desc usb_desc = {
	.name = "usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = usb_props,
	.num_properties = ARRAY_SIZE(usb_props),
	.get_property = mt6357_usb_get_property,
};

static int mt6357_battery_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct power_supply_config cfg = {};
	int ret;
	struct mt6357_battery *bat;

	bat = devm_kzalloc(dev, sizeof(*bat), GFP_KERNEL);
	if (!bat)
		return -ENOMEM;

	bat->regmap = dev_get_regmap(
		dev->parent->parent, NULL);

	if (!bat->regmap)
		return -ENODEV;

	mutex_init(&bat->fg_lock);
	mutex_init(&bat->charge_lock);
	mutex_init(&bat->soc_lock);

	/*
	 * Establish a verified disabled state before acquiring
	 * sensors or registering power supply devices.
	 */
	mutex_lock(&bat->charge_lock);
	ret = mt6357_charger_disable(bat);
	mutex_unlock(&bat->charge_lock);

	if (ret)
		return dev_err_probe(dev, ret,
			"Cannot establish safe charger state\n");

	/* The kill switch outlives a forced restart: know it before anything can charge. */
	ret = vortex_v3_reset_ready(bat->regmap);
	if (ret)
		return dev_err_probe(dev, ret, "No reset record yet\n");

	vortex_guard_init(&bat->guard);
	bat->guard_temp_limit_0p1c = MT6357_GUARD_TEMP_0P1C;
	bat->charge_auto = true;
	init_waitqueue_head(&bat->stall_wait);

	/* Match vendor fgauge_initial(): clear FG_SON_SLP_EN. */
	mutex_lock(&bat->fg_lock);
	ret = regmap_update_bits(bat->regmap,
		MT6357_FGADC_CON0, FG_CON0_SON_SLP_EN, 0);
	mutex_unlock(&bat->fg_lock);
	if (ret)
		return dev_err_probe(dev, ret,
			"Cannot configure FGADC sleep mode\n");

	bat->batadc = devm_iio_channel_get(dev, "batadc");

	if (IS_ERR(bat->batadc))
		return dev_err_probe(dev, PTR_ERR(bat->batadc),
			"Cannot acquire battery ADC\n");

	bat->isense = devm_iio_channel_get(dev, "isense");
	if (IS_ERR(bat->isense))
		bat->isense = NULL;


	INIT_DELAYED_WORK(&bat->wdt_cut_work, mt6357_wdt_cut_worker);
	INIT_DELAYED_WORK(&bat->charge_work,
		mt6357_charge_worker);
	INIT_DELAYED_WORK(&bat->start_work, mt6357_start_worker);
	mt6357_power_arrived(bat, 0);	/* counted from the start of the kernel */
	mt6357_vl_init(&bat->vl_ctx);	/* without it the temperature zone starts below 0 C */

	bat->candidate_selector = -1;

	bat->blockers = MT6357_BLOCK_SENSOR |
		MT6357_BLOCK_DISABLED |
		MT6357_BLOCK_SOURCE |
		MT6357_BLOCK_PROFILE;

	bat->vcdt = devm_iio_channel_get(dev, "vcdt");
	if (IS_ERR(bat->vcdt))
		return dev_err_probe(dev, PTR_ERR(bat->vcdt),
			"Cannot acquire VBUS ADC\n");

	bat->bat_temp = devm_iio_channel_get(dev, "bat-temp");
	if (IS_ERR(bat->bat_temp))
		return dev_err_probe(dev, PTR_ERR(bat->bat_temp),
			"Cannot acquire thermistor ADC\n");

	cfg.drv_data = bat;
	cfg.fwnode = dev_fwnode(dev);

	bat->battery = devm_power_supply_register(
		dev, &battery_desc, &cfg);

	if (IS_ERR(bat->battery))
		return PTR_ERR(bat->battery);

	bat->usb = devm_power_supply_register(
		dev, &usb_desc, &cfg);

	if (IS_ERR(bat->usb))
		return PTR_ERR(bat->usb);


	platform_set_drvdata(pdev, bat);

	bat->config_diagnostic = device_property_read_bool(
		dev, "vortex,charger-config-diagnostic");

	ret = mt6357_request_charger_irqs(pdev, bat);
	if (ret)
		return dev_err_probe(dev, ret,
			"Cannot register charger interrupts\n");

	ret = devm_device_add_group(dev, &mt6357_battery_group);
	if (ret)
		return ret;


	mt6357_monitor_start(bat);

	dev_info(dev, "MT6357 battery monitoring initialized\n");

	return 0;
}

static void mt6357_battery_remove(struct platform_device *pdev)
{
	struct mt6357_battery *bat = platform_get_drvdata(pdev);

	mt6357_monitor_stop(bat);

	if (bat->control_error)
		dev_crit(&pdev->dev,
			"Charger shutdown verification failed: %d\n",
			bat->control_error);
}

static void mt6357_battery_shutdown(struct platform_device *pdev)
{
	struct mt6357_battery *bat = platform_get_drvdata(pdev);

	mt6357_monitor_stop(bat);
	mt6357_soc_save(bat);

	if (bat->control_error)
		dev_crit(&pdev->dev,
			"Charger shutdown verification failed: %d\n",
			bat->control_error);
	else if (vortex_v3_reset_orderly())
		dev_err(&pdev->dev, "The next boot will not see this as an orderly restart\n");
}

static int mt6357_battery_suspend(struct device *dev)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	int ret;

	mt6357_monitor_stop(bat);

	mutex_lock(&bat->charge_lock);
	ret = bat->control_error;
	mutex_unlock(&bat->charge_lock);

	if (ret) {
		dev_err(dev,
			"Cannot verify charger shutdown: %d\n",
			ret);

		mt6357_monitor_start(bat);
		return ret;
	}

	return 0;
}

static int mt6357_battery_resume(struct device *dev)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);

	mt6357_power_arrived(bat, ktime_get_boottime());
	mt6357_monitor_start(bat);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6357_battery_pm_ops,
	mt6357_battery_suspend, mt6357_battery_resume);

static const struct of_device_id mt6357_battery_of_match[] = {
	{ .compatible = "mediatek,mt6357-battery" },
	{}
};
MODULE_DEVICE_TABLE(of, mt6357_battery_of_match);

static struct platform_driver mt6357_battery_driver = {
	.probe = mt6357_battery_probe,
	.remove = mt6357_battery_remove,
	.shutdown = mt6357_battery_shutdown,
	.driver = {
		.name = "mt6357-battery",
		.pm = pm_sleep_ptr(&mt6357_battery_pm_ops),
		.of_match_table = mt6357_battery_of_match,
	},
};

module_platform_driver(mt6357_battery_driver);

MODULE_DESCRIPTION("MediaTek MT6357 battery monitoring");
MODULE_LICENSE("GPL");
