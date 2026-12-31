// SPDX-License-Identifier: GPL-2.0-only

#ifndef MT6357_CHARGE_POLICY_H
#define MT6357_CHARGE_POLICY_H

enum mt6357_charge_block {
	MT6357_BLOCK_SENSOR	= 1U << 0,
	MT6357_BLOCK_ABSENT	= 1U << 1,
	MT6357_BLOCK_NO_USB	= 1U << 2,
	MT6357_BLOCK_VBUS	= 1U << 3,
	MT6357_BLOCK_VBAT	= 1U << 4,
	MT6357_BLOCK_TEMP	= 1U << 5,
	MT6357_BLOCK_WATCHDOG	= 1U << 6,
	MT6357_BLOCK_HW_FAULT	= 1U << 7,
	MT6357_BLOCK_SOURCE	= 1U << 8,
	MT6357_BLOCK_DISABLED	= 1U << 9,
	MT6357_BLOCK_PROFILE	= 1U << 10,
};

struct mt6357_charge_sample {
	int valid;
	int present;
	int online;
	int vbat_uv;
	int vbus_uv;
	int current_ua;
	int raw_temp;
	int compensated_temp;
	int watchdog_fault;
	int hardware_fault;
	int source_valid;
	int profile_valid;
	int enabled;
};

/*
 * Preliminary diagnostic envelope only.
 * These are not validated battery charging limits.
 */
static inline unsigned int mt6357_charge_evaluate(
	const struct mt6357_charge_sample *s)
{
	unsigned int blocked = 0;

	if (!s->valid)
		blocked |= MT6357_BLOCK_SENSOR;

	if (!s->present)
		blocked |= MT6357_BLOCK_ABSENT;

	if (!s->online)
		blocked |= MT6357_BLOCK_NO_USB;

	if (s->vbus_uv < 4600000 ||
	    s->vbus_uv > 5500000)
		blocked |= MT6357_BLOCK_VBUS;

	if (s->vbat_uv < 3300000 ||
	    s->vbat_uv >= 4200000)
		blocked |= MT6357_BLOCK_VBAT;

	if (s->raw_temp < 100 ||
	    s->raw_temp > 400 ||
	    s->compensated_temp < 100 ||
	    s->compensated_temp > 400)
		blocked |= MT6357_BLOCK_TEMP;

	if (s->watchdog_fault)
		blocked |= MT6357_BLOCK_WATCHDOG;

	if (s->hardware_fault)
		blocked |= MT6357_BLOCK_HW_FAULT;

	if (!s->source_valid)
		blocked |= MT6357_BLOCK_SOURCE;

	if (!s->profile_valid)
		blocked |= MT6357_BLOCK_PROFILE;

	if (!s->enabled)
		blocked |= MT6357_BLOCK_DISABLED;

	return blocked;
}

/*
 * USB 2.0 host source eligibility.
 * This does not authorize battery charging.
 */
static inline int mt6357_usb_source_eligible(
	const struct mt6357_charge_sample *s,
	unsigned int budget_ma,
	int configured)
{
	return s->valid &&
		s->online &&
		configured &&
		budget_ma > 100 &&
		budget_ma <= 500 &&
		s->vbus_uv >= 4600000 &&
		s->vbus_uv <= 5500000;
}

#define MT6357_PLAIN_CHARGER_MA		500
/* A host sets the phone up within a few seconds of a connection; a source silent for longer is called a charger. */
#define MT6357_PLAIN_CHARGER_SEC	15

/*
 * Power on USB and no host that has set the phone up: a plain charger, a computer that has not got round to it yet, or one
 * that went to sleep or dropped the phone and left the power on. Stock draws the same current from all of them at once.
 * A supply that cannot give it sags, and that pauses charging.
 */
static inline int mt6357_no_host(int online, int configured)
{
	return online && !configured;
}

/*
 * The same for a while: only names the source.
 * @since: when the wait began, 0 when there is nothing to wait for; kept by the caller.
 */
static inline int mt6357_plain_charger(long long *since, int online, int configured, long long now)
{
	if (!mt6357_no_host(online, configured)) {
		*since = 0;
		return 0;
	}
	if (!*since)
		*since = now;
	return *since && now - *since >= MT6357_PLAIN_CHARGER_SEC;
}

/*
 * MT6357 current selector table, in microamps.
 * Register encoding is the array index.
 */
static const unsigned int mt6357_ichg_table[] = {
	2000000, 1600000, 1500000, 1350000,
	1200000, 1100000, 1000000, 900000,
	800000, 700000, 650000, 550000,
	450000, 300000, 200000, 70000,
};

/*
 * Return the largest supported current not exceeding the limit.
 * Return -1 when no safe selector exists.
 */
static inline int mt6357_select_ichg(unsigned int limit_ua)
{
	unsigned int i;

	for (i = 0; i < sizeof(mt6357_ichg_table) /
			     sizeof(mt6357_ichg_table[0]); i++) {
		if (mt6357_ichg_table[i] <= limit_ua)
			return i;
	}

	return -1;
}

/*
 * Select a charger current within both the available USB budget
 * and the independently validated battery current limit.
 *
 * reserve_ua must include other USB-powered loads and appropriate
 * hardware tolerances.
 */
static inline int mt6357_select_budgeted_ichg(
	unsigned int budget_ma,
	unsigned int reserve_ua,
	unsigned int battery_limit_ua)
{
	unsigned int available_ua;

	/* USB 2.0 development profile only. */
	if (budget_ma <= 100 || budget_ma > 500)
		return -1;

	available_ua = budget_ma * 1000;

	if (reserve_ua >= available_ua)
		return -1;

	available_ua -= reserve_ua;

	if (available_ua > battery_limit_ua)
		available_ua = battery_limit_ua;

	return mt6357_select_ichg(available_ua);
}

enum mt6357_charge_fsm_state {
	MT6357_FSM_IDLE = 0,
	MT6357_FSM_CHARGING,
	MT6357_FSM_FULL,
	MT6357_FSM_SAFETY_TIMEOUT,
	MT6357_FSM_FAULT,
};

struct mt6357_charge_fsm_cfg {
	int topoff_uv;
	int recharge_offset_uv;
	int full_charge_ua;
	unsigned int term_duration_sec;
	unsigned int max_charge_sec;
};

struct mt6357_charge_fsm {
	enum mt6357_charge_fsm_state state;
	unsigned int term_elapsed_sec;
	unsigned int charge_elapsed_sec;
	unsigned int last_blockers;
};

static inline unsigned int mt6357_sat_add_u32(unsigned int a, unsigned int b)
{
	return (a > ~0U - b) ? ~0U : (a + b);
}

static inline enum mt6357_charge_fsm_state mt6357_charge_fsm_step(
	struct mt6357_charge_fsm *fsm,
	const struct mt6357_charge_fsm_cfg *cfg,
	const struct mt6357_charge_sample *s,
	unsigned int dt_sec)
{
	unsigned int blockers = mt6357_charge_evaluate(s);

	fsm->last_blockers = blockers;

	/*
	 * Physical VBUS disconnect resets latched FULL and SAFETY_TIMEOUT states,
	 * but only when backed by a valid sensor measurement.
	 */
	if (s->valid && !s->online) {
		fsm->state = MT6357_FSM_IDLE;
		fsm->term_elapsed_sec = 0;
		fsm->charge_elapsed_sec = 0;
		return fsm->state;
	}

	/*
	 * A latched SAFETY_TIMEOUT must survive temporary USB budget/enumeration
	 * resets (MT6357_BLOCK_SOURCE) and only clears on physical VBUS removal.
	 */
	if (fsm->state == MT6357_FSM_SAFETY_TIMEOUT) {
		if (blockers & (MT6357_BLOCK_HW_FAULT | MT6357_BLOCK_WATCHDOG |
				MT6357_BLOCK_VBUS | MT6357_BLOCK_VBAT |
				MT6357_BLOCK_TEMP | MT6357_BLOCK_SENSOR |
				MT6357_BLOCK_ABSENT))
			fsm->state = MT6357_FSM_FAULT;
		return fsm->state;
	}

	/* Any safety or authorization blocker immediately stops charging. */
	if (blockers != 0) {
		fsm->term_elapsed_sec = 0;
		if (blockers & (MT6357_BLOCK_HW_FAULT | MT6357_BLOCK_WATCHDOG |
				MT6357_BLOCK_VBUS | MT6357_BLOCK_VBAT |
				MT6357_BLOCK_TEMP | MT6357_BLOCK_SENSOR |
				MT6357_BLOCK_ABSENT))
			fsm->state = MT6357_FSM_FAULT;
		else
			fsm->state = MT6357_FSM_IDLE;
		return fsm->state;
	}

	if (fsm->state == MT6357_FSM_FULL) {
		if (s->vbat_uv <= cfg->topoff_uv - cfg->recharge_offset_uv) {
			fsm->state = MT6357_FSM_CHARGING;
			fsm->term_elapsed_sec = 0;
			fsm->charge_elapsed_sec = 0;
		}
		return fsm->state;
	}

	/* Enter or continue active charging. */
	if (fsm->state != MT6357_FSM_CHARGING) {
		fsm->state = MT6357_FSM_CHARGING;
		fsm->term_elapsed_sec = 0;
		fsm->charge_elapsed_sec = 0;
	}

	fsm->charge_elapsed_sec =
		mt6357_sat_add_u32(fsm->charge_elapsed_sec, dt_sec);
	if (cfg->max_charge_sec > 0 &&
	    fsm->charge_elapsed_sec >= cfg->max_charge_sec) {
		fsm->state = MT6357_FSM_SAFETY_TIMEOUT;
		fsm->term_elapsed_sec = 0;
		return fsm->state;
	}

	if (s->vbat_uv >= cfg->topoff_uv &&
	    s->current_ua > 0 && s->current_ua <= cfg->full_charge_ua) {
		fsm->term_elapsed_sec =
			mt6357_sat_add_u32(fsm->term_elapsed_sec, dt_sec);
		if (fsm->term_elapsed_sec >= cfg->term_duration_sec) {
			fsm->state = MT6357_FSM_FULL;
			fsm->term_elapsed_sec = 0;
		}
	} else {
		fsm->term_elapsed_sec = 0;
	}

	return fsm->state;
}

/*
 * Audited MT6357 charger register sequencer (shared between kernel & host tests).
 * Matches vendor mt6357_enable_charging() ordering and upmu_hw.h bitfields,
 * with strict readback verification and automatic rollback on partial failure.
 */
#define MT6357_SEQ_CHR_CON0	0x0b88U
#define MT6357_SEQ_CHR_CON1	0x0b8aU
#define MT6357_SEQ_CHR_CON9	0x0b9aU

#define MT6357_SEQ_CS_EN	(1U << 4)
#define MT6357_SEQ_VBAT_CV_EN	(1U << 7)
#define MT6357_SEQ_CSDAC_MODE	(1U << 7)
#define MT6357_SEQ_HWCV_EN	(1U << 9)
#define MT6357_SEQ_ULC_DET_EN	(1U << 10)
#define MT6357_SEQ_CSDAC_EN	(1U << 11)
#define MT6357_SEQ_CHR_EN	(1U << 12)
#define MT6357_SEQ_CHRWDT_EN	(1U << 6)
#define MT6357_SEQ_CHRWDT_WR	(1U << 7)

struct mt6357_chr_reg_ops {
	int (*update_bits)(void *ctx, unsigned int reg,
			   unsigned int mask, unsigned int val);
	int (*read)(void *ctx, unsigned int reg, unsigned int *val);
};

static inline int mt6357_chr_hw_disable_seq(const struct mt6357_chr_reg_ops *ops,
					    void *ctx)
{
	unsigned int con1 = 0, con9 = 0;
	int ret;

	/*
	 * Fail-closed disable ordering: clear CHR_EN and verify it is 0 in
	 * hardware BEFORE disarming CHRWDT_EN, so watchdog protection remains
	 * active if CHR_EN fails to clear or is stuck high.
	 */
	ret = ops->update_bits(ctx, MT6357_SEQ_CHR_CON1, MT6357_SEQ_CHR_EN, 0);
	if (ret)
		return ret;
	ret = ops->read(ctx, MT6357_SEQ_CHR_CON1, &con1);
	if (ret)
		return ret;
	if (con1 & MT6357_SEQ_CHR_EN)
		return -5; /* -EIO: CHR_EN stuck high, keep WDT armed */

	ret = ops->update_bits(ctx, MT6357_SEQ_CHR_CON9, MT6357_SEQ_CHRWDT_EN, 0);
	if (ret)
		return ret;
	ret = ops->read(ctx, MT6357_SEQ_CHR_CON9, &con9);
	if (ret)
		return ret;
	if (con9 & MT6357_SEQ_CHRWDT_EN)
		return -5; /* -EIO */
	return 0;
}

static inline int mt6357_chr_hw_enable_seq(const struct mt6357_chr_reg_ops *ops,
					   void *ctx)
{
	unsigned int con0 = 0, con1 = 0;
	int ret;

	/* Vendor-ordered enable sequence: CSDAC_MODE -> CS_EN -> ULC_DET -> HWCV -> VBAT_CV -> CSDAC_EN -> CHR_EN */
	ret = ops->update_bits(ctx, MT6357_SEQ_CHR_CON1, MT6357_SEQ_CSDAC_MODE, MT6357_SEQ_CSDAC_MODE);
	if (ret)
		goto fail;
	ret = ops->update_bits(ctx, MT6357_SEQ_CHR_CON0, MT6357_SEQ_CS_EN, MT6357_SEQ_CS_EN);
	if (ret)
		goto fail;
	ret = ops->update_bits(ctx, MT6357_SEQ_CHR_CON1, MT6357_SEQ_ULC_DET_EN, MT6357_SEQ_ULC_DET_EN);
	if (ret)
		goto fail;
	ret = ops->update_bits(ctx, MT6357_SEQ_CHR_CON1, MT6357_SEQ_HWCV_EN, MT6357_SEQ_HWCV_EN);
	if (ret)
		goto fail;
	ret = ops->update_bits(ctx, MT6357_SEQ_CHR_CON0, MT6357_SEQ_VBAT_CV_EN, MT6357_SEQ_VBAT_CV_EN);
	if (ret)
		goto fail;
	ret = ops->update_bits(ctx, MT6357_SEQ_CHR_CON1, MT6357_SEQ_CSDAC_EN, MT6357_SEQ_CSDAC_EN);
	if (ret)
		goto fail;
	ret = ops->update_bits(ctx, MT6357_SEQ_CHR_CON1, MT6357_SEQ_CHR_EN, MT6357_SEQ_CHR_EN);
	if (ret)
		goto fail;

	/* Verify all required bits latched in hardware. */
	ret = ops->read(ctx, MT6357_SEQ_CHR_CON0, &con0);
	if (ret)
		goto fail;
	ret = ops->read(ctx, MT6357_SEQ_CHR_CON1, &con1);
	if (ret)
		goto fail;
	if ((con0 & (MT6357_SEQ_CS_EN | MT6357_SEQ_VBAT_CV_EN)) !=
	    (MT6357_SEQ_CS_EN | MT6357_SEQ_VBAT_CV_EN)) {
		ret = -5;
		goto fail;
	}
	if ((con1 & (MT6357_SEQ_CSDAC_MODE | MT6357_SEQ_ULC_DET_EN |
		     MT6357_SEQ_HWCV_EN | MT6357_SEQ_CSDAC_EN |
		     MT6357_SEQ_CHR_EN)) !=
	    (MT6357_SEQ_CSDAC_MODE | MT6357_SEQ_ULC_DET_EN |
	     MT6357_SEQ_HWCV_EN | MT6357_SEQ_CSDAC_EN |
	     MT6357_SEQ_CHR_EN)) {
		ret = -5;
		goto fail;
	}
	return 0;

fail:
	(void)mt6357_chr_hw_disable_seq(ops, ctx);
	return ret;
}

/*
 * Arm the 32-second hardware charger watchdog and verify it is enabled
 * BEFORE executing the vendor-ordered enable sequence. On any failure,
 * roll back via mt6357_chr_hw_disable_seq(); if rollback itself fails,
 * return -5 (-EIO) so the caller latches a hardware shutdown fault.
 */
#define MT6357_SEQ_CHRWDT_TD_MASK	(0xfU << 2)
#define MT6357_SEQ_CHRWDT_32S		(3U << 2)

static inline int mt6357_chr_hw_arm_and_enable_seq(
	const struct mt6357_chr_reg_ops *ops, void *ctx,
	int *rollback_failed)
{
	unsigned int con9 = 0;
	int ret, rb;

	if (rollback_failed)
		*rollback_failed = 0;

	ret = ops->update_bits(ctx, MT6357_SEQ_CHR_CON9,
			       MT6357_SEQ_CHRWDT_TD_MASK | MT6357_SEQ_CHRWDT_EN |
			       MT6357_SEQ_CHRWDT_WR,
			       MT6357_SEQ_CHRWDT_32S | MT6357_SEQ_CHRWDT_EN |
			       MT6357_SEQ_CHRWDT_WR);
	if (ret)
		goto fail;

	ret = ops->read(ctx, MT6357_SEQ_CHR_CON9, &con9);
	if (ret)
		goto fail;
	if (!(con9 & MT6357_SEQ_CHRWDT_EN)) {
		ret = -5;
		goto fail;
	}

	ret = mt6357_chr_hw_enable_seq(ops, ctx);
	if (ret)
		goto fail;

	return 0;

fail:
	rb = mt6357_chr_hw_disable_seq(ops, ctx);
	if (rb && rollback_failed)
		*rollback_failed = 1;
	return ret;
}

#endif
