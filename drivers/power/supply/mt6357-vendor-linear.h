/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Vortex V3 vendor-derived MT6357 linear charging algorithm.
 *
 * Ported from MediaTek mtk_linear_charging.c & mt6357_charger.c
 * (Copyright (C) 2017 MediaTek Inc., GPL-2.0) and Vortex V3 vendor-live.dts
 * /charger parameters, adapted for mainline Linux 6.18.67 & host testing.
 *
 * Intentional safety differences from stock 4.14.186:
 *  - Physical activation remains strictly gated by caller authorization
 *    (default disabled, CHR_EN=0).
 *  - Supports conservative diagnostic caps (e.g. 4.10 V / 70 mA) without
 *    silently adopting stock 4.40 V / 450 mA limits.
 */
#ifndef MT6357_VENDOR_LINEAR_H
#define MT6357_VENDOR_LINEAR_H

enum mt6357_vl_state {
	MT6357_VL_IDLE = 0,
	MT6357_VL_CC,
	MT6357_VL_TOPOFF,
	MT6357_VL_BATFULL,
	MT6357_VL_ERROR,
};

enum mt6357_vl_jeita_zone {
	MT6357_JEITA_BELOW_T0 = 0,
	MT6357_JEITA_T0_TO_T1,
	MT6357_JEITA_T1_TO_T2,
	MT6357_JEITA_T2_TO_T3,
	MT6357_JEITA_T3_TO_T4,
	MT6357_JEITA_ABOVE_T4,
};

struct mt6357_vl_config {
	int battery_cv_uv;		/* Stock DTS: 4400000; diag cap: 4100000 */
	int topoff_uv;			/* CC -> TOPOFF unloaded VBAT threshold */
	int recharge_uv;		/* BATFULL -> CC recharge threshold */
	int min_vbus_uv;		/* Stock DTS: 4600000 */
	int max_vbus_uv;		/* Stock DTS: 6500000 */
	int max_ichg_ua;		/* Caller-capped ICHG (diag: 70000, stock: 450000) */
	int term_current_ua;		/* TOPOFF termination current */
	unsigned int topoff_timeout_sec;/* Vendor topoff safety window */
	unsigned int max_charge_sec;	/* Total charging safety timeout */
	/* Vendor-live.dts JEITA thresholds (0.1 deg C) */
	int t0_0p1c;			/* 0 */
	int t1_0p1c;			/* 0 */
	int t2_0p1c;			/* 100 (10 C) */
	int t2_hyst_0p1c;		/* 160 (16 C) */
	int t3_0p1c;			/* 450 (45 C) */
	int t3_hyst_0p1c;		/* 390 (39 C) */
	int t4_0p1c;			/* 500 (50 C) */
	int t4_hyst_0p1c;		/* 470 (47 C) */
	int cv_t1_t2_uv;		/* 4240000 */
	int cv_t2_t3_uv;		/* 4340000 (clamped by battery_cv_uv) */
	int cv_t3_t4_uv;		/* 4240000 */
};

struct mt6357_vl_input {
	int valid;
	int present;
	int online;
	int authorized;
	int source_valid;
	int hw_fault;
	int wdt_fault;
	int vbus_uv;
	int vbat_unloaded_uv;		/* Measured during 1s pulse or idle */
	int ichg_ua;			/* Positive charging current */
	int temp_0p1c;
	int usb_budget_ua;
	int unloaded_pulse_active;
	int ichg_valid;
};

struct mt6357_vl_action {
	int enable_hw_charger;		/* 1 = enable pass-FET, 0 = disable */
	int request_unloaded_pulse;	/* 1 = vendor 1s off-pulse for VBAT check */
	int kick_wdt;			/* 1 = refresh 32s CHRWDT */
	int target_ichg_ua;
	int target_cv_uv;
	enum mt6357_vl_state state;
	enum mt6357_vl_jeita_zone jeita_zone;
};

enum mt6357_vl_term_reset_reason {
	MT6357_VL_RESET_NONE = 0,
	MT6357_VL_RESET_ABOVE_THRESH = 1,
	MT6357_VL_RESET_STATE_ENTRY = 2,
	MT6357_VL_RESET_DISCONNECT = 3,
	MT6357_VL_RESET_FAULT_UNAUTH = 4,
	MT6357_VL_RESET_TIMEOUT = 5,
	MT6357_VL_RESET_INVALID_ADC = 6,
	MT6357_VL_RESET_NEG_ICHG = 7,
};

enum mt6357_vl_batfull_reason {
	MT6357_VL_FULL_NONE = 0,
	MT6357_VL_FULL_NORMAL_CURRENT = 1,
	MT6357_VL_FULL_TOPOFF_TIMEOUT = 2,
};

struct mt6357_vl_ctx {
	enum mt6357_vl_state state;
	enum mt6357_vl_jeita_zone jeita_zone;
	unsigned int total_charge_sec;
	unsigned int topoff_sec;
	unsigned int pulse_accum_sec;
	unsigned int full_check_count;
	unsigned int term_sample_accum_sec;
	unsigned int last_term_reset_reason;
	int batfull_latched;
	unsigned int batfull_reason;
	int safety_timeout_latched;
};

static inline void mt6357_vl_init(struct mt6357_vl_ctx *ctx)
{
	ctx->state = MT6357_VL_IDLE;
	ctx->jeita_zone = MT6357_JEITA_T2_TO_T3;
	ctx->total_charge_sec = 0;
	ctx->topoff_sec = 0;
	ctx->pulse_accum_sec = 0;
	ctx->safety_timeout_latched = 0;
}

static inline enum mt6357_vl_jeita_zone mt6357_vl_jeita_update(
	enum mt6357_vl_jeita_zone prev,
	const struct mt6357_vl_config *cfg,
	int temp_0p1c)
{
	if (temp_0p1c >= cfg->t4_0p1c)
		return MT6357_JEITA_ABOVE_T4;
	if (prev == MT6357_JEITA_ABOVE_T4 && temp_0p1c >= cfg->t4_hyst_0p1c)
		return MT6357_JEITA_ABOVE_T4;

	if (temp_0p1c >= cfg->t3_0p1c)
		return MT6357_JEITA_T3_TO_T4;
	if (prev == MT6357_JEITA_T3_TO_T4 && temp_0p1c >= cfg->t3_hyst_0p1c)
		return MT6357_JEITA_T3_TO_T4;

	if (temp_0p1c < cfg->t0_0p1c)
		return MT6357_JEITA_BELOW_T0;

	if (temp_0p1c < cfg->t2_0p1c)
		return MT6357_JEITA_T1_TO_T2;
	if (prev == MT6357_JEITA_T1_TO_T2 && temp_0p1c < cfg->t2_hyst_0p1c)
		return MT6357_JEITA_T1_TO_T2;

	return MT6357_JEITA_T2_TO_T3;
}

static inline int mt6357_vl_jeita_cv(const struct mt6357_vl_config *cfg,
				     enum mt6357_vl_jeita_zone z)
{
	int cv = cfg->battery_cv_uv;

	if (z == MT6357_JEITA_T1_TO_T2 && cfg->cv_t1_t2_uv < cv)
		cv = cfg->cv_t1_t2_uv;
	else if (z == MT6357_JEITA_T2_TO_T3 && cfg->cv_t2_t3_uv < cv)
		cv = cfg->cv_t2_t3_uv;
	else if (z == MT6357_JEITA_T3_TO_T4 && cfg->cv_t3_t4_uv < cv)
		cv = cfg->cv_t3_t4_uv;
	return cv;
}

static inline void mt6357_vl_step(struct mt6357_vl_ctx *ctx,
				  const struct mt6357_vl_config *cfg,
				  const struct mt6357_vl_input *in,
				  unsigned int dt_sec,
				  struct mt6357_vl_action *act)
{
	int ichg;

	act->enable_hw_charger = 0;
	act->request_unloaded_pulse = 0;
	act->kick_wdt = 0;
	act->target_ichg_ua = 0;
	act->target_cv_uv = cfg->battery_cv_uv;

	/* Valid physical VBUS disconnect clears latched FULL and timeout. */
	if (in->valid && !in->online) {
		ctx->state = MT6357_VL_IDLE;
		ctx->total_charge_sec = 0;
		ctx->topoff_sec = 0;
		ctx->pulse_accum_sec = 0;
		ctx->full_check_count = 0;
		ctx->term_sample_accum_sec = 0;
		ctx->batfull_latched = 0;
		ctx->batfull_reason = MT6357_VL_FULL_NONE;
		ctx->safety_timeout_latched = 0;
		act->state = ctx->state;
		act->jeita_zone = ctx->jeita_zone;
		return;
	}

	/* Sensor, presence, hardware, watchdog, or VBUS fault -> ERROR. */
	if (!in->valid || !in->present || in->hw_fault || in->wdt_fault ||
	    in->vbus_uv < cfg->min_vbus_uv || in->vbus_uv > cfg->max_vbus_uv) {
		ctx->state = MT6357_VL_ERROR;
		act->state = ctx->state;
		act->jeita_zone = ctx->jeita_zone;
		return;
	}

	ctx->jeita_zone = mt6357_vl_jeita_update(ctx->jeita_zone, cfg, in->temp_0p1c);
	act->jeita_zone = ctx->jeita_zone;

	if (ctx->jeita_zone == MT6357_JEITA_BELOW_T0 ||
	    ctx->jeita_zone == MT6357_JEITA_ABOVE_T4) {
		ctx->state = MT6357_VL_ERROR;
		act->state = ctx->state;
		return;
	}

	if (ctx->safety_timeout_latched) {
		ctx->state = MT6357_VL_ERROR;
		act->state = ctx->state;
		return;
	}

	if (!in->authorized || !in->source_valid || in->usb_budget_ua <= 0) {
		ctx->state = MT6357_VL_IDLE;
		act->state = ctx->state;
		return;
	}

	/* Recover from IDLE/ERROR: preserve BATFULL latch across transient auth/source/fault events. */
	if (ctx->state == MT6357_VL_IDLE || ctx->state == MT6357_VL_ERROR) {
		if (ctx->batfull_latched) {
			if (in->vbat_unloaded_uv <= cfg->recharge_uv) {
				ctx->batfull_latched = 0;
				ctx->batfull_reason = MT6357_VL_FULL_NONE;
				ctx->state = MT6357_VL_CC;
				ctx->total_charge_sec = 0;	/* a new charge */
			} else {
				ctx->state = MT6357_VL_BATFULL;
			}
		} else {
			ctx->state = MT6357_VL_CC;
		}
		ctx->topoff_sec = 0;
		ctx->pulse_accum_sec = 0;
		ctx->full_check_count = 0;
		ctx->term_sample_accum_sec = 0;
	}

	if (ctx->state == MT6357_VL_BATFULL) {
		if (in->vbat_unloaded_uv <= cfg->recharge_uv) {
			ctx->batfull_latched = 0;
			ctx->batfull_reason = MT6357_VL_FULL_NONE;
			ctx->state = MT6357_VL_CC;
			ctx->total_charge_sec = 0;
			ctx->topoff_sec = 0;
			ctx->pulse_accum_sec = 0;
		} else {
			act->state = ctx->state;
			return;
		}
	}

	/* Safety timeout check. */
	if (ctx->total_charge_sec > ~0U - dt_sec)
		ctx->total_charge_sec = ~0U;
	else
		ctx->total_charge_sec += dt_sec;

	if (cfg->max_charge_sec > 0 && ctx->total_charge_sec >= cfg->max_charge_sec) {
		ctx->safety_timeout_latched = 1;
		ctx->state = MT6357_VL_ERROR;
		act->state = ctx->state;
		return;
	}

	/* Vendor 10-second cycle: request 1s unloaded VBAT check ONLY during CHR_CC (not TOPOFF). */
	if (ctx->state == MT6357_VL_CC) {
		ctx->pulse_accum_sec += dt_sec;
		if (ctx->pulse_accum_sec >= 10) {
			ctx->pulse_accum_sec = 0;
			act->request_unloaded_pulse = 1;
		}
	} else {
		ctx->pulse_accum_sec = 0;
	}

	/* CC -> TOPOFF transition on unloaded VBAT. */
	if (ctx->state == MT6357_VL_CC && in->vbat_unloaded_uv >= cfg->topoff_uv) {
		ctx->state = MT6357_VL_TOPOFF;
		ctx->topoff_sec = 0;
		ctx->full_check_count = 0;
		ctx->term_sample_accum_sec = 0;
		ctx->last_term_reset_reason = MT6357_VL_RESET_STATE_ENTRY;
	} else if (ctx->state == MT6357_VL_TOPOFF) {
		ctx->topoff_sec += dt_sec;
		ctx->term_sample_accum_sec += dt_sec;
		if (!in->unloaded_pulse_active && ctx->term_sample_accum_sec >= 10) {
			ctx->term_sample_accum_sec = 0;
			if (!in->ichg_valid) {
				ctx->full_check_count = 0;
				ctx->last_term_reset_reason = MT6357_VL_RESET_INVALID_ADC;
			} else if (in->ichg_ua < 0) {
				ctx->full_check_count = 0;
				ctx->last_term_reset_reason = MT6357_VL_RESET_NEG_ICHG;
			} else if (in->ichg_ua > cfg->term_current_ua) {
				ctx->full_check_count = 0;
				ctx->last_term_reset_reason = MT6357_VL_RESET_ABOVE_THRESH;
			} else {
				ctx->full_check_count++;
				if (ctx->full_check_count >= 6) {
					ctx->full_check_count = 0;
					ctx->batfull_latched = 1;
					ctx->batfull_reason = MT6357_VL_FULL_NORMAL_CURRENT;
					ctx->state = MT6357_VL_BATFULL;
					act->state = ctx->state;
					return;
				}
			}
		}
		if (cfg->topoff_timeout_sec > 0 &&
		    ctx->topoff_sec >= cfg->topoff_timeout_sec) {
			ctx->full_check_count = 0;
			ctx->batfull_latched = 1;
			ctx->batfull_reason = MT6357_VL_FULL_TOPOFF_TIMEOUT;
			ctx->last_term_reset_reason = MT6357_VL_RESET_TIMEOUT;
			ctx->state = MT6357_VL_BATFULL;
			act->state = ctx->state;
			return;
		}
	}

	ichg = in->usb_budget_ua;
	if (ichg > cfg->max_ichg_ua)
		ichg = cfg->max_ichg_ua;

	act->enable_hw_charger = 1;
	act->kick_wdt = 1;
	act->target_ichg_ua = ichg;
	act->target_cv_uv = mt6357_vl_jeita_cv(cfg, ctx->jeita_zone);
	act->state = ctx->state;
}

#endif
