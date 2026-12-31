/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Vortex V3 board-specific battery SOC estimator.
 * Generated from artifacts/vortex-v3/charging-mode/vendor-battery-profile.csv.
 * Units: capacity in 0.1 mAh, voltage in 0.1 mV, resistance in 0.1 mOhm.
 */
#ifndef _VORTEX_V3_BATTERY_SOC_H_
#define _VORTEX_V3_BATTERY_SOC_H_

#ifdef __KERNEL__
#include <linux/types.h>
#else
#include <stdint.h>
typedef int64_t s64;
typedef uint16_t u16;
#endif

#define VORTEX_V3_SOC_NUM_TEMPS 4
#define VORTEX_V3_SOC_NUM_POINTS 100
#define VORTEX_V3_DESIGN_CAPACITY_UAH 996400

struct vortex_v3_batt_point {
	u16 discharged_0p1mah;
	u16 voltage_0p1mv;
	u16 resistance_0p1mohm;
};

static const int vortex_v3_profile_temps_c[VORTEX_V3_SOC_NUM_TEMPS] = { -10, 0, 25, 50 };

static const struct vortex_v3_batt_point vortex_v3_batt_profiles[VORTEX_V3_SOC_NUM_TEMPS][VORTEX_V3_SOC_NUM_POINTS] = {
	/* -10 C */
	{
		{ 0, 43892, 15205 },
		{ 101, 43892, 15205 },
		{ 201, 43736, 14879 },
		{ 302, 43525, 14542 },
		{ 403, 43350, 14457 },
		{ 503, 43178, 14242 },
		{ 604, 43012, 14264 },
		{ 705, 42851, 14290 },
		{ 805, 42697, 14183 },
		{ 906, 42542, 14157 },
		{ 1006, 42392, 14054 },
		{ 1107, 42246, 13936 },
		{ 1208, 42101, 13841 },
		{ 1308, 41958, 13807 },
		{ 1409, 41820, 13726 },
		{ 1510, 41685, 13619 },
		{ 1610, 41551, 13523 },
		{ 1711, 41420, 13580 },
		{ 1812, 41285, 13574 },
		{ 1912, 41150, 13506 },
		{ 2013, 41017, 13406 },
		{ 2114, 40891, 13383 },
		{ 2214, 40786, 13338 },
		{ 2315, 40680, 13301 },
		{ 2416, 40564, 13251 },
		{ 2516, 40426, 13115 },
		{ 2617, 40256, 13066 },
		{ 2717, 40071, 13024 },
		{ 2818, 39884, 13014 },
		{ 2919, 39713, 13108 },
		{ 3019, 39572, 12996 },
		{ 3120, 39448, 12924 },
		{ 3221, 39340, 12940 },
		{ 3321, 39248, 13080 },
		{ 3422, 39168, 13129 },
		{ 3523, 39088, 13138 },
		{ 3623, 39007, 13100 },
		{ 3724, 38922, 13005 },
		{ 3825, 38836, 13054 },
		{ 3925, 38752, 13044 },
		{ 4026, 38671, 13091 },
		{ 4127, 38594, 13281 },
		{ 4227, 38517, 13164 },
		{ 4328, 38445, 13281 },
		{ 4428, 38375, 13360 },
		{ 4529, 38308, 13245 },
		{ 4630, 38244, 13313 },
		{ 4730, 38184, 13358 },
		{ 4831, 38126, 13385 },
		{ 4932, 38068, 13406 },
		{ 5032, 38016, 13512 },
		{ 5133, 37963, 13535 },
		{ 5234, 37913, 13579 },
		{ 5334, 37869, 13666 },
		{ 5435, 37829, 13712 },
		{ 5536, 37795, 13835 },
		{ 5636, 37766, 13928 },
		{ 5737, 37740, 13988 },
		{ 5837, 37716, 14116 },
		{ 5938, 37696, 14148 },
		{ 6039, 37675, 14191 },
		{ 6139, 37653, 14255 },
		{ 6240, 37627, 14305 },
		{ 6341, 37603, 14384 },
		{ 6441, 37578, 14463 },
		{ 6542, 37552, 14538 },
		{ 6643, 37526, 14610 },
		{ 6743, 37494, 14541 },
		{ 6844, 37461, 14466 },
		{ 6945, 37427, 14491 },
		{ 7045, 37392, 14760 },
		{ 7146, 37352, 14690 },
		{ 7247, 37311, 14653 },
		{ 7347, 37268, 14620 },
		{ 7448, 37224, 14540 },
		{ 7548, 37172, 14657 },
		{ 7649, 37122, 14759 },
		{ 7750, 37072, 14789 },
		{ 7850, 37020, 14700 },
		{ 7951, 36966, 14610 },
		{ 8052, 36925, 14773 },
		{ 8152, 36887, 14931 },
		{ 8253, 36844, 14762 },
		{ 8354, 36809, 15091 },
		{ 8454, 36767, 15118 },
		{ 8555, 36743, 15410 },
		{ 8656, 36743, 15410 },
		{ 8756, 36743, 15410 },
		{ 8857, 36743, 15410 },
		{ 8958, 36743, 15410 },
		{ 9058, 36743, 15410 },
		{ 9159, 36743, 15410 },
		{ 9259, 36743, 15410 },
		{ 9360, 36743, 15410 },
		{ 9461, 36743, 15410 },
		{ 9561, 36743, 15410 },
		{ 9662, 36743, 15410 },
		{ 9763, 36743, 15410 },
		{ 9863, 36743, 15410 },
		{ 9964, 36743, 15410 },
	},
	/* 0 C */
	{
		{ 0, 43815, 7985 },
		{ 101, 43815, 7985 },
		{ 201, 43672, 7762 },
		{ 302, 43486, 7522 },
		{ 403, 43345, 7442 },
		{ 503, 43204, 7359 },
		{ 604, 43063, 7319 },
		{ 705, 42923, 7259 },
		{ 805, 42782, 7148 },
		{ 906, 42646, 7122 },
		{ 1006, 42512, 7106 },
		{ 1107, 42377, 7079 },
		{ 1208, 42240, 7026 },
		{ 1308, 42104, 6943 },
		{ 1409, 41972, 6910 },
		{ 1510, 41842, 6867 },
		{ 1610, 41713, 6803 },
		{ 1711, 41587, 6792 },
		{ 1812, 41460, 6750 },
		{ 1912, 41334, 6719 },
		{ 2013, 41209, 6704 },
		{ 2114, 41083, 6670 },
		{ 2214, 40956, 6646 },
		{ 2315, 40837, 6623 },
		{ 2416, 40727, 6599 },
		{ 2516, 40623, 6573 },
		{ 2617, 40515, 6560 },
		{ 2717, 40381, 6549 },
		{ 2818, 40216, 6532 },
		{ 2919, 40018, 6497 },
		{ 3019, 39828, 6449 },
		{ 3120, 39661, 6446 },
		{ 3221, 39517, 6468 },
		{ 3321, 39395, 6480 },
		{ 3422, 39298, 6480 },
		{ 3523, 39208, 6509 },
		{ 3623, 39122, 6551 },
		{ 3724, 39037, 6585 },
		{ 3825, 38948, 6608 },
		{ 3925, 38859, 6633 },
		{ 4026, 38773, 6650 },
		{ 4127, 38693, 6652 },
		{ 4227, 38618, 6713 },
		{ 4328, 38547, 6754 },
		{ 4428, 38477, 6784 },
		{ 4529, 38410, 6807 },
		{ 4630, 38348, 6829 },
		{ 4730, 38288, 6844 },
		{ 4831, 38230, 6876 },
		{ 4932, 38176, 6936 },
		{ 5032, 38119, 6993 },
		{ 5133, 38068, 7035 },
		{ 5234, 38020, 7076 },
		{ 5334, 37974, 7123 },
		{ 5435, 37929, 7180 },
		{ 5536, 37886, 7240 },
		{ 5636, 37845, 7306 },
		{ 5737, 37806, 7375 },
		{ 5837, 37766, 7432 },
		{ 5938, 37732, 7482 },
		{ 6039, 37703, 7541 },
		{ 6139, 37678, 7610 },
		{ 6240, 37657, 7682 },
		{ 6341, 37634, 7744 },
		{ 6441, 37611, 7809 },
		{ 6542, 37587, 7872 },
		{ 6643, 37564, 7921 },
		{ 6743, 37537, 8009 },
		{ 6844, 37506, 8059 },
		{ 6945, 37471, 8105 },
		{ 7045, 37435, 8211 },
		{ 7146, 37396, 8284 },
		{ 7247, 37350, 8332 },
		{ 7347, 37300, 8370 },
		{ 7448, 37248, 8415 },
		{ 7548, 37190, 8521 },
		{ 7649, 37128, 8563 },
		{ 7750, 37062, 8616 },
		{ 7850, 36992, 8742 },
		{ 7951, 36934, 8791 },
		{ 8052, 36887, 8821 },
		{ 8152, 36850, 8868 },
		{ 8253, 36822, 8947 },
		{ 8354, 36791, 8981 },
		{ 8454, 36748, 9069 },
		{ 8555, 36674, 9130 },
		{ 8656, 36522, 9164 },
		{ 8756, 36017, 9399 },
		{ 8857, 35321, 9674 },
		{ 8958, 34393, 10377 },
		{ 9058, 33987, 10620 },
		{ 9159, 33987, 10620 },
		{ 9259, 33987, 10620 },
		{ 9360, 33987, 10620 },
		{ 9461, 33987, 10620 },
		{ 9561, 33987, 10620 },
		{ 9662, 33987, 10620 },
		{ 9763, 33987, 10620 },
		{ 9863, 33987, 10620 },
		{ 9964, 33987, 10620 },
	},
	/* 25 C */
	{
		{ 0, 43901, 1905 },
		{ 101, 43901, 1905 },
		{ 201, 43801, 1810 },
		{ 302, 43665, 1712 },
		{ 403, 43550, 1689 },
		{ 503, 43433, 1651 },
		{ 604, 43317, 1632 },
		{ 705, 43201, 1629 },
		{ 805, 43083, 1639 },
		{ 906, 42964, 1628 },
		{ 1006, 42841, 1619 },
		{ 1107, 42718, 1620 },
		{ 1208, 42596, 1627 },
		{ 1308, 42471, 1601 },
		{ 1409, 42348, 1595 },
		{ 1510, 42228, 1600 },
		{ 1610, 42108, 1609 },
		{ 1711, 41986, 1601 },
		{ 1812, 41866, 1600 },
		{ 1912, 41746, 1600 },
		{ 2013, 41627, 1598 },
		{ 2114, 41510, 1587 },
		{ 2214, 41394, 1595 },
		{ 2315, 41279, 1586 },
		{ 2416, 41165, 1563 },
		{ 2516, 41052, 1551 },
		{ 2617, 40941, 1550 },
		{ 2717, 40831, 1552 },
		{ 2818, 40723, 1557 },
		{ 2919, 40617, 1564 },
		{ 3019, 40516, 1590 },
		{ 3120, 40413, 1591 },
		{ 3221, 40310, 1586 },
		{ 3321, 40210, 1609 },
		{ 3422, 40109, 1614 },
		{ 3523, 40009, 1613 },
		{ 3623, 39911, 1606 },
		{ 3724, 39815, 1595 },
		{ 3825, 39719, 1606 },
		{ 3925, 39620, 1610 },
		{ 4026, 39519, 1615 },
		{ 4127, 39418, 1629 },
		{ 4227, 39312, 1614 },
		{ 4328, 39203, 1594 },
		{ 4428, 39094, 1580 },
		{ 4529, 38987, 1581 },
		{ 4630, 38883, 1592 },
		{ 4730, 38791, 1598 },
		{ 4831, 38708, 1603 },
		{ 4932, 38633, 1609 },
		{ 5032, 38565, 1597 },
		{ 5133, 38506, 1613 },
		{ 5234, 38449, 1627 },
		{ 5334, 38392, 1629 },
		{ 5435, 38339, 1626 },
		{ 5536, 38288, 1616 },
		{ 5636, 38240, 1616 },
		{ 5737, 38195, 1621 },
		{ 5837, 38150, 1598 },
		{ 5938, 38108, 1598 },
		{ 6039, 38068, 1586 },
		{ 6139, 38028, 1565 },
		{ 6240, 37993, 1565 },
		{ 6341, 37956, 1555 },
		{ 6441, 37921, 1569 },
		{ 6542, 37888, 1595 },
		{ 6643, 37855, 1595 },
		{ 6743, 37825, 1609 },
		{ 6844, 37791, 1606 },
		{ 6945, 37757, 1599 },
		{ 7045, 37727, 1614 },
		{ 7146, 37692, 1600 },
		{ 7247, 37655, 1605 },
		{ 7347, 37616, 1615 },
		{ 7448, 37574, 1615 },
		{ 7548, 37534, 1611 },
		{ 7649, 37494, 1618 },
		{ 7750, 37454, 1634 },
		{ 7850, 37415, 1659 },
		{ 7951, 37377, 1644 },
		{ 8052, 37341, 1643 },
		{ 8152, 37301, 1649 },
		{ 8253, 37251, 1663 },
		{ 8354, 37187, 1709 },
		{ 8454, 37123, 1720 },
		{ 8555, 37060, 1725 },
		{ 8656, 36994, 1737 },
		{ 8756, 36908, 1752 },
		{ 8857, 36863, 1779 },
		{ 8958, 36839, 1786 },
		{ 9058, 36826, 1773 },
		{ 9159, 36816, 1792 },
		{ 9259, 36803, 1807 },
		{ 9360, 36772, 1821 },
		{ 9461, 36684, 1834 },
		{ 9561, 36416, 1857 },
		{ 9662, 35970, 1931 },
		{ 9763, 35380, 2000 },
		{ 9863, 34256, 2125 },
		{ 9964, 31256, 3425 },
	},
	/* 50 C */
	{
		{ 0, 43939, 1365 },
		{ 101, 43939, 1365 },
		{ 201, 43826, 1260 },
		{ 302, 43674, 1160 },
		{ 403, 43553, 1160 },
		{ 503, 43436, 1148 },
		{ 604, 43321, 1145 },
		{ 705, 43208, 1146 },
		{ 805, 43094, 1151 },
		{ 906, 42976, 1162 },
		{ 1006, 42859, 1165 },
		{ 1107, 42739, 1159 },
		{ 1208, 42617, 1146 },
		{ 1308, 42495, 1158 },
		{ 1409, 42375, 1163 },
		{ 1510, 42254, 1165 },
		{ 1610, 42133, 1167 },
		{ 1711, 42013, 1178 },
		{ 1812, 41894, 1180 },
		{ 1912, 41774, 1172 },
		{ 2013, 41655, 1163 },
		{ 2114, 41540, 1178 },
		{ 2214, 41424, 1180 },
		{ 2315, 41307, 1180 },
		{ 2416, 41193, 1180 },
		{ 2516, 41080, 1180 },
		{ 2617, 40969, 1177 },
		{ 2717, 40859, 1175 },
		{ 2818, 40749, 1176 },
		{ 2919, 40642, 1180 },
		{ 3019, 40536, 1155 },
		{ 3120, 40432, 1154 },
		{ 3221, 40329, 1165 },
		{ 3321, 40229, 1165 },
		{ 3422, 40129, 1161 },
		{ 3523, 40034, 1167 },
		{ 3623, 39939, 1175 },
		{ 3724, 39843, 1175 },
		{ 3825, 39749, 1175 },
		{ 3925, 39654, 1167 },
		{ 4026, 39558, 1156 },
		{ 4127, 39462, 1146 },
		{ 4227, 39373, 1168 },
		{ 4328, 39280, 1175 },
		{ 4428, 39181, 1176 },
		{ 4529, 39072, 1179 },
		{ 4630, 38947, 1164 },
		{ 4730, 38834, 1163 },
		{ 4831, 38734, 1165 },
		{ 4932, 38648, 1165 },
		{ 5032, 38576, 1165 },
		{ 5133, 38508, 1165 },
		{ 5234, 38445, 1158 },
		{ 5334, 38384, 1147 },
		{ 5435, 38331, 1158 },
		{ 5536, 38277, 1154 },
		{ 5636, 38225, 1156 },
		{ 5737, 38177, 1166 },
		{ 5837, 38130, 1174 },
		{ 5938, 38089, 1178 },
		{ 6039, 38048, 1186 },
		{ 6139, 38008, 1192 },
		{ 6240, 37975, 1177 },
		{ 6341, 37948, 1168 },
		{ 6441, 37914, 1165 },
		{ 6542, 37876, 1164 },
		{ 6643, 37846, 1160 },
		{ 6743, 37815, 1174 },
		{ 6844, 37779, 1171 },
		{ 6945, 37742, 1161 },
		{ 7045, 37709, 1165 },
		{ 7146, 37675, 1165 },
		{ 7247, 37642, 1155 },
		{ 7347, 37604, 1152 },
		{ 7448, 37557, 1175 },
		{ 7548, 37520, 1175 },
		{ 7649, 37475, 1178 },
		{ 7750, 37433, 1175 },
		{ 7850, 37405, 1160 },
		{ 7951, 37367, 1164 },
		{ 8052, 37330, 1165 },
		{ 8152, 37289, 1165 },
		{ 8253, 37241, 1165 },
		{ 8354, 37176, 1165 },
		{ 8454, 37111, 1154 },
		{ 8555, 37047, 1150 },
		{ 8656, 36981, 1159 },
		{ 8756, 36895, 1152 },
		{ 8857, 36850, 1159 },
		{ 8958, 36826, 1168 },
		{ 9058, 36813, 1176 },
		{ 9159, 36803, 1179 },
		{ 9259, 36581, 1189 },
		{ 9360, 36210, 1206 },
		{ 9461, 35734, 1232 },
		{ 9561, 35258, 1274 },
		{ 9662, 34599, 1322 },
		{ 9763, 32819, 1541 },
		{ 9863, 32101, 2310 },
		{ 9964, 32101, 2310 },
	},
};

static inline int vortex_v3_interp_i(int x0, int y0, int x1, int y1, int x)
{
	if (x1 == x0)
		return y0;
	return y0 + (int)(((s64)(y1 - y0) * (x - x0)) / (x1 - x0));
}

static inline void vortex_v3_profile_point_at_temp(int temp_c, int idx,
	int *discharged_0p1mah, int *voltage_0p1mv, int *resistance_0p1mohm)
{
	int lo = 0, hi = VORTEX_V3_SOC_NUM_TEMPS - 1;

	if (temp_c <= vortex_v3_profile_temps_c[0]) {
		lo = hi = 0;
	} else if (temp_c >= vortex_v3_profile_temps_c[VORTEX_V3_SOC_NUM_TEMPS - 1]) {
		lo = hi = VORTEX_V3_SOC_NUM_TEMPS - 1;
	} else {
		for (int i = 0; i < VORTEX_V3_SOC_NUM_TEMPS - 1; i++) {
			if (temp_c >= vortex_v3_profile_temps_c[i] &&
			    temp_c <= vortex_v3_profile_temps_c[i + 1]) {
				lo = i;
				hi = i + 1;
				break;
			}
		}
	}

	if (lo == hi) {
		const struct vortex_v3_batt_point *p = &vortex_v3_batt_profiles[lo][idx];
		*discharged_0p1mah = p->discharged_0p1mah;
		*voltage_0p1mv = p->voltage_0p1mv;
		*resistance_0p1mohm = p->resistance_0p1mohm;
		return;
	}

	const struct vortex_v3_batt_point *p0 = &vortex_v3_batt_profiles[lo][idx];
	const struct vortex_v3_batt_point *p1 = &vortex_v3_batt_profiles[hi][idx];
	int t0 = vortex_v3_profile_temps_c[lo];
	int t1 = vortex_v3_profile_temps_c[hi];

	*discharged_0p1mah = vortex_v3_interp_i(t0, p0->discharged_0p1mah, t1, p1->discharged_0p1mah, temp_c);
	*voltage_0p1mv = vortex_v3_interp_i(t0, p0->voltage_0p1mv, t1, p1->voltage_0p1mv, temp_c);
	*resistance_0p1mohm = vortex_v3_interp_i(t0, p0->resistance_0p1mohm, t1, p1->resistance_0p1mohm, temp_c);
}

/*
 * Estimate SOC in tenths of a percent (0..1000) from OCV (in uV) and temperature (C).
 * cutoff_uv: usable low-voltage cutoff (e.g. 3400000 uV); 0 uses profile exhaustion.
 */
static inline int vortex_v3_soc_from_ocv(int ocv_uv, int temp_c, int cutoff_uv)
{
	int ocv_0p1mv = ocv_uv / 100;
	int cutoff_0p1mv = cutoff_uv > 0 ? cutoff_uv / 100 : 0;
	int cap0, v0, r0, cap_end, v_end, r_end;
	int usable_cap_0p1mah, discharged = 0;

	vortex_v3_profile_point_at_temp(temp_c, 0, &cap0, &v0, &r0);
	vortex_v3_profile_point_at_temp(temp_c, VORTEX_V3_SOC_NUM_POINTS - 1, &cap_end, &v_end, &r_end);

	if (ocv_0p1mv >= v0)
		return 1000;

	/* Find usable capacity at cutoff_0p1mv (or full profile if cutoff <= v_end). */
	usable_cap_0p1mah = cap_end;
	if (cutoff_0p1mv > v_end) {
		if (ocv_0p1mv <= cutoff_0p1mv)
			return 0;
		for (int i = 0; i < VORTEX_V3_SOC_NUM_POINTS - 1; i++) {
			int ca, va, ra, cb, vb, rb;
			vortex_v3_profile_point_at_temp(temp_c, i, &ca, &va, &ra);
			vortex_v3_profile_point_at_temp(temp_c, i + 1, &cb, &vb, &rb);
			if (cutoff_0p1mv <= va && cutoff_0p1mv >= vb) {
				usable_cap_0p1mah = vortex_v3_interp_i(va, ca, vb, cb, cutoff_0p1mv);
				break;
			}
		}
	} else if (ocv_0p1mv <= v_end) {
		return 0;
	}

	if (usable_cap_0p1mah <= 0)
		return 0;

	for (int i = 0; i < VORTEX_V3_SOC_NUM_POINTS - 1; i++) {
		int ca, va, ra, cb, vb, rb;
		vortex_v3_profile_point_at_temp(temp_c, i, &ca, &va, &ra);
		vortex_v3_profile_point_at_temp(temp_c, i + 1, &cb, &vb, &rb);
		if (ocv_0p1mv <= va && ocv_0p1mv >= vb) {
			discharged = vortex_v3_interp_i(va, ca, vb, cb, ocv_0p1mv);
			break;
		}
	}

	if (discharged >= usable_cap_0p1mah)
		return 0;
	return (int)(((s64)(usable_cap_0p1mah - discharged) * 1000) / usable_cap_0p1mah);
}

/* Compensate terminal voltage for IR drop using profile resistance at current SOC. */
static inline int vortex_v3_compensate_ocv_uv(int vbat_uv, int current_ua, int temp_c, int approx_soc_0p1pct)
{
	int idx = ((1000 - approx_soc_0p1pct) * (VORTEX_V3_SOC_NUM_POINTS - 1)) / 1000;
	int cap, v, r_0p1mohm;
	s64 ir_uv;

	if (idx < 0)
		idx = 0;
	if (idx >= VORTEX_V3_SOC_NUM_POINTS)
		idx = VORTEX_V3_SOC_NUM_POINTS - 1;

	vortex_v3_profile_point_at_temp(temp_c, idx, &cap, &v, &r_0p1mohm);
	/* V_ocv = V_bat - I * R; current_ua < 0 for discharge => V_ocv > V_bat */
	ir_uv = ((s64)current_ua * (s64)r_0p1mohm) / 10000;
	return (int)((s64)vbat_uv - ir_uv);
}

/*
 * How fast the estimate is pulled towards the voltage reading, as time constants.
 * Voltage sags under load by more than the profile resistance explains, and near
 * 3.76 V a few mV are worth 1%, so the coulomb counter carries the short term.
 */
#define VORTEX_V3_SOC_LIGHT_LOAD_UA	160000	/* awake idle draws 85..150 mA */
#define VORTEX_V3_SOC_SETTLE_MS		120000	/* light-load time used to find the start value */
#define VORTEX_V3_SOC_TAU_SETTLE_MS	20000
/* Charging lifts the voltage for longer than the current flows; it finds no start value until this long after. */
#define VORTEX_V3_SOC_REST_MS		60000
#define VORTEX_V3_SOC_TAU_LIGHT_MS	1800000
#define VORTEX_V3_SOC_TAU_LOAD_MS	7200000
/* Near empty a late reading risks a brown-out: follow a falling voltage quickly. */
#define VORTEX_V3_SOC_EMPTY_0P1PCT	50
#define VORTEX_V3_SOC_TAU_EMPTY_MS	60000

struct vortex_v3_soc_state {
	int initialized;
	int soc_uah;		/* full resolution: one second is only about 50 uAh */
	int settle_ms;
	int rest_ms;		/* since the battery was last charged, up to VORTEX_V3_SOC_REST_MS */
	int soc_0p1pct;
	int raw_v_soc_0p1pct;
	int comp_v_soc_0p1pct;
	int car_soc_0p1pct;	/* before the voltage correction */
	int last_car_uah;
	unsigned long long last_nter;
	unsigned int reset_count;
	unsigned int discontinuity_count;
};

static inline int vortex_v3_soc_to_uah(int soc_0p1pct)
{
	return (int)((s64)VORTEX_V3_DESIGN_CAPACITY_UAH * soc_0p1pct / 1000);
}

static inline int vortex_v3_soc_clamp_uah(s64 uah)
{
	if (uah < 0)
		return 0;
	if (uah > VORTEX_V3_DESIGN_CAPACITY_UAH)
		return VORTEX_V3_DESIGN_CAPACITY_UAH;
	return (int)uah;
}

/*
 * Update the SOC estimate from the coulomb counter, corrected slowly towards the
 * IR-compensated voltage. dt_ms: time since the previous call. NTER moving
 * backwards means the hardware counter was reset, so its jump is not charge.
 * Skip the call when a sample fails: the next one covers the whole gap.
 */
static inline int vortex_v3_soc_update(struct vortex_v3_soc_state *st,
	int vbat_uv, int current_ua, int temp_c, int cutoff_uv,
	int car_uah, unsigned long long nter, int dt_ms)
{
	int raw_v_soc = vortex_v3_soc_from_ocv(vbat_uv, temp_c, cutoff_uv);
	int approx = st->initialized ? st->soc_0p1pct : raw_v_soc;
	int ocv_uv = vortex_v3_compensate_ocv_uv(vbat_uv, current_ua, temp_c, approx);
	int v_soc = vortex_v3_soc_from_ocv(ocv_uv, temp_c, cutoff_uv);
	int light = current_ua > -VORTEX_V3_SOC_LIGHT_LOAD_UA &&
		    current_ua < VORTEX_V3_SOC_LIGHT_LOAD_UA;
	int tau_ms = light ? VORTEX_V3_SOC_TAU_LIGHT_MS : VORTEX_V3_SOC_TAU_LOAD_MS;

	st->raw_v_soc_0p1pct = raw_v_soc;
	st->comp_v_soc_0p1pct = v_soc;
	if (dt_ms < 0)
		dt_ms = 0;

	if (!st->initialized) {
		st->initialized = 1;
		st->rest_ms = VORTEX_V3_SOC_REST_MS;
		st->soc_uah = vortex_v3_soc_to_uah(v_soc);
		st->car_soc_0p1pct = v_soc;
	} else {
		if (nter < st->last_nter) {
			st->reset_count++;
			st->discontinuity_count++;
		} else {
			st->soc_uah = vortex_v3_soc_clamp_uah(
				(s64)st->soc_uah + car_uah - st->last_car_uah);
		}
		st->car_soc_0p1pct = (int)((s64)st->soc_uah * 1000 /
					   VORTEX_V3_DESIGN_CAPACITY_UAH);

		if (current_ua >= VORTEX_V3_SOC_LIGHT_LOAD_UA)
			st->rest_ms = 0;
		else if (st->rest_ms < VORTEX_V3_SOC_REST_MS)
			st->rest_ms += dt_ms < VORTEX_V3_SOC_REST_MS ? dt_ms : VORTEX_V3_SOC_REST_MS;

		if (light && st->rest_ms >= VORTEX_V3_SOC_REST_MS && st->settle_ms < VORTEX_V3_SOC_SETTLE_MS) {
			st->settle_ms += dt_ms < VORTEX_V3_SOC_SETTLE_MS ?
				dt_ms : VORTEX_V3_SOC_SETTLE_MS;
			tau_ms = VORTEX_V3_SOC_TAU_SETTLE_MS;
		}
		if (v_soc < VORTEX_V3_SOC_EMPTY_0P1PCT && v_soc < st->car_soc_0p1pct &&
		    tau_ms > VORTEX_V3_SOC_TAU_EMPTY_MS)
			tau_ms = VORTEX_V3_SOC_TAU_EMPTY_MS;

		st->soc_uah = vortex_v3_soc_clamp_uah(st->soc_uah +
			((s64)vortex_v3_soc_to_uah(v_soc) - st->soc_uah) *
			dt_ms / ((s64)tau_ms + dt_ms));
	}

	st->last_car_uah = car_uah;
	st->last_nter = nter;
	st->soc_0p1pct = (int)((s64)st->soc_uah * 1000 / VORTEX_V3_DESIGN_CAPACITY_UAH);
	return st->soc_0p1pct;
}

/*
 * The level saved before the last restart. The first voltage reading of a boot is taken under load with the charger
 * off, and read 7 to 18 points low on the phone (2026-12-21), so the saved level may be well above it, but only a
 * little below. A battery that was changed, or drained while the phone was off, falls outside and is not trusted.
 * How old the value is cannot be told: no byte next to it outlives the boot loader.
 */
#define VORTEX_V3_SOC_SAVED_ABOVE_0P1PCT	250
#define VORTEX_V3_SOC_SAVED_BELOW_0P1PCT	150
#define VORTEX_V3_SOC_SAVED_MIN_UV		3500000
/* A fresh estimate is not worth saving before it has settled, or before this long under load. */
#define VORTEX_V3_SOC_SAVE_AFTER_MS		600000

enum vortex_v3_soc_saved {
	VORTEX_V3_SOC_SAVED_NONE = 0,	/* nothing saved, or not a percentage */
	VORTEX_V3_SOC_SAVED_DISAGREES,	/* the battery voltage says otherwise */
	VORTEX_V3_SOC_SAVED_USED,
};

static inline void vortex_v3_soc_start_from(struct vortex_v3_soc_state *st, int soc_0p1pct)
{
	st->soc_0p1pct = soc_0p1pct;
	st->car_soc_0p1pct = soc_0p1pct;
	st->soc_uah = vortex_v3_soc_to_uah(soc_0p1pct);
}

/* Call once, right after the first vortex_v3_soc_update(). */
static inline enum vortex_v3_soc_saved vortex_v3_soc_restore(struct vortex_v3_soc_state *st, int vbat_uv,
							     unsigned int percent)
{
	int above = (int)percent * 10 - st->comp_v_soc_0p1pct;

	if (!st->initialized || percent < 1 || percent > 100)
		return VORTEX_V3_SOC_SAVED_NONE;
	if (vbat_uv < VORTEX_V3_SOC_SAVED_MIN_UV || above > VORTEX_V3_SOC_SAVED_ABOVE_0P1PCT ||
	    above < -VORTEX_V3_SOC_SAVED_BELOW_0P1PCT) {
		/* Not known which one is wrong: begin with the lower and let the voltage settle it. */
		if (above < 0)
			vortex_v3_soc_start_from(st, (int)percent * 10);
		return VORTEX_V3_SOC_SAVED_DISAGREES;
	}

	vortex_v3_soc_start_from(st, (int)percent * 10);
	/* No quick pull to the voltage; the slow one and the near-empty rule still apply. */
	st->settle_ms = VORTEX_V3_SOC_SETTLE_MS;
	return VORTEX_V3_SOC_SAVED_USED;
}

/* May decisions rest on the level? Not while the estimate is still finding its start value. */
static inline int vortex_v3_soc_settled(const struct vortex_v3_soc_state *st, long long running_ms)
{
	return st->initialized &&
	       (st->settle_ms >= VORTEX_V3_SOC_SETTLE_MS || running_ms >= VORTEX_V3_SOC_SAVE_AFTER_MS);
}

/* What to save: 1..100, or 0 (nothing) while the level has not settled. */
static inline unsigned int vortex_v3_soc_to_save(const struct vortex_v3_soc_state *st, long long running_ms)
{
	int percent = (st->soc_0p1pct + 5) / 10;

	if (!vortex_v3_soc_settled(st, running_ms))
		return 0;
	return percent < 1 ? 1 : percent > 100 ? 100 : (unsigned int)percent;
}

#endif /* _VORTEX_V3_BATTERY_SOC_H_ */
