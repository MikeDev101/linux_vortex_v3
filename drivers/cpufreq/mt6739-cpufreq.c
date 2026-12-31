// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6739 processor frequency and voltage.
 *
 * One cluster of four Cortex-A53, one PLL (ARMPLL) behind a mux and a divider, supplied by the
 * MT6357's VPROC (cores) and VSRAM_PROC (caches). The operating points, the order of the steps and
 * the limits between the two supplies are the stock kernel's (cpufreq_v2, mt6739). The points above
 * 962 MHz are left out until the processor's temperature can be watched; those up to 962 MHz are the
 * same for every speed grade of the chip.
 */
#include <linux/bitfield.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>

/* APMIXEDSYS */
#define ARMPLL_CON1		0x204
#define ARMPLL_CHG		BIT(31)
#define ARMPLL_POSDIV		GENMASK(26, 24)
#define ARMPLL_PCW		GENMASK(21, 0)
/* TOPCKGEN_AO */
#define CKDIV1_MUXSEL		0x000
#define CKDIV1_MUXSEL_MASK	GENMASK(11, 8)
#define MUX_ARMPLL		1
#define MUX_MAINPLL		2
#define CKDIV1_CFG		0x02c
#define CKDIV1_CFG_MASK		GENMASK(4, 0)
#define CKDIV1_1		8
#define CKDIV1_2		10
/* TOPCKGEN */
#define CLK_MISC_CFG_0		0x104
#define MAINPLL_TO_CPU		BIT(4)

#define VPROC_MAX		1306250
#define VSRAM_MIN		1150000
#define VSRAM_MAX		1312500
#define VSRAM_OVER_VPROC	100000	/* what the caches need above the cores */
#define VSTEP_REG		6250	/* one step of either regulator */
#define VSRAM_STEP		175000	/* the furthest apart one step may take them (200 mV is the limit) */
#define VPROC_MAINPLL		1200000	/* while the cores run from MAINPLL */

struct mt6739_opp {
	unsigned int khz;
	int uv;
	unsigned int posdiv;	/* 1 = divide by 2 */
	unsigned int ckdiv;
	unsigned int div;	/* both dividers together */
};

static const struct mt6739_opp opps[] = {
	{ 299000,  950000, 1, CKDIV1_2, 4 },
	{ 338000,  975000, 1, CKDIV1_2, 4 },
	{ 416000, 1000000, 1, CKDIV1_2, 4 },
	{ 546000, 1025000, 1, CKDIV1_1, 2 },
	{ 624000, 1050000, 1, CKDIV1_1, 2 },
	{ 702000, 1075000, 1, CKDIV1_1, 2 },
	{ 845000, 1118750, 1, CKDIV1_1, 2 },
	{ 910000, 1137500, 1, CKDIV1_1, 2 },
	{ 962000, 1156250, 1, CKDIV1_1, 2 },
};

struct mt6739_cpufreq {
	struct device *dev;
	void __iomem *apmixed, *topck_ao, *topck;
	struct regulator *vproc, *vsram;
	struct cpufreq_frequency_table table[ARRAY_SIZE(opps) + 1];
};

static struct mt6739_cpufreq *cpufreq;

static void update(void __iomem *reg, u32 mask, u32 value)
{
	writel((readl(reg) & ~mask) | value, reg);
}

static unsigned int mt6739_khz(struct mt6739_cpufreq *c)
{
	u32 con1 = readl(c->apmixed + ARMPLL_CON1);
	u32 ckdiv = readl(c->topck_ao + CKDIV1_CFG) & CKDIV1_CFG_MASK;
	unsigned int mhz = ((u64)FIELD_GET(ARMPLL_PCW, con1) * 26) >> 14;

	mhz >>= FIELD_GET(ARMPLL_POSDIV, con1);
	return (ckdiv == CKDIV1_2 ? mhz / 2 : mhz) * 1000;
}

/* One supply, read back: the next step relies on it, and a write that changes nothing is no error to the regulator. */
static int mt6739_set_supply(struct regulator *supply, int uv, int max_uv)
{
	int now, ret = regulator_set_voltage(supply, uv, max_uv);

	if (ret)
		return ret;
	now = regulator_get_voltage(supply);
	if (now < 0)
		return now;
	return now < uv || now > uv + VSTEP_REG ? -EIO : 0;
}

/* VPROC to uv, with VSRAM_PROC following it in steps that keep the two within their limits. */
static int mt6739_set_voltage(struct mt6739_cpufreq *c, int uv)
{
	int vproc = regulator_get_voltage(c->vproc);
	int vsram, ret;

	if (vproc < 0)
		return vproc;

	while (vproc < uv) {
		int next = min(vproc + VSRAM_STEP, uv + VSRAM_OVER_VPROC);

		vsram = clamp(next, VSRAM_MIN, VSRAM_MAX);
		ret = mt6739_set_supply(c->vsram, vsram, VSRAM_MAX);
		if (ret)
			return ret;
		vproc = next >= uv + VSRAM_OVER_VPROC ? uv : next - VSRAM_OVER_VPROC;
		ret = mt6739_set_supply(c->vproc, vproc, VPROC_MAX);
		if (ret)
			return ret;
	}
	while (vproc > uv) {
		vproc = max(vproc + VSRAM_OVER_VPROC - VSRAM_STEP, uv);
		ret = mt6739_set_supply(c->vproc, vproc, VPROC_MAX);
		if (ret)
			return ret;
		vsram = clamp(vproc + VSRAM_OVER_VPROC, VSRAM_MIN, VSRAM_MAX);
		ret = mt6739_set_supply(c->vsram, vsram, VSRAM_MAX);
		if (ret)
			return ret;
	}
	return 0;
}

static void mt6739_set_pll(struct mt6739_cpufreq *c, const struct mt6739_opp *opp)
{
	u32 pcw = ((opp->khz / 1000 * opp->div) << 14) / 26;

	/* The cores run from MAINPLL while ARMPLL settles. */
	update(c->topck + CLK_MISC_CFG_0, 0, MAINPLL_TO_CPU);
	udelay(3);
	update(c->topck_ao + CKDIV1_MUXSEL, CKDIV1_MUXSEL_MASK, FIELD_PREP(CKDIV1_MUXSEL_MASK, MUX_MAINPLL));

	update(c->apmixed + ARMPLL_CON1, ARMPLL_POSDIV, FIELD_PREP(ARMPLL_POSDIV, opp->posdiv));
	udelay(1);
	update(c->apmixed + ARMPLL_CON1, ARMPLL_PCW, FIELD_PREP(ARMPLL_PCW, pcw) | ARMPLL_CHG);
	udelay(20);
	update(c->topck_ao + CKDIV1_CFG, CKDIV1_CFG_MASK, opp->ckdiv);

	update(c->topck_ao + CKDIV1_MUXSEL, CKDIV1_MUXSEL_MASK, FIELD_PREP(CKDIV1_MUXSEL_MASK, MUX_ARMPLL));
	update(c->topck + CLK_MISC_CFG_0, MAINPLL_TO_CPU, 0);
}

static int mt6739_set(struct mt6739_cpufreq *c, const struct mt6739_opp *opp)
{
	int ret;

	if (mt6739_khz(c) != opp->khz) {
		ret = mt6739_set_voltage(c, max(opp->uv, VPROC_MAINPLL));
		if (ret) {
			dev_err_ratelimited(c->dev, "voltage for the switch failed: %d\n", ret);
			return ret;	/* the clock has not changed and the supply is no lower than before */
		}
		mt6739_set_pll(c, opp);
	}
	ret = mt6739_set_voltage(c, opp->uv);
	if (ret)
		dev_err_ratelimited(c->dev, "voltage for %u kHz failed: %d\n", opp->khz, ret);
	return 0;	/* the clock is the new one; a supply left too high does no harm */
}

static int mt6739_target_index(struct cpufreq_policy *policy, unsigned int index)
{
	return mt6739_set(policy->driver_data, &opps[policy->freq_table[index].driver_data]);
}

static unsigned int mt6739_get(unsigned int cpu)
{
	return mt6739_khz(cpufreq);
}

static int mt6739_policy_init(struct cpufreq_policy *policy)
{
	policy->driver_data = cpufreq;
	/* What a restart is left with: the boot chain expects no less than what it set up itself. */
	policy->suspend_freq = opps[ARRAY_SIZE(opps) - 1].khz;
	cpufreq_generic_init(policy, cpufreq->table, 500 * NSEC_PER_USEC);
	return 0;
}

static struct cpufreq_driver mt6739_cpufreq_driver = {
	.name = "mt6739",
	.flags = CPUFREQ_NEED_INITIAL_FREQ_CHECK,
	.init = mt6739_policy_init,
	.verify = cpufreq_generic_frequency_table_verify,
	.target_index = mt6739_target_index,
	.get = mt6739_get,
	.suspend = cpufreq_generic_suspend,
};

static int mt6739_cpufreq_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev, *cpu = get_cpu_device(0);
	void __iomem **bases[3];
	struct mt6739_cpufreq *c;
	unsigned int i;
	int vproc, vsram, ret;

	if (!cpu)
		return -EPROBE_DEFER;
	c = devm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->dev = dev;

	/* Shared blocks: mapped without claiming them. */
	bases[0] = &c->apmixed;
	bases[1] = &c->topck_ao;
	bases[2] = &c->topck;
	for (i = 0; i < ARRAY_SIZE(bases); i++) {
		struct resource *res = platform_get_resource(pdev, IORESOURCE_MEM, i);

		if (!res)
			return -EINVAL;
		*bases[i] = devm_ioremap(dev, res->start, resource_size(res));
		if (!*bases[i])
			return -ENOMEM;
	}

	c->vproc = devm_regulator_get_exclusive(dev, "vproc");
	if (IS_ERR(c->vproc))
		return dev_err_probe(dev, PTR_ERR(c->vproc), "vproc\n");
	c->vsram = devm_regulator_get_exclusive(dev, "vsram");
	if (IS_ERR(c->vsram))
		return dev_err_probe(dev, PTR_ERR(c->vsram), "vsram\n");

	/* Only start from a state the steps above are written for. */
	vproc = regulator_get_voltage(c->vproc);
	vsram = regulator_get_voltage(c->vsram);
	if (vproc < opps[0].uv || vproc > VPROC_MAX || vsram < vproc || vsram - vproc > 200000 ||
	    FIELD_GET(CKDIV1_MUXSEL_MASK, readl(c->topck_ao + CKDIV1_MUXSEL)) != MUX_ARMPLL)
		return dev_err_probe(dev, -EINVAL, "unexpected start: VPROC %d VSRAM %d uV, mux %#x\n",
				     vproc, vsram, readl(c->topck_ao + CKDIV1_MUXSEL));

	for (i = 0; i < ARRAY_SIZE(opps); i++) {
		c->table[i].frequency = opps[i].khz;
		c->table[i].driver_data = i;
	}
	c->table[i].frequency = CPUFREQ_TABLE_END;

	dev_info(dev, "%u kHz at %d uV, VSRAM %d uV\n", mt6739_khz(c), vproc, vsram);
	cpufreq = c;
	ret = cpufreq_register_driver(&mt6739_cpufreq_driver);
	if (ret)
		return dev_err_probe(dev, ret, "cpufreq\n");
	return 0;
}

static void mt6739_cpufreq_remove(struct platform_device *pdev)
{
	cpufreq_unregister_driver(&mt6739_cpufreq_driver);
	/* Without the driver the processor stays at one speed: the highest of the table. */
	mt6739_set(cpufreq, &opps[ARRAY_SIZE(opps) - 1]);
}

static const struct of_device_id mt6739_cpufreq_match[] = {
	{ .compatible = "mediatek,mt6739-cpufreq" },
	{}
};
/* No MODULE_DEVICE_TABLE: loaded by name (modules-load.d), so a start without that file is at the boot speed. */

static struct platform_driver mt6739_cpufreq_platform = {
	.probe = mt6739_cpufreq_probe,
	.remove = mt6739_cpufreq_remove,
	.driver = {
		.name = "mt6739-cpufreq",
		.of_match_table = mt6739_cpufreq_match,
	},
};
module_platform_driver(mt6739_cpufreq_platform);

MODULE_DESCRIPTION("MediaTek MT6739 cpufreq driver");
MODULE_LICENSE("GPL");
