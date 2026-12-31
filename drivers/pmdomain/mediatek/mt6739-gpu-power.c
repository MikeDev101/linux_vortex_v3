// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6739 graphics chip (PowerVR GE8100): its clock and its two power domains.
 *
 * The order of every step is the vendor's (clk-mt6739-pg.c, spm_mtcmos_ctrl_mfg and
 * spm_mtcmos_ctrl_mfg_core0). The memories' power-down acknowledge needs the chip's clock, so the
 * outer domain holds the clock itself. Domain 0 is the outer one (MFG), 1 the core (MFG_CORE0).
 *
 * Nothing touches the hardware until the module is loaded, and it cannot be unloaded.
 */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/regmap.h>

/* TOPCKGEN: written through SET/CLR registers, latched by UPDATE */
#define CLK_CFG_UPDATE		0x04
#define CLK_CFG_1		0x50
#define CLK_CFG_1_SET		0x54
#define CLK_CFG_1_CLR		0x58
#define MFG_SEL			GENMASK(25, 24)
#define MFG_PDN			BIT(31)
#define MFG_UPDATE		BIT(7)

/* SPM */
#define PWR_STATUS		0x180
#define PWR_STATUS_2ND		0x184
#define PWR_RST_B		BIT(0)
#define PWR_ISO			BIT(1)
#define PWR_ON			BIT(2)
#define PWR_ON_2ND		BIT(3)
#define PWR_CLK_DIS		BIT(4)
#define SRAM_PDN		BIT(5)
#define SRAM_PDN_ACK		BIT(6)

/* INFRACFG: the bus towards the chip */
#define TOPAXI_SI0_CTL		0x200
#define SI0_WAY_EN		BIT(7)
#define SI0_CTRL_BYPASS		BIT(1)
#define TOPAXI_PROT_STA1	0x228
#define TOPAXI_PROT_SET		0x2a0
#define TOPAXI_PROT_CLR		0x2a4
#define MFG_PROT		(BIT(21) | BIT(22))

/* the second infra block: whether the bus still has work in flight */
#define SI0_STA			0x0
#define SI0_CTRL_UPDATED	BIT(24)
#define SI0_BUSY		(BIT(14) | BIT(15))

#define POLL_US			10
#define TIMEOUT_US		10000

struct gpu_power;

struct gpu_domain {
	struct generic_pm_domain genpd;
	struct gpu_power *gp;
	u32 ctl;
	u32 sta;
	bool outer;
};

struct gpu_power {
	struct device *dev;
	void __iomem *top;
	void __iomem *infra;
	struct regmap *spm;
	struct regmap *infracfg;
	struct clk_hw hw;
	struct clk *clk;
	struct gpu_domain domain[2];
	struct generic_pm_domain *list[2];
	struct genpd_onecell_data cells;
};

/* One chip; static, because power domains outlive a probe that fails half way */
static struct gpu_power gpu;

/* What each mfg_sel input gives; MFGPLL (1) stays as the boot loader set it and is not offered. */
static const unsigned long mfg_rates[] = { 26000000, 0, 364000000, 218400000 };

static unsigned int source = 3;
module_param(source, uint, 0444);
MODULE_PARM_DESC(source, "clock: 0 = 26 MHz, 2 = 364 MHz, 3 = 218.4 MHz (default)");

static int gpu_clk_enable(struct clk_hw *hw)
{
	struct gpu_power *gp = container_of(hw, struct gpu_power, hw);

	writel(MFG_SEL, gp->top + CLK_CFG_1_CLR);
	writel(FIELD_PREP(MFG_SEL, source), gp->top + CLK_CFG_1_SET);
	writel(MFG_PDN, gp->top + CLK_CFG_1_CLR);
	writel(MFG_UPDATE, gp->top + CLK_CFG_UPDATE);
	return 0;
}

static void gpu_clk_disable(struct clk_hw *hw)
{
	struct gpu_power *gp = container_of(hw, struct gpu_power, hw);

	writel(MFG_PDN, gp->top + CLK_CFG_1_SET);
	writel(MFG_UPDATE, gp->top + CLK_CFG_UPDATE);
}

static unsigned long gpu_clk_recalc_rate(struct clk_hw *hw, unsigned long parent)
{
	return mfg_rates[source];
}

static const struct clk_ops gpu_clk_ops = {
	.enable = gpu_clk_enable,
	.disable = gpu_clk_disable,
	.recalc_rate = gpu_clk_recalc_rate,
};

static bool gpu_domain_is(struct gpu_domain *d, bool on)
{
	u32 a, b;

	regmap_read(d->gp->spm, PWR_STATUS, &a);
	regmap_read(d->gp->spm, PWR_STATUS_2ND, &b);
	return on ? (a & b & d->sta) : !((a | b) & d->sta);
}

static int gpu_domain_wait(struct gpu_domain *d, bool on)
{
	bool done;

	return read_poll_timeout(gpu_domain_is, done, done, POLL_US, TIMEOUT_US, false, d, on);
}

static int gpu_sram_wait(struct gpu_domain *d, u32 ack)
{
	u32 val;

	return regmap_read_poll_timeout(d->gp->spm, d->ctl, val, (val & SRAM_PDN_ACK) == ack,
					POLL_US, TIMEOUT_US);
}

static int gpu_bus_idle(struct gpu_power *gp)
{
	u32 val;

	return readl_poll_timeout(gp->infra + SI0_STA, val,
				  (val & SI0_CTRL_UPDATED) || !(val & SI0_BUSY),
				  POLL_US, TIMEOUT_US);
}

static int gpu_power_on(struct generic_pm_domain *genpd)
{
	struct gpu_domain *d = container_of(genpd, struct gpu_domain, genpd);
	struct gpu_power *gp = d->gp;
	const char *step = "clock";
	int ret;

	if (d->outer) {
		ret = clk_prepare_enable(gp->clk);
		if (ret)
			goto fail;
	}

	regmap_set_bits(gp->spm, d->ctl, PWR_ON);
	regmap_set_bits(gp->spm, d->ctl, PWR_ON_2ND);
	step = "power";
	ret = gpu_domain_wait(d, true);
	if (ret)
		goto fail_clk;
	regmap_clear_bits(gp->spm, d->ctl, PWR_CLK_DIS);
	regmap_clear_bits(gp->spm, d->ctl, PWR_ISO);
	regmap_set_bits(gp->spm, d->ctl, PWR_RST_B);
	regmap_clear_bits(gp->spm, d->ctl, SRAM_PDN);
	step = "memory";
	ret = gpu_sram_wait(d, 0);
	if (ret)
		goto fail_clk;

	if (d->outer) {
		regmap_write(gp->infracfg, TOPAXI_PROT_CLR, MFG_PROT);
		regmap_clear_bits(gp->infracfg, TOPAXI_SI0_CTL, SI0_CTRL_BYPASS);
		regmap_set_bits(gp->infracfg, TOPAXI_SI0_CTL, SI0_WAY_EN);
		step = "bus";
		ret = gpu_bus_idle(gp);
		if (ret)
			goto fail_clk;
	}
	return 0;

fail_clk:
	if (d->outer)
		clk_disable_unprepare(gp->clk);
fail:
	dev_err(gp->dev, "%s: no power, stopped at: %s (%d)\n", genpd->name, step, ret);
	return ret;
}

static int gpu_power_off(struct generic_pm_domain *genpd)
{
	struct gpu_domain *d = container_of(genpd, struct gpu_domain, genpd);
	struct gpu_power *gp = d->gp;
	const char *step;
	u32 val;
	int ret;

	if (d->outer) {
		regmap_clear_bits(gp->infracfg, TOPAXI_SI0_CTL, SI0_WAY_EN);
		step = "bus";
		ret = gpu_bus_idle(gp);
		if (ret)
			goto fail;
		regmap_set_bits(gp->infracfg, TOPAXI_SI0_CTL, SI0_CTRL_BYPASS);
		regmap_write(gp->infracfg, TOPAXI_PROT_SET, MFG_PROT);
		step = "bus protection";
		ret = regmap_read_poll_timeout(gp->infracfg, TOPAXI_PROT_STA1, val,
					       (val & MFG_PROT) == MFG_PROT, POLL_US, TIMEOUT_US);
		if (ret)
			goto fail;
	}

	regmap_set_bits(gp->spm, d->ctl, SRAM_PDN);
	step = "memory";
	ret = gpu_sram_wait(d, SRAM_PDN_ACK);
	if (ret)
		goto fail;
	regmap_set_bits(gp->spm, d->ctl, PWR_ISO);
	regmap_set_bits(gp->spm, d->ctl, PWR_CLK_DIS);
	regmap_clear_bits(gp->spm, d->ctl, PWR_RST_B);
	regmap_clear_bits(gp->spm, d->ctl, PWR_ON);
	regmap_clear_bits(gp->spm, d->ctl, PWR_ON_2ND);
	step = "power";
	ret = gpu_domain_wait(d, false);
	if (ret)
		goto fail;

	if (d->outer)
		clk_disable_unprepare(gp->clk);
	return 0;

fail:
	/* genpd takes the domain as still on: put the bus back as it was for a chip that is on */
	if (d->outer) {
		regmap_write(gp->infracfg, TOPAXI_PROT_CLR, MFG_PROT);
		regmap_clear_bits(gp->infracfg, TOPAXI_SI0_CTL, SI0_CTRL_BYPASS);
		regmap_set_bits(gp->infracfg, TOPAXI_SI0_CTL, SI0_WAY_EN);
	}
	dev_err(gp->dev, "%s: still on, stopped at: %s (%d)\n", genpd->name, step, ret);
	return ret;
}

static int gpu_power_probe(struct platform_device *pdev)
{
	static const struct { const char *name; u32 ctl, sta; } doms[] = {
		{ "gpu", 0x338, BIT(4) },
		{ "gpu-core", 0x33c, BIT(31) },
	};
	struct device *dev = &pdev->dev;
	struct clk_init_data init = { .name = "v3-gpu", .ops = &gpu_clk_ops };
	struct gpu_power *gp = &gpu;
	struct resource *res;
	bool on[2];
	int ret, i;

	if (source >= ARRAY_SIZE(mfg_rates) || !mfg_rates[source])
		return dev_err_probe(dev, -EINVAL, "source=%u is not offered\n", source);

	gp->dev = dev;
	/* These pages are shared with the boot clock driver, so they are mapped without claiming them */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	gp->top = res ? devm_ioremap(dev, res->start, resource_size(res)) : NULL;
	gp->infra = devm_platform_ioremap_resource(pdev, 1);
	if (!gp->top || IS_ERR(gp->infra))
		return -ENOMEM;
	gp->spm = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,spm");
	if (IS_ERR(gp->spm))
		return dev_err_probe(dev, PTR_ERR(gp->spm), "no power controller\n");
	gp->infracfg = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,infracfg");
	if (IS_ERR(gp->infracfg))
		return dev_err_probe(dev, PTR_ERR(gp->infracfg), "no bus controller\n");

	gp->hw.init = &init;
	ret = devm_clk_hw_register(dev, &gp->hw);
	if (ret)
		return ret;
	gp->clk = devm_clk_hw_get_clk(dev, &gp->hw, NULL);
	if (IS_ERR(gp->clk))
		return PTR_ERR(gp->clk);

	for (i = 0; i < 2; i++) {
		struct gpu_domain *d = &gp->domain[i];

		d->gp = gp;
		d->ctl = doms[i].ctl;
		d->sta = doms[i].sta;
		d->outer = i == 0;
		d->genpd.name = doms[i].name;
		d->genpd.power_on = gpu_power_on;
		d->genpd.power_off = gpu_power_off;
		d->genpd.flags = GENPD_FLAG_NO_STAY_ON;
		on[i] = gpu_domain_is(d, true);
	}
	dev_info(dev, "%lu Hz; left by the boot loader: gpu %s, core %s\n", mfg_rates[source],
		 on[0] ? "on" : "off", on[1] ? "on" : "off");

	/* Same starting point either way: a domain already on goes through the same steps, which change nothing in it */
	for (i = 0; i < 2; i++) {
		if (on[i]) {
			ret = gpu_power_on(&gp->domain[i].genpd);
			if (ret)
				return ret;
		}
		ret = pm_genpd_init(&gp->domain[i].genpd, NULL, !on[i]);
		if (ret)
			return ret;
		gp->list[i] = &gp->domain[i].genpd;
	}
	ret = pm_genpd_add_subdomain(gp->list[0], gp->list[1]);
	if (ret)
		return ret;

	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &gp->hw);
	if (ret)
		return ret;
	gp->cells.domains = gp->list;
	gp->cells.num_domains = 2;
	return of_genpd_add_provider_onecell(dev->of_node, &gp->cells);
}

static const struct of_device_id gpu_power_of_match[] = {
	{ .compatible = "vortex,mt6739-gpu-power" },
	{ }
};
MODULE_DEVICE_TABLE(of, gpu_power_of_match);

static struct platform_driver gpu_power_driver = {
	.probe = gpu_power_probe,
	.driver = {
		.name = "mt6739-gpu-power",
		.of_match_table = gpu_power_of_match,
		.suppress_bind_attrs = true,
	},
};

/* No exit: the domains stay registered for as long as the kernel runs */
static int __init gpu_power_init(void)
{
	return platform_driver_register(&gpu_power_driver);
}
module_init(gpu_power_init);

MODULE_DESCRIPTION("MT6739 graphics chip clock and power domains");
MODULE_LICENSE("GPL");
