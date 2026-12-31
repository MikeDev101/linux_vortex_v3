// SPDX-License-Identifier: GPL-2.0-only
/*
 * Vortex V3 (MT6739) camera clocks, as a module: the I2C2 bus clock and CAMTG,
 * the sensor's 24 MHz MCLK. Register fields are the stock clk-mt6739.c ones:
 *
 *   I2C2 gate   INFRA0 bit 13 (SET 0x80 gates, CLR 0x84 ungates), from i2c_sel
 *   i2c_sel     TOPCKGEN CLK_CFG_8 bits 17:16 (0 = 26 MHz crystal), gate bit 23,
 *               SET/CLR at 0xc4/0xc8, latched by CLK_CFG_UPDATE1 (0x08) bit 1
 *   camtg_sel   TOPCKGEN CLK_CFG_2 bits 2:0 (1 = UNIVPLL 48M / 2 = 24 MHz), gate bit 7,
 *               SET/CLR at 0x64/0x68, latched by CLK_CFG_UPDATE (0x04) bit 8
 *
 * The same register pages belong to the boot clock driver, so they are mapped
 * without claiming them and only the bits above are written (SET/CLR registers
 * change only the bits written as 1).
 */
#include <linux/bits.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>

#define TOP_CLK_CFG_UPDATE	0x04
#define TOP_CLK_CFG_UPDATE1	0x08
#define TOP_CLK_CFG_2_SET	0x64
#define TOP_CLK_CFG_2_CLR	0x68
#define TOP_CLK_CFG_8_SET	0xc4
#define TOP_CLK_CFG_8_CLR	0xc8
#define INFRA0_SET		0x80
#define INFRA0_CLR		0x84
#define INFRA0_STA		0x90

#define I2C2_CG			BIT(13)
#define I2C_SEL_MASK		GENMASK(17, 16)
#define I2C_SEL_PDN		BIT(23)
#define I2C_SEL_UPDATE		BIT(1)
#define CAMTG_SEL_MASK		GENMASK(2, 0)
#define CAMTG_SEL_24M		1
#define CAMTG_SEL_PDN		BIT(7)
#define CAMTG_SEL_UPDATE	BIT(8)

struct vortex_camclk {
	void __iomem *top;
	void __iomem *infra;
	struct clk_hw i2c2;
	struct clk_hw camtg;
	struct clk_hw_onecell_data *cells;
};

static int i2c2_enable(struct clk_hw *hw)
{
	struct vortex_camclk *c = container_of(hw, struct vortex_camclk, i2c2);

	writel(I2C_SEL_MASK | I2C_SEL_PDN, c->top + TOP_CLK_CFG_8_CLR);
	writel(I2C_SEL_UPDATE, c->top + TOP_CLK_CFG_UPDATE1);
	writel(I2C2_CG, c->infra + INFRA0_CLR);
	return 0;
}

static void i2c2_disable(struct clk_hw *hw)
{
	struct vortex_camclk *c = container_of(hw, struct vortex_camclk, i2c2);

	writel(I2C2_CG, c->infra + INFRA0_SET);
}

static int i2c2_is_enabled(struct clk_hw *hw)
{
	struct vortex_camclk *c = container_of(hw, struct vortex_camclk, i2c2);

	return !(readl(c->infra + INFRA0_STA) & I2C2_CG);
}

static unsigned long i2c2_recalc_rate(struct clk_hw *hw, unsigned long parent)
{
	return 26000000;
}

static const struct clk_ops i2c2_ops = {
	.enable = i2c2_enable,
	.disable = i2c2_disable,
	.is_enabled = i2c2_is_enabled,
	.recalc_rate = i2c2_recalc_rate,
};

static int camtg_enable(struct clk_hw *hw)
{
	struct vortex_camclk *c = container_of(hw, struct vortex_camclk, camtg);

	writel(CAMTG_SEL_MASK | CAMTG_SEL_PDN, c->top + TOP_CLK_CFG_2_CLR);
	writel(CAMTG_SEL_24M, c->top + TOP_CLK_CFG_2_SET);
	writel(CAMTG_SEL_UPDATE, c->top + TOP_CLK_CFG_UPDATE);
	return 0;
}

static void camtg_disable(struct clk_hw *hw)
{
	struct vortex_camclk *c = container_of(hw, struct vortex_camclk, camtg);

	writel(CAMTG_SEL_PDN, c->top + TOP_CLK_CFG_2_SET);
	writel(CAMTG_SEL_UPDATE, c->top + TOP_CLK_CFG_UPDATE);
}

static unsigned long camtg_recalc_rate(struct clk_hw *hw, unsigned long parent)
{
	return 24000000;
}

static const struct clk_ops camtg_ops = {
	.enable = camtg_enable,
	.disable = camtg_disable,
	.recalc_rate = camtg_recalc_rate,
};

static int vortex_camclk_register(struct device *dev, struct clk_hw *hw,
				  const char *name, const struct clk_ops *ops)
{
	struct clk_init_data init = { .name = name, .ops = ops };

	hw->init = &init;
	return devm_clk_hw_register(dev, hw);
}

static void vortex_camclk_unmap(void *addr)
{
	iounmap(addr);
}

/* of_iomap, not devm_platform_ioremap_resource: the boot clock driver already claims these pages. */
static void __iomem *vortex_camclk_map(struct device *dev, int index)
{
	void __iomem *addr = of_iomap(dev->of_node, index);

	if (!addr || devm_add_action_or_reset(dev, vortex_camclk_unmap, addr))
		return NULL;
	return addr;
}

static int vortex_camclk_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct vortex_camclk *c;
	int ret;

	c = devm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->cells = devm_kzalloc(dev, struct_size(c->cells, hws, 2), GFP_KERNEL);
	if (!c->cells)
		return -ENOMEM;
	c->cells->num = 2;

	/* Mapped before the clocks are registered, so devres unmaps after they are gone. */
	c->top = vortex_camclk_map(dev, 0);
	c->infra = vortex_camclk_map(dev, 1);
	if (!c->top || !c->infra)
		return -ENOMEM;

	ret = vortex_camclk_register(dev, &c->i2c2, "v3-cam-i2c2", &i2c2_ops);
	if (ret)
		return ret;
	ret = vortex_camclk_register(dev, &c->camtg, "v3-camtg", &camtg_ops);
	if (ret)
		return ret;
	c->cells->hws[0] = &c->i2c2;
	c->cells->hws[1] = &c->camtg;
	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, c->cells);
}

static const struct of_device_id vortex_camclk_of_match[] = {
	{ .compatible = "vortex,mt6739-camera-clocks" },
	{ }
};
MODULE_DEVICE_TABLE(of, vortex_camclk_of_match);

static struct platform_driver vortex_camclk_driver = {
	.probe = vortex_camclk_probe,
	.driver = {
		.name = "vortex-camera-clk",
		.of_match_table = vortex_camclk_of_match,
	},
};
module_platform_driver(vortex_camclk_driver);

MODULE_DESCRIPTION("Vortex V3 camera clocks (I2C2, CAMTG)");
MODULE_LICENSE("GPL");
