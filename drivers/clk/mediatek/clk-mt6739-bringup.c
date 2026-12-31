// SPDX-License-Identifier: GPL-2.0-only
#include <linux/bitops.h>
#include <linux/clk-provider.h>
#include <linux/io.h>

#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

struct mt6739_gate {
	struct clk_hw hw;
	void __iomem *infra;
	u16 set;
	u8 shift;
};

static int mt6739_gate_enable(struct clk_hw *hw)
{
	struct mt6739_gate *gate = container_of(hw, struct mt6739_gate, hw);

	/* INFRA gates are active low; CLR follows SET in each group. */
	writel(BIT(gate->shift), gate->infra + gate->set + 4);
	return 0;
}

static void mt6739_gate_disable(struct clk_hw *hw)
{
	struct mt6739_gate *gate = container_of(hw, struct mt6739_gate, hw);

	writel(BIT(gate->shift), gate->infra + gate->set);
}

static const struct clk_ops mt6739_gate_ops = {
	.enable = mt6739_gate_enable,
	.disable = mt6739_gate_disable,
};

static const struct {
	const char *name;
	u16 set;
	u8 shift;
} gates[] = {
	{ "v3-pmic-ap", 0x80, 1 },
	{ "v3-msdc1-hclk", 0x88, 4 },
	{ "v3-msdc1-source", 0xc0, 10 },
	{ "v3-msdc0-hclk", 0x88, 2 },
	{ "v3-msdc0-source", 0xc0, 31 },
	{ "v3-usb0", 0x80, 8 },
	{ "v3-spi0", 0x88, 1 },
	{ "v3-audio", 0x88, 25 },
	{ "v3-audio-26m", 0xa4, 4 },
	{ "v3-btif", 0x80, 31 },
	{ "v3-apdma", 0x88, 18 },
};





static int mt6739_bringup_clk_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_hw_onecell_data *clocks;
	struct clk_parent_data xtal = { .fw_name = "xtal" };
	void __iomem *infra, *top, *apmixed;
	struct clk_hw *msdcpll_hw = NULL;
	struct clk_parent_data msdcpll_parent = { 0 };
	u32 clk_cfg_3, msdc0_mux;
	unsigned int i;
	int ret;

	infra = devm_platform_ioremap_resource_byname(pdev, "infra");
	if (IS_ERR(infra))
		return PTR_ERR(infra);
	top = devm_platform_ioremap_resource_byname(pdev, "top");
	if (IS_ERR(top))
		return PTR_ERR(top);



	clocks = devm_kzalloc(dev, struct_size(clocks, hws, ARRAY_SIZE(gates)),
			     GFP_KERNEL);
	if (!clocks)
		return -ENOMEM;
	clocks->num = ARRAY_SIZE(gates);

	/* CLK_CFG_3_CLR selects crystal and ungates only MSDC30_1. */
	writel(GENMASK(26, 24) | BIT(31), top + 0x78);
	writel(BIT(14), top + 0x04);

	clk_cfg_3 = readl(top + 0x70);
	msdc0_mux = (clk_cfg_3 >> 16) & 7;
	dev_info(dev, "CLK_CFG_3=%#010x MSDC0 mux=%u MSDC1 mux=%u\n",
		 clk_cfg_3, msdc0_mux, (clk_cfg_3 >> 24) & 7);

	if (msdc0_mux == 1) {
		apmixed = ioremap(0x1000c000, 0x1000);
		if (apmixed) {
			u32 con0 = readl(apmixed + 0x250);
			u32 con1 = readl(apmixed + 0x254);
			u32 pcw = con1 & GENMASK(20, 0);
			u32 posdiv = (con1 >> 24) & 7;
			unsigned long hz = (unsigned long)(((u64)26000000ULL * pcw) >> (14 + posdiv));

			iounmap(apmixed);
			dev_info(dev, "MSDCPLL_CON0=%#010x CON1=%#010x PCW=%#x POSDIV=%u rate=%lu Hz\n",
				 con0, con1, pcw, posdiv, hz);
			if (hz >= 26000000UL && hz <= 800000000UL) {
				msdcpll_hw = devm_clk_hw_register_fixed_rate(dev, "v3-msdcpll",
									     NULL, 0, hz);
				if (IS_ERR(msdcpll_hw))
					msdcpll_hw = NULL;
				else
					msdcpll_parent.hw = msdcpll_hw;
			}
		}
	}



	/* Select the crystal and ungate the SPI clock mux. */
	writel(GENMASK(17, 16) | BIT(23), top + 0x68);
	writel(BIT(10), top + 0x04);

	/* Ungate TOPCKGEN audio_sel and aud_intbus_sel (CLK_CFG_4). */
	writel(GENMASK(17, 16) | BIT(23) | GENMASK(25, 24) | BIT(31), top + 0x88);
	writel(BIT(17) | BIT(18), top + 0x04);

	dev_info(dev, "CLK_CFG_2=%#010x SPI mux=%u gate=%u\n",
		 readl(top + 0x60),
		 (readl(top + 0x60) >> 16) & 3,
		 (readl(top + 0x60) >> 23) & 1);

	dev_info(dev, "INFRA1_STA=%#010x SPI0 gate=%u\n",
		 readl(infra + 0x94),
		 (readl(infra + 0x94) >> 1) & 1);

	for (i = 0; i < clocks->num; i++) {
		struct clk_init_data init = { .ops = &mt6739_gate_ops };
		struct mt6739_gate *gate;

		gate = devm_kzalloc(dev, sizeof(*gate), GFP_KERNEL);
		if (!gate)
			return -ENOMEM;

		init.name = gates[i].name;
		/* Firmware owns AXI. Its rate is not needed for SD commands. */
		if (i == 4 && msdcpll_hw) {
			init.parent_data = &msdcpll_parent;
			init.num_parents = 1;
		} else if (i != 1) {
			init.parent_data = &xtal;
			init.num_parents = 1;
		}
		gate->infra = infra;
		gate->set = gates[i].set;
		gate->shift = gates[i].shift;
		gate->hw.init = &init;
		ret = devm_clk_hw_register(dev, &gate->hw);
		if (ret)
			return ret;
		clocks->hws[i] = &gate->hw;
	}

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, clocks);
}

static const struct of_device_id mt6739_bringup_clk_of_match[] = {
	{ .compatible = "mediatek,mt6739-bringup-clocks" },
	{ }
};

static struct platform_driver mt6739_bringup_clk_driver = {
	.probe = mt6739_bringup_clk_probe,
	.driver = {
		.name = "mt6739-bringup-clocks",
		.of_match_table = mt6739_bringup_clk_of_match,
	},
};
builtin_platform_driver(mt6739_bringup_clk_driver);
