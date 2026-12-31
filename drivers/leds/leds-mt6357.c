// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6357 PMIC current sink ISINK1 as an LED (the Vortex V3 keypad light).
 *
 * As the stock driver (mtk_leds.c, mt_brightness_set_pmic): PWM mode, 500 Hz, current step 3; the brightness is
 * the duty. Off stops the sink and gates its clocks again.
 */
#include <linux/bitfield.h>
#include <linux/leds.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>

#define MT6357_TOP_CKPDN_CON0	0x1e10
#define   MT6357_ISINK1_CK_PDN	(BIT(1) | BIT(4))	/* the sink's and the 128 kHz clocks: 1 = gated */
#define MT6357_ISINK1_CON0	0x1e88			/* dimming frequency: 0 = 500 Hz */
#define MT6357_ISINK1_CON1	0x1e8a
#define   MT6357_ISINK1_STEP	GENMASK(15, 13)
#define   MT6357_ISINK1_DUTY	GENMASK(12, 5)
#define MT6357_ISINK_EN_CTRL	0x1e96
#define   MT6357_ISINK1_CLOCKS	(BIT(11) | BIT(5))	/* bias and chop */
#define   MT6357_ISINK1_EN	BIT(1)
#define MT6357_ISINK_MODE_CTRL	0x1e98
#define   MT6357_ISINK1_MODE	GENMASK(13, 12)		/* 0 = PWM */
#define MT6357_STOCK_STEP	3

struct mt6357_led {
	struct led_classdev cdev;
	struct regmap *map;
};

static int mt6357_led_set(struct led_classdev *cdev, enum led_brightness level)
{
	struct mt6357_led *led = container_of(cdev, struct mt6357_led, cdev);
	struct regmap *map = led->map;
	int ret;

	if (!level) {
		ret = regmap_update_bits(map, MT6357_ISINK_EN_CTRL, MT6357_ISINK1_EN | MT6357_ISINK1_CLOCKS, 0);
		return ret ?: regmap_update_bits(map, MT6357_TOP_CKPDN_CON0, BIT(1), BIT(1));   /* the 128 kHz clock may serve others */
	}
	ret = regmap_update_bits(map, MT6357_TOP_CKPDN_CON0, MT6357_ISINK1_CK_PDN, 0);
	if (!ret)
		ret = regmap_update_bits(map, MT6357_ISINK_MODE_CTRL, MT6357_ISINK1_MODE, 0);
	if (!ret)
		ret = regmap_write(map, MT6357_ISINK1_CON0, 0);
	if (!ret)
		ret = regmap_update_bits(map, MT6357_ISINK1_CON1, MT6357_ISINK1_STEP | MT6357_ISINK1_DUTY,
					 FIELD_PREP(MT6357_ISINK1_STEP, MT6357_STOCK_STEP) |
					 FIELD_PREP(MT6357_ISINK1_DUTY, level));
	if (!ret)
		ret = regmap_update_bits(map, MT6357_ISINK_EN_CTRL, MT6357_ISINK1_EN | MT6357_ISINK1_CLOCKS,
					 MT6357_ISINK1_EN | MT6357_ISINK1_CLOCKS);
	return ret;
}

static int mt6357_led_probe(struct platform_device *pdev)
{
	struct mt6397_chip *chip = dev_get_drvdata(pdev->dev.parent);
	struct led_init_data init = { .fwnode = dev_fwnode(&pdev->dev), .default_label = "isink1" };
	struct mt6357_led *led;

	if (!chip || !chip->regmap)
		return -ENODEV;
	led = devm_kzalloc(&pdev->dev, sizeof(*led), GFP_KERNEL);
	if (!led)
		return -ENOMEM;
	led->map = chip->regmap;
	led->cdev.max_brightness = 255;
	led->cdev.brightness_set_blocking = mt6357_led_set;
	return devm_led_classdev_register_ext(&pdev->dev, &led->cdev, &init);
}

static const struct of_device_id mt6357_led_of_match[] = {
	{ .compatible = "mediatek,mt6357-led" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6357_led_of_match);

static struct platform_driver mt6357_led_driver = {
	.probe = mt6357_led_probe,
	.driver = {
		.name = "mt6357-led",
		.of_match_table = mt6357_led_of_match,
	},
};
module_platform_driver(mt6357_led_driver);

MODULE_DESCRIPTION("MT6357 ISINK1 LED");
MODULE_LICENSE("GPL");
