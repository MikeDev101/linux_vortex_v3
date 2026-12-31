// SPDX-License-Identifier: GPL-2.0-only

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#define VORTEX_BL_MAX	8

struct vortex_bl {
	struct gpio_desc *gpio;
	struct mutex lock;
	int brightness;
};

static int vortex_bl_update_status(struct backlight_device *bl)
{
	struct vortex_bl *vbl = bl_get_data(bl);
	int brightness = backlight_get_brightness(bl);
	unsigned long flags;
	unsigned int pulses;

	brightness = clamp(brightness, 0, VORTEX_BL_MAX);

	mutex_lock(&vbl->lock);

	if (brightness == vbl->brightness)
		goto out;

	/*
	 * Force a known controller state, independent of
	 * the bootloader's previous brightness setting.
	 */
	gpiod_set_value(vbl->gpio, 0);
	usleep_range(3000, 3500);

	if (!brightness)
		goto done;

	pulses = VORTEX_BL_MAX - brightness;

	/*
	 * The GPIO controller must support non-sleeping access.
	 * Protect the short timing-sensitive pulse sequence.
	 */
	local_irq_save(flags);

	gpiod_set_value(vbl->gpio, 1);
	udelay(30);

	while (pulses--) {
		gpiod_set_value(vbl->gpio, 0);
		udelay(2);

		gpiod_set_value(vbl->gpio, 1);
		udelay(2);
	}

	local_irq_restore(flags);

	usleep_range(3000, 3500);

done:
	vbl->brightness = brightness;
out:
	mutex_unlock(&vbl->lock);

	return 0;
}

static int vortex_bl_get_brightness(struct backlight_device *bl)
{
	struct vortex_bl *vbl = bl_get_data(bl);
	int brightness;

	mutex_lock(&vbl->lock);
	brightness = max(vbl->brightness, 0);
	mutex_unlock(&vbl->lock);

	return brightness;
}

static const struct backlight_ops vortex_bl_ops = {
	.options = BL_CORE_SUSPENDRESUME,
	.update_status = vortex_bl_update_status,
	.get_brightness = vortex_bl_get_brightness,
};

static int vortex_bl_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct backlight_properties props = { 0 };
	struct backlight_device *bl;
	struct vortex_bl *vbl;

	vbl = devm_kzalloc(dev, sizeof(*vbl), GFP_KERNEL);
	if (!vbl)
		return -ENOMEM;

	mutex_init(&vbl->lock);
	vbl->brightness = -1;

	vbl->gpio = devm_gpiod_get(dev, NULL, GPIOD_OUT_LOW);
	if (IS_ERR(vbl->gpio))
		return dev_err_probe(dev, PTR_ERR(vbl->gpio),
				     "Failed to acquire backlight GPIO\n");

	if (gpiod_cansleep(vbl->gpio))
		return dev_err_probe(dev, -EINVAL,
				     "GPIO cannot provide timed pulses\n");

	props.type = BACKLIGHT_RAW;
	props.max_brightness = VORTEX_BL_MAX;
	props.brightness = VORTEX_BL_MAX;
	props.power = BACKLIGHT_POWER_ON;

	bl = devm_backlight_device_register(dev, dev_name(dev),
					   dev, vbl,
					   &vortex_bl_ops, &props);
	if (IS_ERR(bl))
		return PTR_ERR(bl);

	platform_set_drvdata(pdev, bl);

	dev_info(dev, "Vortex pulse-controlled backlight registered\n");

	return backlight_update_status(bl);
}

static void vortex_bl_shutdown(struct platform_device *pdev)
{
	struct backlight_device *bl = platform_get_drvdata(pdev);

	bl->props.power = BACKLIGHT_POWER_OFF;
	backlight_update_status(bl);
}

static const struct of_device_id vortex_bl_of_match[] = {
	{ .compatible = "vortex,v3-inner-backlight" },
	{ }
};

MODULE_DEVICE_TABLE(of, vortex_bl_of_match);

static struct platform_driver vortex_bl_driver = {
	.probe = vortex_bl_probe,
	.shutdown = vortex_bl_shutdown,
	.driver = {
		.name = "vortex-v3-backlight",
		.of_match_table = vortex_bl_of_match,
	},
};

module_platform_driver(vortex_bl_driver);

MODULE_DESCRIPTION("Vortex V3 internal LCD pulse-count backlight");
MODULE_LICENSE("GPL");
