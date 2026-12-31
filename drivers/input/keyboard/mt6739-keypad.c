// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6739 matrix keypad
 *
 * Register layout based on the MediaTek MT6739 vendor HAL.
 */

#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/input.h>
#include <linux/input/matrix_keypad.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/of.h>

#define KPD_MEM1	0x04
#define KPD_DEBOUNCE	0x18
#define KPD_SCAN_TIMING	0x1c
#define KPD_SEL		0x20
#define KPD_EN		0x24

#define KPD_NUM_MEMS	5
#define KPD_NUM_KEYS	72
#define KPD_HW_STRIDE	9

struct mt6739_keypad {
	void __iomem *base;
	struct input_dev *input;
	u32 rows;
	u32 cols;
	unsigned int row_shift;
	u16 state[KPD_NUM_MEMS];
};

static void mt6739_kpd_scan(struct mt6739_keypad *kp)
{
	const unsigned short *keymap = kp->input->keycode;
	unsigned int i, bit, hw;
	unsigned int row, col, scan;
	u16 state, changed;
	bool pressed;

	for (i = 0; i < KPD_NUM_MEMS; i++) {
		state = readw(kp->base + KPD_MEM1 + i * 4);
		changed = state ^ kp->state[i];

		for (bit = 0; bit < 16; bit++) {
			hw = i * 16 + bit;

			if (hw >= KPD_NUM_KEYS)
				break;

			if (!(changed & BIT(bit)))
				continue;

			row = hw / KPD_HW_STRIDE;
			col = hw % KPD_HW_STRIDE;

			if (row >= kp->rows || col >= kp->cols)
				continue;

			scan = MATRIX_SCAN_CODE(row, col,
						kp->row_shift);

			if (keymap[scan] == KEY_RESERVED)
				continue;

			pressed = !(state & BIT(bit));

			input_event(kp->input, EV_MSC, MSC_SCAN, scan);
			input_report_key(kp->input, keymap[scan], pressed);
		}

		kp->state[i] = state;
	}

	input_sync(kp->input);
}

static irqreturn_t mt6739_kpd_irq(int irq, void *data)
{
	struct mt6739_keypad *kp = data;

	mt6739_kpd_scan(kp);

	return IRQ_HANDLED;
}

static int mt6739_kpd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6739_keypad *kp;
	int irq, ret;
	unsigned int i;

	kp = devm_kzalloc(dev, sizeof(*kp), GFP_KERNEL);
	if (!kp)
		return -ENOMEM;

	kp->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(kp->base))
		return PTR_ERR(kp->base);

	ret = matrix_keypad_parse_properties(dev,
					     &kp->rows, &kp->cols);
	if (ret)
		return ret;

	if (!kp->rows || kp->rows > 8 ||
	    !kp->cols || kp->cols > 9)
		return -EINVAL;

	kp->row_shift = get_count_order(kp->cols);

	kp->input = devm_input_allocate_device(dev);
	if (!kp->input)
		return -ENOMEM;

	kp->input->name = "mt6739-keypad";
	kp->input->id.bustype = BUS_HOST;

	ret = matrix_keypad_build_keymap(NULL, NULL,
					kp->rows, kp->cols,
					NULL, kp->input);
	if (ret)
		return ret;

	input_set_capability(kp->input, EV_MSC, MSC_SCAN);

	for (i = 0; i < KPD_NUM_MEMS; i++)
		kp->state[i] = 0xffff;

	kp->state[4] = 0x00ff;

	dev_info(dev, "SEL=%04x EN=%04x DEBOUNCE=%04x TIMING=%04x\n",
		 readw(kp->base + KPD_SEL),
		 readw(kp->base + KPD_EN),
		 readw(kp->base + KPD_DEBOUNCE),
		 readw(kp->base + KPD_SCAN_TIMING));

	if (!(readw(kp->base + KPD_EN) & BIT(0)))
		return dev_err_probe(dev, -ENODEV,
				     "Keypad controller disabled\n");

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ret = input_register_device(kp->input);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, irq, NULL,
					mt6739_kpd_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					"mt6739-keypad", kp);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to request keypad IRQ\n");

	mt6739_kpd_scan(kp);
	enable_irq(irq);

	dev_info(dev, "Interrupt-driven keypad enabled: %ux%u IRQ %d\n",
		 kp->rows, kp->cols, irq);

	return 0;
}

static const struct of_device_id mt6739_kpd_match[] = {
	{ .compatible = "mediatek,mt6739-keypad" },
	{ }
};

MODULE_DEVICE_TABLE(of, mt6739_kpd_match);

static struct platform_driver mt6739_kpd_driver = {
	.probe = mt6739_kpd_probe,
	.driver = {
		.name = "mt6739-keypad",
		.of_match_table = mt6739_kpd_match,
	},
};

module_platform_driver(mt6739_kpd_driver);

MODULE_DESCRIPTION("MediaTek MT6739 matrix keypad driver");
MODULE_LICENSE("GPL");
