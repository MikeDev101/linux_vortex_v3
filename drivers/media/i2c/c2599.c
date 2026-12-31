// SPDX-License-Identifier: GPL-2.0-only
/*
 * C2599 2 MP raw CMOS sensor, as fitted to the Vortex V3 (MT6739).
 *
 * No datasheet is public. The register programming below was recovered from
 * the GPL stock 4.14 kernel binary of the phone (c2599_mipi_raw imgsensor
 * driver) with tools/vortex-camera-extract.py: power order, init sequence,
 * frame length / exposure registers, the gain tables and the stream-on
 * sequence. One mode: 1600x1200 RAW10, one CSI-2 lane, 24 MHz MCLK,
 * 90 MHz pixel clock, line length 2440, frame length 1232 (29.9 fps).
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define C2599_REG_CHIP_ID	CCI_REG16(0x0000)
#define C2599_CHIP_ID		0x020e
#define C2599_REG_STREAM	CCI_REG8(0x0100)
#define C2599_REG_RESET		CCI_REG8(0x0103)
#define C2599_REG_EXPOSURE	CCI_REG16(0x0202)
#define C2599_REG_FRAME_LENGTH	CCI_REG16(0x0340)
/* Shadow copies of 0x32a9, 0x32ac and 0x32ad applied at frame start. */
#define C2599_REG_GAIN_A	CCI_REG8(0xe01a)
#define C2599_REG_GAIN_B	CCI_REG8(0xe01d)
#define C2599_REG_GAIN_C	CCI_REG8(0xe020)
#define C2599_REG_GAIN_LATCH	CCI_REG8(0x340f)
#define C2599_GAIN_LATCH	0x13

#define C2599_WIDTH		1600
#define C2599_HEIGHT		1200
#define C2599_PIXEL_RATE	90000000
#define C2599_LINE_LENGTH	2440
#define C2599_FRAME_LENGTH	1232
#define C2599_FRAME_LENGTH_MAX	0x7fff
#define C2599_EXPOSURE_MIN	4
#define C2599_EXPOSURE_MARGIN	8
#define C2599_MCLK		24000000
/* RAW10 over one D-PHY lane: 90 MHz * 10 bit / 2 (DDR); not yet measured. */
#define C2599_LINK_FREQ		450000000ULL

/* Analogue gain in 1/64 steps, 1x to 8x; the stock driver picks the last step <= gain. */
#define C2599_GAIN_STEPS	49
static const u16 c2599_gain_steps[C2599_GAIN_STEPS] = {
	64, 68, 72, 76, 80, 84, 88, 92, 96, 100, 104, 108, 112, 116, 120, 124,
	128, 136, 144, 152, 160, 168, 176, 184, 192, 200, 208, 216, 224, 232, 240, 248,
	256, 272, 288, 304, 320, 336, 352, 368, 384, 400, 416, 432, 448, 464, 480, 496,
	512,
};
static const u8 c2599_gain_32a9[C2599_GAIN_STEPS] = {
	0x50, 0x51, 0x52, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x5b,
	0x5c, 0x5d, 0x5e, 0x5f, 0x60, 0x62, 0x64, 0x66, 0x68, 0x6a, 0x6c, 0x6e,
	0x70, 0x72, 0x74, 0x76, 0x78, 0x7a, 0x7c, 0x7e, 0x20, 0x22, 0x24, 0x26,
	0x28, 0x2a, 0x2c, 0x2e, 0x30, 0x32, 0x34, 0x36, 0x38, 0x3a, 0x3c, 0x3e,
	0x3f,
};
static const u8 c2599_gain_32ac[C2599_GAIN_STEPS] = {
	0x4c, 0x4c, 0x4c, 0x4c, 0x4c, 0x4c, 0x4c, 0x4c, 0x4c, 0x4c, 0x4c, 0x4e,
	0x4d, 0x4d, 0x4d, 0x4c, 0x4e, 0x4e, 0x4e, 0x4e, 0x3e, 0x3e, 0x3e, 0x3e,
	0x3e, 0x3e, 0x3d, 0x3d, 0x3d, 0x2d, 0x2c, 0x2d, 0x4d, 0x4d, 0x4d, 0x4d,
	0x3c, 0x3d, 0x3c, 0x3d, 0x3d, 0x3d, 0x3e, 0x3e, 0x3e, 0x3e, 0x3d, 0x3d,
	0x3f,
};
static const u8 c2599_gain_32ad[C2599_GAIN_STEPS] = {
	0x9f, 0x9f, 0x9f, 0x9f, 0x9f, 0x9f, 0x9f, 0x9f, 0xaf, 0xaf, 0xaf, 0xaf,
	0xaf, 0xaf, 0xaf, 0xaf, 0xaf, 0xaf, 0xaf, 0xaf, 0xaf, 0xaf, 0xaf, 0xaf,
	0xaf, 0xaf, 0xaf, 0xaf, 0xbf, 0xbf, 0xb0, 0xb0, 0xb0, 0xb0, 0xb0, 0xb0,
	0xb0, 0xb0, 0xb0, 0xb0, 0xb0, 0xb0, 0xb0, 0xb0, 0xb0, 0xb0, 0xb0, 0xb0,
	0xb0,
};

static const struct cci_reg_sequence c2599_init[] = {
	{ CCI_REG8(0x0103), 0x01 },
	{ CCI_REG8(0x0400), 0x41 },
	{ CCI_REG8(0x0401), 0xa5 },
	{ CCI_REG8(0x0403), 0x36 },
	{ CCI_REG8(0x3885), 0x22 },
	{ CCI_REG8(0x32af), 0x88 },
	{ CCI_REG8(0x3280), 0x2b },
	{ CCI_REG8(0x3284), 0xa3 },
	{ CCI_REG8(0x3288), 0x10 },
	{ CCI_REG8(0x328c), 0x48 },
	{ CCI_REG8(0x32aa), 0x03 },
	{ CCI_REG8(0x32ab), 0x08 },
	{ CCI_REG8(0x3c00), 0x43 },
	{ CCI_REG8(0x3c01), 0x03 },
	{ CCI_REG8(0x3182), 0x30 },
	{ CCI_REG8(0x3218), 0x28 },
	{ CCI_REG8(0x3805), 0x08 },
	{ CCI_REG8(0x3808), 0x16 },
	{ CCI_REG8(0x3809), 0x96 },
	{ CCI_REG8(0x380a), 0x7d },
	{ CCI_REG8(0x380e), 0x0d },
	{ CCI_REG8(0x380c), 0x01 },
	{ CCI_REG8(0x0202), 0x04 },
	{ CCI_REG8(0x0203), 0xd0 },
	{ CCI_REG8(0x3108), 0xcf },
	{ CCI_REG8(0x3115), 0x30 },
	{ CCI_REG8(0x3212), 0x2f },
	{ CCI_REG8(0x3298), 0x48 },
	{ CCI_REG8(0x32af), 0x80 },
	{ CCI_REG8(0x3212), 0x4a },
	{ CCI_REG8(0x3287), 0x48 },
	{ CCI_REG8(0x3881), 0x00 },
	{ CCI_REG8(0x3224), 0x70 },
	{ CCI_REG8(0x0400), 0x47 },
	{ CCI_REG8(0x0404), 0x08 },
	{ CCI_REG8(0x0405), 0x80 },
	{ CCI_REG8(0x0406), 0x02 },
	{ CCI_REG8(0x0407), 0x80 },
	{ CCI_REG8(0x3403), 0x38 },
	{ CCI_REG8(0x3411), 0x00 },
	{ CCI_REG8(0x3412), 0x01 },
	{ CCI_REG8(0x3415), 0x01 },
	{ CCI_REG8(0x3416), 0x01 },
	{ CCI_REG8(0x3500), 0x10 },
	{ CCI_REG8(0x3584), 0x02 },
	{ CCI_REG8(0xe000), 0x31 },
	{ CCI_REG8(0xe001), 0x08 },
	{ CCI_REG8(0xe002), 0x4f },
	{ CCI_REG8(0xe00c), 0x31 },
	{ CCI_REG8(0xe00d), 0x08 },
	{ CCI_REG8(0xe00e), 0xef },
	{ CCI_REG8(0xe018), 0x32 },
	{ CCI_REG8(0xe019), 0xa9 },
	{ CCI_REG8(0xe01a), 0x50 },
	{ CCI_REG8(0xe01b), 0x32 },
	{ CCI_REG8(0xe01c), 0xac },
	{ CCI_REG8(0xe01d), 0x44 },
	{ CCI_REG8(0xe01e), 0x32 },
	{ CCI_REG8(0xe01f), 0xad },
	{ CCI_REG8(0xe020), 0x9f },
	{ CCI_REG8(0x3500), 0x00 },
	{ CCI_REG8(0x3584), 0x22 },
	{ CCI_REG8(0x3293), 0x00 },
	{ CCI_REG8(0x3290), 0xb4 },
	{ CCI_REG8(0x0309), 0x10 },
	{ CCI_REG8(0x32ab), 0x19 },
	{ CCI_REG8(0x328c), 0xc1 },
	{ CCI_REG8(0x0216), 0x01 },
	{ CCI_REG8(0x3286), 0x04 },
	{ CCI_REG8(0x32a9), 0x50 },
	{ CCI_REG8(0x32ac), 0x4c },
	{ CCI_REG8(0x32ad), 0x9f },
	{ CCI_REG8(0x3211), 0x15 },
	{ CCI_REG8(0x3216), 0x1a },
	{ CCI_REG8(0x3217), 0x12 },
	{ CCI_REG8(0x0216), 0x01 },
	{ CCI_REG8(0x0202), 0x04 },
	{ CCI_REG8(0x0203), 0xd0 },
	{ CCI_REG8(0x3295), 0x07 },
	{ CCI_REG8(0x3882), 0x05 },
	{ CCI_REG8(0x328b), 0xe9 },
	{ CCI_REG8(0x328d), 0x0c },
	{ CCI_REG8(0x0101), 0x03 },
	{ CCI_REG8(0x3904), 0x03 },
	{ CCI_REG8(0x0343), 0x88 },
};

static const s64 c2599_link_freqs[] = { C2599_LINK_FREQ };
static const char * const c2599_supplies[] = { "dovdd", "avdd", "dvdd" };

struct c2599 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *powerdown;
	struct gpio_desc *reset;
	struct regulator_bulk_data supplies[ARRAY_SIZE(c2599_supplies)];
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *gain;
};

static inline struct c2599 *to_c2599(struct v4l2_subdev *sd)
{
	return container_of(sd, struct c2599, sd);
}

/* Stock order: PDN high, RST low, DOVDD, AVDD, DVDD, PDN low, RST high, MCLK. */
static int c2599_power_on(struct device *dev)
{
	struct c2599 *c = to_c2599(dev_get_drvdata(dev));
	int ret;

	gpiod_set_value_cansleep(c->powerdown, 1);
	gpiod_set_value_cansleep(c->reset, 1);
	usleep_range(1000, 1500);
	/* bulk_enable schedules work in parallel; the stock rail order is required. */
	for (unsigned int i = 0; i < ARRAY_SIZE(c->supplies); i++) {
		ret = regulator_enable(c->supplies[i].consumer);
		if (ret) {
			while (i--)
				regulator_disable(c->supplies[i].consumer);
			return ret;
		}
	}
	gpiod_set_value_cansleep(c->powerdown, 0);
	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(c->reset, 0);
	usleep_range(1000, 1500);
	ret = clk_prepare_enable(c->mclk);
	if (ret) {
		gpiod_set_value_cansleep(c->reset, 1);
		gpiod_set_value_cansleep(c->powerdown, 1);
		regulator_bulk_disable(ARRAY_SIZE(c->supplies), c->supplies);
		return ret;
	}
	/*
	 * Stock waits 5 ms here, but its HAL does more work before the first I2C access. Measured
	 * on the phone (2026-12-23, 26 power-ups): 5 ms answers only about two times in three;
	 * the sensor answered by 8 ms every time. 20 ms leaves margin.
	 */
	usleep_range(20000, 21000);
	return 0;
}

static int c2599_power_off(struct device *dev)
{
	struct c2599 *c = to_c2599(dev_get_drvdata(dev));

	clk_disable_unprepare(c->mclk);
	gpiod_set_value_cansleep(c->reset, 1);
	gpiod_set_value_cansleep(c->powerdown, 1);
	regulator_bulk_disable(ARRAY_SIZE(c->supplies), c->supplies);
	return 0;
}

static int c2599_identify(struct c2599 *c)
{
	u64 id;
	int ret;

	ret = cci_read(c->regmap, C2599_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(c->dev, ret, "cannot read the chip ID\n");
	if (id != C2599_CHIP_ID)
		return dev_err_probe(c->dev, -ENODEV, "chip ID 0x%04llx, expected 0x%04x\n",
				     id, C2599_CHIP_ID);
	dev_info(c->dev, "C2599 found, chip ID 0x%04llx\n", id);
	return 0;
}

static int c2599_set_gain(struct c2599 *c, u32 gain)
{
	unsigned int i = 0;
	int ret = 0;

	while (i + 1 < C2599_GAIN_STEPS && gain >= c2599_gain_steps[i + 1])
		i++;
	cci_write(c->regmap, C2599_REG_GAIN_A, c2599_gain_32a9[i], &ret);
	cci_write(c->regmap, C2599_REG_GAIN_B, c2599_gain_32ac[i], &ret);
	cci_write(c->regmap, C2599_REG_GAIN_C, c2599_gain_32ad[i], &ret);
	cci_write(c->regmap, C2599_REG_GAIN_LATCH, C2599_GAIN_LATCH, &ret);
	return ret;
}

static int c2599_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct c2599 *c = container_of(ctrl->handler, struct c2599, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 max = C2599_HEIGHT + ctrl->val - C2599_EXPOSURE_MARGIN;

		__v4l2_ctrl_modify_range(c->exposure, C2599_EXPOSURE_MIN, max, 1,
					 min(c->exposure->val, max));
	}

	/* Registers are only written while the sensor is powered. */
	ret = pm_runtime_get_if_active(c->dev);
	if (ret <= 0)
		return ret < 0 ? ret : 0;
	ret = 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(c->regmap, C2599_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(c->regmap, C2599_REG_FRAME_LENGTH, C2599_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = c2599_set_gain(c, ctrl->val);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(c->dev);
	return ret;
}

static const struct v4l2_ctrl_ops c2599_ctrl_ops = {
	.s_ctrl = c2599_set_ctrl,
};

static int c2599_init_controls(struct c2599 *c)
{
	struct v4l2_ctrl_handler *h = &c->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *ctrl;
	int ret;

	v4l2_ctrl_handler_init(h, 8);
	ctrl = v4l2_ctrl_new_int_menu(h, &c2599_ctrl_ops, V4L2_CID_LINK_FREQ, 0, 0, c2599_link_freqs);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	v4l2_ctrl_new_std(h, &c2599_ctrl_ops, V4L2_CID_PIXEL_RATE, C2599_PIXEL_RATE,
			  C2599_PIXEL_RATE, 1, C2599_PIXEL_RATE);
	ctrl = v4l2_ctrl_new_std(h, &c2599_ctrl_ops, V4L2_CID_HBLANK,
				 C2599_LINE_LENGTH - C2599_WIDTH, C2599_LINE_LENGTH - C2599_WIDTH,
				 1, C2599_LINE_LENGTH - C2599_WIDTH);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	c->vblank = v4l2_ctrl_new_std(h, &c2599_ctrl_ops, V4L2_CID_VBLANK,
				      C2599_FRAME_LENGTH - C2599_HEIGHT,
				      C2599_FRAME_LENGTH_MAX - C2599_HEIGHT, 1,
				      C2599_FRAME_LENGTH - C2599_HEIGHT);
	c->exposure = v4l2_ctrl_new_std(h, &c2599_ctrl_ops, V4L2_CID_EXPOSURE,
					C2599_EXPOSURE_MIN,
					C2599_FRAME_LENGTH - C2599_EXPOSURE_MARGIN, 1,
					C2599_FRAME_LENGTH - C2599_EXPOSURE_MARGIN);
	c->gain = v4l2_ctrl_new_std(h, &c2599_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  c2599_gain_steps[0], c2599_gain_steps[C2599_GAIN_STEPS - 1], 1,
			  c2599_gain_steps[0]);

	ret = v4l2_fwnode_device_parse(c->dev, &props);
	if (!ret)
		v4l2_ctrl_new_fwnode_properties(h, &c2599_ctrl_ops, &props);
	if (h->error) {
		ret = h->error;
		v4l2_ctrl_handler_free(h);
		return ret;
	}
	c->sd.ctrl_handler = h;
	return 0;
}

static void c2599_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = C2599_WIDTH;
	fmt->height = C2599_HEIGHT;
	/* After the stock mirror + flip (0x0101 = 0x03) the array reads out as RGGB. */
	fmt->code = MEDIA_BUS_FMT_SRGGB10_1X10;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int c2599_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	c2599_fill_format(v4l2_subdev_state_get_format(state, 0));
	return 0;
}

static int c2599_set_fmt(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			 struct v4l2_subdev_format *fmt)
{
	c2599_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;
	return 0;
}

static int c2599_enum_mbus_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_SRGGB10_1X10;
	return 0;
}

static int c2599_enum_frame_size(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				 struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != MEDIA_BUS_FMT_SRGGB10_1X10)
		return -EINVAL;
	fse->min_width = fse->max_width = C2599_WIDTH;
	fse->min_height = fse->max_height = C2599_HEIGHT;
	return 0;
}

static int c2599_get_selection(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			       struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r = (struct v4l2_rect){ 0, 0, C2599_WIDTH, C2599_HEIGHT };
		return 0;
	}
	return -EINVAL;
}

static int c2599_enable_streams(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				u32 pad, u64 streams_mask)
{
	struct c2599 *c = to_c2599(sd);
	int ret;

	ret = pm_runtime_resume_and_get(c->dev);
	if (ret)
		return ret;

	cci_write(c->regmap, C2599_REG_RESET, 0x01, &ret);
	ret = cci_multi_reg_write(c->regmap, c2599_init, ARRAY_SIZE(c2599_init), &ret);
	if (!ret)
		ret = __v4l2_ctrl_handler_setup(&c->ctrls);
	if (!ret)
		ret = cci_write(c->regmap, C2599_REG_STREAM, 0x01, NULL);
	if (ret)
		goto err_stop;
	/* The state/control mutex is held by the subdev stream wrapper. Reading
	 * ctrl->val avoids recursively locking it through v4l2_ctrl_g_ctrl(). */
	usleep_range(10000, 11000);
	ret = c2599_set_gain(c, c->gain->val);
	if (!ret)
		return 0;

err_stop:
	cci_write(c->regmap, C2599_REG_STREAM, 0x00, NULL);
	pm_runtime_put_sync_suspend(c->dev);
	return ret;
}

static int c2599_disable_streams(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				 u32 pad, u64 streams_mask)
{
	struct c2599 *c = to_c2599(sd);
	int ret;

	ret = cci_write(c->regmap, C2599_REG_STREAM, 0x00, NULL);
	pm_runtime_put(c->dev);
	return ret;
}

static const struct v4l2_subdev_video_ops c2599_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops c2599_pad_ops = {
	.enum_mbus_code = c2599_enum_mbus_code,
	.enum_frame_size = c2599_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = c2599_set_fmt,
	.get_selection = c2599_get_selection,
	.enable_streams = c2599_enable_streams,
	.disable_streams = c2599_disable_streams,
};

static const struct v4l2_subdev_ops c2599_subdev_ops = {
	.video = &c2599_video_ops,
	.pad = &c2599_pad_ops,
};

static const struct v4l2_subdev_internal_ops c2599_internal_ops = {
	.init_state = c2599_init_state,
};

static int c2599_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct c2599 *c;
	unsigned int i;
	int ret;

	c = devm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->dev = dev;

	c->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(c->regmap))
		return dev_err_probe(dev, PTR_ERR(c->regmap), "regmap\n");
	c->mclk = devm_clk_get(dev, NULL);
	if (IS_ERR(c->mclk))
		return dev_err_probe(dev, PTR_ERR(c->mclk), "no MCLK\n");
	if (clk_get_rate(c->mclk) != C2599_MCLK)
		return dev_err_probe(dev, -EINVAL, "MCLK is %lu Hz, needs %u\n",
				     clk_get_rate(c->mclk), C2599_MCLK);
	c->powerdown = devm_gpiod_get(dev, "powerdown", GPIOD_OUT_HIGH);
	if (IS_ERR(c->powerdown))
		return dev_err_probe(dev, PTR_ERR(c->powerdown), "powerdown GPIO\n");
	c->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(c->reset))
		return dev_err_probe(dev, PTR_ERR(c->reset), "reset GPIO\n");
	for (i = 0; i < ARRAY_SIZE(c2599_supplies); i++)
		c->supplies[i].supply = c2599_supplies[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(c->supplies), c->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "supplies\n");

	v4l2_i2c_subdev_init(&c->sd, client, &c2599_subdev_ops);
	c->sd.internal_ops = &c2599_internal_ops;

	/*
	 * Seen on the phone (2026-12-23): a power-up right after a power-down (module reload) can leave
	 * the sensor not answering on I2C. The rails need time to fall: retry after 100 ms off.
	 */
	for (i = 0; i < 3; i++) {
		ret = c2599_power_on(dev);
		if (ret)
			return dev_err_probe(dev, ret, "power on\n");
		ret = c2599_identify(c);
		if (ret != -ENXIO && ret != -EREMOTEIO)
			break;
		c2599_power_off(dev);
		msleep(100);
	}
	if (ret)
		goto err_power;

	ret = c2599_init_controls(c);
	if (ret)
		goto err_power;

	c->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	c->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	c->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&c->sd.entity, 1, &c->pad);
	if (ret)
		goto err_ctrls;
	c->sd.state_lock = c->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&c->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&c->sd);
	if (ret)
		goto err_pm;

	pm_runtime_idle(dev);
	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&c->sd);
err_entity:
	media_entity_cleanup(&c->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&c->ctrls);
err_power:
	c2599_power_off(dev);
	return ret;
}

static void c2599_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct c2599 *c = to_c2599(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&c->ctrls);
	pm_runtime_disable(c->dev);
	if (!pm_runtime_status_suspended(c->dev))
		c2599_power_off(c->dev);
	pm_runtime_set_suspended(c->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(c2599_pm_ops, c2599_power_off, c2599_power_on, NULL);

static const struct of_device_id c2599_of_match[] = {
	{ .compatible = "vortex,c2599" },
	{ }
};
MODULE_DEVICE_TABLE(of, c2599_of_match);

static struct i2c_driver c2599_driver = {
	.driver = {
		.name = "c2599",
		.of_match_table = c2599_of_match,
		.pm = pm_ptr(&c2599_pm_ops),
	},
	.probe = c2599_probe,
	.remove = c2599_remove,
};
module_i2c_driver(c2599_driver);

MODULE_DESCRIPTION("C2599 2 MP raw camera sensor");
MODULE_LICENSE("GPL");
