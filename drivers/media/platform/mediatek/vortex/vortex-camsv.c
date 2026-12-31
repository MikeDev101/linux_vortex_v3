// SPDX-License-Identifier: GPL-2.0-only
/*
 * Vortex V3 (MT6739) camera capture: C2599 over CSI0 -> SENINF1 -> mux 2 -> CAMSV0 -> memory,
 * as a V4L2 video capture device in a media graph with the sensor subdev.
 *
 * Interim form: the kernel's device tree has no SENINF/CAMSV nodes yet, so this module creates
 * its own platform device with the fixed MT6739 addresses and finds the sensor by its I2C
 * name. The register programming is the recipe proven on the phone with tests/kmod/camsv-tp
 * (docs/platform/vortex-v3/CAMERA-PLAN.md, "Proven on the phone"). Output: SRGGB8, the
 * sensor's RAW10 cut to 8 bits by CAMSV (16-bit output is refused by the hardware).
 * CAMSV DMA bypasses the M4U: SMI larb2 port 8 is switched to physical addressing.
 */
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irqdomain.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <media/media-device.h>
#include <media/v4l2-async.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-dma-contig.h>

#define DRV_NAME	"vortex-camsv"
#define WIDTH		1600
#define HEIGHT		1200
#define CAMSV_IRQ	220	/* GIC SPI, level low, through the MediaTek sysirq polarity inverter */

/* SPM (stock clk-mt6739-pg.c) */
#define SPM_POWERON_CONFIG_EN	0x000
#define SPM_PWR_STATUS		0x180
#define SPM_PWR_STATUS_2ND	0x184
#define SPM_ISP_PWR_CON		0x308
#define PWR_RST_B		BIT(0)
#define PWR_ISO			BIT(1)
#define PWR_ON			BIT(2)
#define PWR_ON_2ND		BIT(3)
#define PWR_CLK_DIS		BIT(4)
#define SRAM_PDN		BIT(5)
#define SRAM_PDN_ACK		BIT(6)
#define DIS_PWR_STA		BIT(3)
#define ISP_PWR_STA		BIT(5)

/* clock gates: IMG larb2 0, CAM_SMI 5, CAM_CAM 6, SEN_TG 7, SEN_CAM 8, CAM_SV 9; MM smi_common 0 */
#define IMG_CG_SET		0x04
#define IMG_CG_CLR		0x08
#define IMG_CG_ALL		(BIT(0) | GENMASK(9, 5))
#define MM_CG_CLR		0x108
#define MM_CG_SMI_COMMON	BIT(0)

#define LARB_NON_SEC_CON(p)	(0x380 + 4 * (p))
#define LARB2_PORT_CAMSV0	8

/* SENINF */
#define SENINF_TOP_CTRL		0x000
#define SENINF_TOP_PCLK_EN	(BIT(10) | BIT(11))
#define SENINF_TOP_MUX_CTRL	0x008
#define SENINF1_CTRL		0x100
#define SENINF_EN		BIT(0)
#define SENINF_SRC_SEL		GENMASK(15, 12)
#define SRC_MIPI		8
#define MUX_N			2	/* mux 2 feeds CAMSV0 */
#define SENINF_MUX_CTRL		(0x120 + 0x400 * MUX_N)
#define MUX_SW_RST		BIT(0)
#define MUX_IRQ_SW_RST		BIT(1)
#define MUX_PIX_SEL		BIT(8)
#define MUX_SRC_SEL		GENMASK(15, 12)
#define MUX_FIFO_PUSH_EN	GENMASK(21, 16)
#define MUX_FIFO_FLUSH_EN	GENMASK(27, 22)
#define MUX_FIFO_FULL_WR_EN	GENMASK(29, 28)
#define MUX_EN			BIT(31)

/* CAMSV0 */
#define CAMSV_MODULE_EN		0x000
#define MODULE_TG_EN		BIT(0)
#define MODULE_PAK_EN		BIT(2)
#define MODULE_IMGO_EN		BIT(4)
#define MODULE_DB_EN		BIT(30)
#define CAMSV_FMT_SEL		0x004
#define FMT_RAW10		1
#define CAMSV_INT_EN		0x008
#define CAMSV_INT_STATUS	0x00c
#define IRQ_TG_ERR		BIT(4)
#define IRQ_TG_GBERR		BIT(5)
#define IRQ_TG_SOF		BIT(7)
#define IRQ_PASS1_DON		BIT(10)
#define IRQ_IMGO_ERR		BIT(16)
#define IRQ_ERRORS		(IRQ_TG_ERR | IRQ_TG_GBERR | IRQ_IMGO_ERR)
#define CAMSV_SW_CTL		0x010
#define SW_IMGO_RST_TRIG	BIT(0)
#define SW_IMGO_RST_ST		BIT(1)
#define SW_RST			BIT(2)
#define CAMSV_IMGO_FBC		0x01c
#define FBC_RCNT_INC		BIT(11)
#define FBC_EN			BIT(14)
#define FBC_FB_NUM		GENMASK(19, 16)
#define CAMSV_CLK_EN		0x020
#define CLK_ALL			(BIT(0) | BIT(2) | BIT(15))	/* TG, PAK, DMA */
#define CAMSV_PAK		0x03c
#define PAK_RAW8_2PIX		(3 | BIT(2))
#define IMGO_BASE_ADDR		0x208
#define IMGO_XSIZE		0x210
#define IMGO_YSIZE		0x214
#define IMGO_STRIDE		0x218
#define STRIDE_BUS_32		(BIT(19) | GENMASK(17, 16))
#define IMGO_CON		0x21c
#define IMGO_CON2		0x220
#define TG_SEN_MODE		0x410
#define TG_CMOS_EN		BIT(0)
#define TG_DBL_DATA_BUS		BIT(1)
#define TG_VF_CON		0x414
#define TG_VFDATA_EN		BIT(0)
#define TG_SEN_GRAB_PXL		0x418
#define TG_SEN_GRAB_LIN		0x41c
#define TG_PATH_CFG		0x420

static char *sensor = "0-0036";
module_param(sensor, charp, 0444);
MODULE_PARM_DESC(sensor, "I2C device name of the sensor");

struct vcam_buf {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

struct vcam {
	struct device *dev;
	struct regmap *spm;
	void __iomem *mmsys, *camsys, *larb2, *seninf, *camsv, *csi0;
	int irq;

	struct media_device mdev;
	struct v4l2_device v4l2;
	struct v4l2_async_notifier nf;
	struct v4l2_subdev *sd;
	struct video_device vdev;
	struct media_pad pad;
	struct vb2_queue queue;
	struct mutex lock;	/* video node and queue */

	spinlock_t buf_lock;	/* bufs, armed, running */
	struct list_head bufs;	/* queued; the first is the one the hardware writes when armed */
	bool armed;
	bool running;		/* hardware on: only then may a buffer be handed to it */
	u32 sof_count;		/* frames started, delivered or not: the V4L2 sequence */
	bool powered;
};

static struct platform_device *vcam_pdev;

static void rmw(void __iomem *r, u32 clr, u32 set)
{
	writel((readl(r) & ~clr) | set, r);
}

static int isp_power(struct vcam *c, bool on)
{
	u32 v;
	int ret;

	if (!on) {
		regmap_set_bits(c->spm, SPM_ISP_PWR_CON, SRAM_PDN);
		regmap_read_poll_timeout(c->spm, SPM_ISP_PWR_CON, v, v & SRAM_PDN_ACK, 10, 10000);
		regmap_set_bits(c->spm, SPM_ISP_PWR_CON, PWR_ISO);
		regmap_set_bits(c->spm, SPM_ISP_PWR_CON, PWR_CLK_DIS);
		regmap_clear_bits(c->spm, SPM_ISP_PWR_CON, PWR_RST_B);
		regmap_clear_bits(c->spm, SPM_ISP_PWR_CON, PWR_ON | PWR_ON_2ND);
		return regmap_read_poll_timeout(c->spm, SPM_PWR_STATUS, v, !(v & ISP_PWR_STA), 10, 10000);
	}
	regmap_read(c->spm, SPM_PWR_STATUS, &v);
	if (!(v & DIS_PWR_STA))
		return -ENODEV;	/* ISP sits behind the display domain, which the display driver keeps on */
	regmap_write(c->spm, SPM_POWERON_CONFIG_EN, (0xb16 << 16) | BIT(0));
	regmap_set_bits(c->spm, SPM_ISP_PWR_CON, PWR_ON);
	regmap_set_bits(c->spm, SPM_ISP_PWR_CON, PWR_ON_2ND);
	ret = regmap_read_poll_timeout(c->spm, SPM_PWR_STATUS, v, v & ISP_PWR_STA, 10, 10000) ?:
	      regmap_read_poll_timeout(c->spm, SPM_PWR_STATUS_2ND, v, v & ISP_PWR_STA, 10, 10000);
	if (ret)
		return ret;
	regmap_clear_bits(c->spm, SPM_ISP_PWR_CON, PWR_CLK_DIS);
	regmap_clear_bits(c->spm, SPM_ISP_PWR_CON, PWR_ISO);
	regmap_set_bits(c->spm, SPM_ISP_PWR_CON, PWR_RST_B);
	regmap_clear_bits(c->spm, SPM_ISP_PWR_CON, SRAM_PDN);
	return regmap_read_poll_timeout(c->spm, SPM_ISP_PWR_CON, v, !(v & SRAM_PDN_ACK), 10, 10000);
}

/* CSI0 D-PHY + SENINF1 NCSI2, one lane: the stock setSeninfCSI2 sequence. */
static void csi0_on(struct vcam *c)
{
	void __iomem *a = c->csi0, *s = c->seninf;
	int i;

	rmw(a + 0x4c, 0x01041041, 0);			/* GPI input enables off: pads are MIPI */
	rmw(a + 0x50, 0x01041041, 0);
	for (i = 0; i <= 0x10; i += 4)
		rmw(a + i, 0, BIT(3));			/* clock/data lanes select MIPI */
	rmw(a + 0x24, 0, BIT(0) | BIT(4));		/* band-gap core */
	udelay(30);
	rmw(a + 0x20, 0, 0x3);				/* LDO core, HSRX clock invert */
	rmw(a + 0x24, BIT(4), 0);
	udelay(1);
	for (i = 0; i <= 0x10; i += 4)
		rmw(a + i, 0, BIT(0));			/* lane LDO out */

	rmw(s + 0x3d8, 0, 0x1f);			/* lane HSRX on for calibration */
	rmw(s + 0x338, 0, BIT(0));
	writel(0x1541, s + 0x33c);
	rmw(s + 0x338, 0, BIT(2));			/* RX offset calibration */
	usleep_range(500, 600);
	rmw(s + 0x338, BIT(0), 0);
	rmw(s + 0x3d8, 0x1f, 0);

	writel(0, s + 0x3ac);				/* no DPCM */
	rmw(s + 0x3a0, BIT(7), 0);
	writel(0x15 << 8, s + 0x3a8);			/* settle count */
	rmw(s + 0x3a0, 0, BIT(26) | BIT(16) | BIT(4) | BIT(0));	/* NCSI2 on, lane 0 */
	writel(0x80007fff, s + 0x3b0);
}

static void csi0_off(struct vcam *c)
{
	void __iomem *a = c->csi0;
	int i;

	rmw(c->seninf + 0x3a0, 0x1f, 0);
	rmw(a + 0x24, BIT(0), 0);
	rmw(a + 0x20, BIT(0), 0);
	for (i = 0; i <= 0x10; i += 4)
		rmw(a + i, 0x9, 0);
	rmw(a + 0x4c, 0, 0x01041041);
	rmw(a + 0x50, 0, 0x01041041);
}

/* Caller holds buf_lock. Hands the first queued buffer to the hardware. */
static void arm_next(struct vcam *c)
{
	struct vcam_buf *b = c->running ? list_first_entry_or_null(&c->bufs, struct vcam_buf, list) : NULL;
	u32 fbc;

	c->armed = b;
	if (!b)
		return;	/* FBC stays empty: the hardware drops frames until a buffer is queued */
	writel(lower_32_bits(vb2_dma_contig_plane_dma_addr(&b->vb.vb2_buf, 0)), c->camsv + IMGO_BASE_ADDR);
	fbc = readl(c->camsv + CAMSV_IMGO_FBC);
	writel(fbc | FBC_RCNT_INC, c->camsv + CAMSV_IMGO_FBC);
	writel(fbc & ~FBC_RCNT_INC, c->camsv + CAMSV_IMGO_FBC);
}

static irqreturn_t vcam_irq(int irq, void *data)
{
	struct vcam *c = data;
	u32 sta = readl(c->camsv + CAMSV_INT_STATUS);	/* read clears */
	struct vcam_buf *b = NULL;
	u32 seq;

	if (sta & IRQ_ERRORS)
		dev_err_ratelimited(c->dev, "capture error 0x%08x\n", (u32)(sta & IRQ_ERRORS));
	if (!(sta & IRQ_PASS1_DON)) {
		if (sta & IRQ_TG_SOF)
			c->sof_count++;
		return sta ? IRQ_HANDLED : IRQ_NONE;
	}

	spin_lock(&c->buf_lock);
	/*
	 * A frame's done comes before the next frame's start, so a done seen with an SOF is the older frame.
	 * Frames that start with no buffer armed raise SOF but no done: they show as sequence gaps.
	 */
	seq = c->sof_count - 1;
	if (sta & IRQ_TG_SOF)
		c->sof_count++;
	if (c->armed) {
		b = list_first_entry(&c->bufs, struct vcam_buf, list);
		list_del(&b->list);
	}
	arm_next(c);
	spin_unlock(&c->buf_lock);

	if (b) {
		b->vb.sequence = seq;
		b->vb.field = V4L2_FIELD_NONE;
		b->vb.vb2_buf.timestamp = ktime_get_ns();
		vb2_buffer_done(&b->vb.vb2_buf, VB2_BUF_STATE_DONE);
	}
	return IRQ_HANDLED;
}

static void return_bufs(struct vcam *c, enum vb2_buffer_state state)
{
	struct vcam_buf *b, *n;
	unsigned long flags;

	spin_lock_irqsave(&c->buf_lock, flags);
	c->running = false;
	list_for_each_entry_safe(b, n, &c->bufs, list) {
		list_del(&b->list);
		vb2_buffer_done(&b->vb.vb2_buf, state);
	}
	c->armed = false;
	spin_unlock_irqrestore(&c->buf_lock, flags);
}

static void hw_stop(struct vcam *c)
{
	unsigned long flags;

	spin_lock_irqsave(&c->buf_lock, flags);
	c->running = false;
	spin_unlock_irqrestore(&c->buf_lock, flags);
	writel(0, c->camsv + TG_VF_CON);
	writel(0, c->camsv + CAMSV_INT_EN);
	disable_irq(c->irq);	/* waits for a running handler; nothing touches CAMSV once it is off */
	writel(0, c->camsv + TG_SEN_MODE);
	writel(0, c->camsv + CAMSV_MODULE_EN);
	writel(0, c->seninf + SENINF_MUX_CTRL);
	writel(0, c->seninf + SENINF1_CTRL);
	csi0_off(c);
	writel(IMG_CG_ALL, c->camsys + IMG_CG_SET);
	if (isp_power(c, false))
		dev_err(c->dev, "ISP power-down did not ack\n");
	c->powered = false;
}

static int hw_start(struct vcam *c)
{
	u32 v;
	int ret;

	ret = isp_power(c, true);
	if (ret) {
		isp_power(c, false);
		return dev_err_probe(c->dev, ret, "ISP power-up\n");
	}
	c->powered = true;
	writel(IMG_CG_ALL, c->camsys + IMG_CG_CLR);
	writel(MM_CG_SMI_COMMON, c->mmsys + MM_CG_CLR);
	/* No M4U driver: CAMSV0's larb port must address memory physically (resets at power-up). */
	rmw(c->larb2 + LARB_NON_SEC_CON(LARB2_PORT_CAMSV0), BIT(0), 0);
	if (readl(c->larb2 + LARB_NON_SEC_CON(LARB2_PORT_CAMSV0)) & BIT(0)) {
		enable_irq(c->irq);	/* hw_stop disables it */
		hw_stop(c);
		return dev_err_probe(c->dev, -EIO, "larb2 port stays translated\n");
	}

	rmw(c->seninf + SENINF_TOP_CTRL, 0, SENINF_TOP_PCLK_EN);
	csi0_on(c);
	writel(SENINF_EN | FIELD_PREP(SENINF_SRC_SEL, SRC_MIPI), c->seninf + SENINF1_CTRL);
	rmw(c->seninf + SENINF_TOP_MUX_CTRL, 0xf << (MUX_N * 4), 0);	/* SENINF1 into mux 2 */
	v = MUX_EN | MUX_PIX_SEL | FIELD_PREP(MUX_SRC_SEL, SRC_MIPI) | FIELD_PREP(MUX_FIFO_PUSH_EN, 0x1f) |
	    FIELD_PREP(MUX_FIFO_FLUSH_EN, 0x1b) | FIELD_PREP(MUX_FIFO_FULL_WR_EN, 2);
	writel(v | MUX_SW_RST | MUX_IRQ_SW_RST, c->seninf + SENINF_MUX_CTRL);
	writel(v, c->seninf + SENINF_MUX_CTRL);

	writel(TG_DBL_DATA_BUS, c->camsv + TG_SEN_MODE);
	writel(WIDTH << 16, c->camsv + TG_SEN_GRAB_PXL);
	writel(HEIGHT << 16, c->camsv + TG_SEN_GRAB_LIN);
	writel(0x1000, c->camsv + TG_PATH_CFG);
	writel(SW_RST, c->camsv + CAMSV_SW_CTL);
	writel(0, c->camsv + CAMSV_SW_CTL);
	writel(SW_IMGO_RST_TRIG, c->camsv + CAMSV_SW_CTL);
	ret = readl_poll_timeout(c->camsv + CAMSV_SW_CTL, v, v & SW_IMGO_RST_ST, 10, 2000);
	writel(0, c->camsv + CAMSV_SW_CTL);
	if (ret) {
		enable_irq(c->irq);
		hw_stop(c);
		return dev_err_probe(c->dev, ret, "CAMSV DMA reset did not ack\n");
	}
	writel(CLK_ALL, c->camsv + CAMSV_CLK_EN);
	readl(c->camsv + CAMSV_INT_STATUS);
	enable_irq(c->irq);
	writel(IRQ_TG_SOF | IRQ_PASS1_DON | IRQ_ERRORS, c->camsv + CAMSV_INT_EN);
	writel(MODULE_DB_EN | MODULE_TG_EN | MODULE_PAK_EN, c->camsv + CAMSV_MODULE_EN);
	writel(FMT_RAW10, c->camsv + CAMSV_FMT_SEL);
	writel(PAK_RAW8_2PIX, c->camsv + CAMSV_PAK);
	writel(WIDTH - 1, c->camsv + IMGO_XSIZE);
	writel(HEIGHT - 1, c->camsv + IMGO_YSIZE);
	writel(STRIDE_BUS_32 | WIDTH, c->camsv + IMGO_STRIDE);
	writel((0x8 << 28) | 0x80, c->camsv + IMGO_CON);
	writel((0x2 << 16) | (0x2 << 8), c->camsv + IMGO_CON2);
	writel(FBC_EN | FIELD_PREP(FBC_FB_NUM, 1), c->camsv + CAMSV_IMGO_FBC);
	readl(c->camsv + CAMSV_INT_STATUS);
	return 0;
}

static int queue_setup(struct vb2_queue *q, unsigned int *nbuf, unsigned int *nplanes,
		       unsigned int sizes[], struct device *alloc_devs[])
{
	if (*nplanes)
		return sizes[0] < WIDTH * HEIGHT ? -EINVAL : 0;
	*nplanes = 1;
	sizes[0] = WIDTH * HEIGHT;
	return 0;
}

static int buf_prepare(struct vb2_buffer *vb)
{
	if (vb2_plane_size(vb, 0) < WIDTH * HEIGHT)
		return -EINVAL;
	/* CAMSV IMGO takes a 32-bit address and 16-byte aligned lines */
	if (upper_32_bits(vb2_dma_contig_plane_dma_addr(vb, 0)))
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, WIDTH * HEIGHT);
	return 0;
}

static void buf_queue(struct vb2_buffer *vb)
{
	struct vcam *c = vb2_get_drv_priv(vb->vb2_queue);
	struct vcam_buf *b = container_of(to_vb2_v4l2_buffer(vb), struct vcam_buf, vb);
	unsigned long flags;

	spin_lock_irqsave(&c->buf_lock, flags);
	list_add_tail(&b->list, &c->bufs);
	if (c->running && !c->armed)
		arm_next(c);
	spin_unlock_irqrestore(&c->buf_lock, flags);
}

static int start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct vcam *c = vb2_get_drv_priv(q);
	unsigned long flags;
	int ret;

	if (!c->sd) {
		ret = -ENODEV;
		goto err_bufs;
	}
	ret = video_device_pipeline_alloc_start(&c->vdev);
	if (ret)
		goto err_bufs;
	ret = hw_start(c);
	if (ret)
		goto err_pipe;
	c->sof_count = 0;
	spin_lock_irqsave(&c->buf_lock, flags);
	c->running = true;
	arm_next(c);
	spin_unlock_irqrestore(&c->buf_lock, flags);
	writel(TG_DBL_DATA_BUS | TG_CMOS_EN, c->camsv + TG_SEN_MODE);
	rmw(c->camsv + CAMSV_MODULE_EN, 0, MODULE_IMGO_EN);
	writel(TG_VFDATA_EN, c->camsv + TG_VF_CON);
	ret = v4l2_subdev_enable_streams(c->sd, 0, BIT_ULL(0));
	if (ret)
		goto err_hw;
	return 0;

err_hw:
	hw_stop(c);
err_pipe:
	video_device_pipeline_stop(&c->vdev);
err_bufs:
	return_bufs(c, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void stop_streaming(struct vb2_queue *q)
{
	struct vcam *c = vb2_get_drv_priv(q);

	if (c->sd)
		v4l2_subdev_disable_streams(c->sd, 0, BIT_ULL(0));
	hw_stop(c);
	video_device_pipeline_stop(&c->vdev);
	return_bufs(c, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops vcam_qops = {
	.queue_setup = queue_setup,
	.buf_prepare = buf_prepare,
	.buf_queue = buf_queue,
	.start_streaming = start_streaming,
	.stop_streaming = stop_streaming,
};

static void fill_fmt(struct v4l2_format *f)
{
	f->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	f->fmt.pix = (struct v4l2_pix_format){
		.width = WIDTH, .height = HEIGHT, .pixelformat = V4L2_PIX_FMT_SRGGB8,
		.field = V4L2_FIELD_NONE, .bytesperline = WIDTH, .sizeimage = WIDTH * HEIGHT,
		.colorspace = V4L2_COLORSPACE_RAW,
	};
}

static int vidioc_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	strscpy(cap->driver, DRV_NAME, sizeof(cap->driver));
	strscpy(cap->card, "Vortex V3 camera", sizeof(cap->card));
	return 0;
}

static int vidioc_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	if (f->index || (f->mbus_code && f->mbus_code != MEDIA_BUS_FMT_SRGGB10_1X10))
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_SRGGB8;
	return 0;
}

static int vidioc_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	fill_fmt(f);
	return 0;
}

static int vidioc_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct vcam *c = video_drvdata(file);

	if (vb2_is_busy(&c->queue))
		return -EBUSY;
	fill_fmt(f);
	return 0;
}

static int vidioc_enum_framesizes(struct file *file, void *fh, struct v4l2_frmsizeenum *fs)
{
	if (fs->index || fs->pixel_format != V4L2_PIX_FMT_SRGGB8)
		return -EINVAL;
	fs->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	fs->discrete.width = WIDTH;
	fs->discrete.height = HEIGHT;
	return 0;
}

static const struct v4l2_ioctl_ops vcam_ioctl_ops = {
	.vidioc_querycap = vidioc_querycap,
	.vidioc_enum_fmt_vid_cap = vidioc_enum_fmt,
	.vidioc_g_fmt_vid_cap = vidioc_fmt,
	.vidioc_try_fmt_vid_cap = vidioc_fmt,
	.vidioc_s_fmt_vid_cap = vidioc_s_fmt,
	.vidioc_enum_framesizes = vidioc_enum_framesizes,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations vcam_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.read = vb2_fop_read,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

static int vcam_link_validate(struct media_link *link)
{
	return 0;	/* one fixed format end to end: SRGGB10 1600x1200 in, SRGGB8 out */
}

static const struct media_entity_operations vcam_entity_ops = {
	.link_validate = vcam_link_validate,
};

static int nf_bound(struct v4l2_async_notifier *nf, struct v4l2_subdev *sd,
		    struct v4l2_async_connection *asc)
{
	struct vcam *c = container_of(nf, struct vcam, nf);

	c->sd = sd;
	/* exposure and gain stay on the sensor's own subdev node */
	return media_create_pad_link(&sd->entity, 0, &c->vdev.entity, 0,
				     MEDIA_LNK_FL_ENABLED | MEDIA_LNK_FL_IMMUTABLE);
}

static void nf_unbind(struct v4l2_async_notifier *nf, struct v4l2_subdev *sd,
		      struct v4l2_async_connection *asc)
{
	struct vcam *c = container_of(nf, struct vcam, nf);

	mutex_lock(&c->lock);
	c->sd = NULL;
	mutex_unlock(&c->lock);
}

static int nf_complete(struct v4l2_async_notifier *nf)
{
	struct vcam *c = container_of(nf, struct vcam, nf);
	int ret = v4l2_device_register_subdev_nodes(&c->v4l2);

	return ret ?: media_device_register(&c->mdev);
}

static const struct v4l2_async_notifier_operations nf_ops = {
	.bound = nf_bound,
	.complete = nf_complete,
	.unbind = nf_unbind,
};

static int map_irq(struct vcam *c)
{
	struct device_node *np = of_find_compatible_node(NULL, NULL, "mediatek,mt6577-sysirq");
	struct irq_fwspec spec = {
		.param_count = 3,
		.param = { 0 /* GIC_SPI */, CAMSV_IRQ, IRQ_TYPE_LEVEL_LOW },
	};
	int irq;

	if (!np)
		return -ENODEV;
	spec.fwnode = of_fwnode_handle(np);
	irq = irq_create_fwspec_mapping(&spec);
	of_node_put(np);
	return irq ? irq : -EINVAL;
}

static void irq_dispose(void *data)
{
	irq_dispose_mapping((uintptr_t)data);
}

static int vcam_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	static const struct { phys_addr_t base; size_t off; } regs[] = {
		{ 0x14000000, offsetof(struct vcam, mmsys) }, { 0x15000000, offsetof(struct vcam, camsys) },
		{ 0x15001000, offsetof(struct vcam, larb2) }, { 0x15008000, offsetof(struct vcam, seninf) },
		{ 0x15009000, offsetof(struct vcam, camsv) }, { 0x11c10000, offsetof(struct vcam, csi0) },
	};
	struct v4l2_async_connection *asc;
	struct device *sdev;
	struct vcam *c;
	unsigned int i;
	int ret;

	c = devm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->dev = dev;
	platform_set_drvdata(pdev, c);
	c->spm = syscon_regmap_lookup_by_compatible("vortex,v3-spm");
	if (IS_ERR(c->spm))
		return PTR_ERR(c->spm);
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		void __iomem **p = (void __iomem **)((char *)c + regs[i].off);

		*p = devm_ioremap(dev, regs[i].base, SZ_4K);
		if (!*p)
			return -ENOMEM;
	}
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	c->irq = map_irq(c);
	if (c->irq < 0)
		return dev_err_probe(dev, c->irq, "CAMSV interrupt\n");
	ret = devm_add_action_or_reset(dev, irq_dispose, (void *)(uintptr_t)c->irq);
	if (ret)
		return ret;
	ret = devm_request_irq(dev, c->irq, vcam_irq, IRQF_NO_AUTOEN, DRV_NAME, c);
	if (ret)
		return ret;

	sdev = bus_find_device_by_name(&i2c_bus_type, NULL, sensor);
	if (!sdev)
		return dev_err_probe(dev, -EPROBE_DEFER, "sensor %s not found\n", sensor);

	mutex_init(&c->lock);
	spin_lock_init(&c->buf_lock);
	INIT_LIST_HEAD(&c->bufs);

	c->mdev.dev = dev;
	strscpy(c->mdev.model, "Vortex V3 camera", sizeof(c->mdev.model));
	media_device_init(&c->mdev);
	c->v4l2.mdev = &c->mdev;
	ret = v4l2_device_register(dev, &c->v4l2);
	if (ret)
		goto err_media;

	c->queue = (struct vb2_queue){
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
		.io_modes = VB2_MMAP | VB2_DMABUF | VB2_READ,
		.drv_priv = c,
		.buf_struct_size = sizeof(struct vcam_buf),
		.ops = &vcam_qops,
		.mem_ops = &vb2_dma_contig_memops,
		.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC,
		.lock = &c->lock,
		.dev = dev,
		.min_queued_buffers = 1,
	};
	ret = vb2_queue_init(&c->queue);
	if (ret)
		goto err_v4l2;

	c->pad.flags = MEDIA_PAD_FL_SINK | MEDIA_PAD_FL_MUST_CONNECT;
	c->vdev.entity.ops = &vcam_entity_ops;
	ret = media_entity_pads_init(&c->vdev.entity, 1, &c->pad);
	if (ret)
		goto err_v4l2;
	strscpy(c->vdev.name, DRV_NAME, sizeof(c->vdev.name));
	c->vdev.v4l2_dev = &c->v4l2;
	c->vdev.fops = &vcam_fops;
	c->vdev.ioctl_ops = &vcam_ioctl_ops;
	c->vdev.release = video_device_release_empty;
	c->vdev.lock = &c->lock;
	c->vdev.queue = &c->queue;
	c->vdev.device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING | V4L2_CAP_READWRITE |
			      V4L2_CAP_IO_MC;
	video_set_drvdata(&c->vdev, c);
	ret = video_register_device(&c->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_entity;

	v4l2_async_nf_init(&c->nf, &c->v4l2);
	asc = v4l2_async_nf_add_fwnode(&c->nf, dev_fwnode(sdev), struct v4l2_async_connection);
	put_device(sdev);
	if (IS_ERR(asc)) {
		ret = PTR_ERR(asc);
		goto err_nf;
	}
	c->nf.ops = &nf_ops;
	ret = v4l2_async_nf_register(&c->nf);
	if (ret)
		goto err_nf;
	return 0;

err_nf:
	v4l2_async_nf_cleanup(&c->nf);
	video_unregister_device(&c->vdev);
err_entity:
	media_entity_cleanup(&c->vdev.entity);
err_v4l2:
	v4l2_device_unregister(&c->v4l2);
err_media:
	media_device_cleanup(&c->mdev);
	mutex_destroy(&c->lock);
	return ret;
}

static void vcam_remove(struct platform_device *pdev)
{
	struct vcam *c = platform_get_drvdata(pdev);

	media_device_unregister(&c->mdev);
	v4l2_async_nf_unregister(&c->nf);
	v4l2_async_nf_cleanup(&c->nf);
	vb2_video_unregister_device(&c->vdev);	/* stops streaming, so the ISP is off after this */
	media_entity_cleanup(&c->vdev.entity);
	v4l2_device_unregister(&c->v4l2);
	media_device_cleanup(&c->mdev);
	mutex_destroy(&c->lock);
	WARN_ON(c->powered);
}

static struct platform_driver vcam_driver = {
	.probe = vcam_probe,
	.remove = vcam_remove,
	.driver.name = DRV_NAME,
};

static int __init vcam_init(void)
{
	struct platform_device_info info = {
		.name = DRV_NAME,
		.id = PLATFORM_DEVID_NONE,
		.dma_mask = DMA_BIT_MASK(32),
	};
	int ret = platform_driver_register(&vcam_driver);

	if (ret)
		return ret;
	vcam_pdev = platform_device_register_full(&info);
	if (IS_ERR(vcam_pdev)) {
		platform_driver_unregister(&vcam_driver);
		return PTR_ERR(vcam_pdev);
	}
	return 0;
}

static void __exit vcam_exit(void)
{
	platform_device_unregister(vcam_pdev);
	platform_driver_unregister(&vcam_driver);
}

module_init(vcam_init);
module_exit(vcam_exit);
MODULE_DESCRIPTION("Vortex V3 (MT6739) camera capture: SENINF + CAMSV (interim, no DT nodes)");
MODULE_LICENSE("GPL");
