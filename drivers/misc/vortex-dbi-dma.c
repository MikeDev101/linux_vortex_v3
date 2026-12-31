// SPDX-License-Identifier: GPL-2.0-only

#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/interrupt.h>
#include <linux/completion.h>
#include <linux/ktime.h>
#include <linux/delay.h>
#include <linux/sizes.h>

#include <linux/mutex.h>
#include <linux/backlight.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_connector.h>
#include <drm/drm_device.h>
#include <drm/drm_drv.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modes.h>
#include <drm/drm_mode_config.h>
#include <drm/drm_modeset_helper.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>


#define V3_WIDTH	240
#define V3_HEIGHT	320
#define V3_PITCH	(V3_WIDTH * sizeof(u16))
#define V3_FB_SIZE	(V3_PITCH * V3_HEIGHT)


#define MMSYS_CG_CON0	0x100
#define MMSYS_CG_SET0	0x104
#define MMSYS_CG_CLR0	0x108

#define DMA_CLOCKS	(BIT(0) | BIT(1) | BIT(2) | \
			 BIT(3) | BIT(13))



#define MUTEX_CFG	0x008
#define MUTEX0_EN	0x020
#define MUTEX0_GET	0x024
#define MUTEX0_RST	0x028
#define MUTEX0_SOF	0x02c
#define MUTEX0_MOD	0x030

#define MUTEX_RDMA0	BIT(7)

#define RDMA_INTEN	0x000
#define RDMA_INTSTA	0x004
#define RDMA_GLOBAL	0x010
#define RDMA_WIDTH	0x014
#define RDMA_HEIGHT	0x018
#define RDMA_MEM_CON	0x024
#define RDMA_PITCH	0x02c
#define RDMA_SHADOW	0x0bc
#define RDMA_ADDRESS	0xf00

#define RDMA_ENABLE	BIT(0)
#define RDMA_MEMORY	BIT(1)
#define RDMA_SMI_BUSY	BIT(12)

#define DBI_STATUS	0x000
#define DBI_INTEN	0x004
#define DBI_INTSTA	0x008
#define DBI_START	0x00c
#define DBI_PIX_CON	0x018
#define DBI_SCNF	0x028
#define DBI_ROICON	0x060
#define DBI_ROI_CADD	0x064
#define DBI_ROI_DADD	0x068
#define DBI_TIMING	0x01c
#define DBI_ROI_SIZE	0x06c
#define DBI_PATTERN	0x0e8
#define DBI_CMD		0xf80
#define DBI_DATA	0xf90
#define DBI_BUSY	BIT(4)


#define RDMA_IRQ_DONE	BIT(2)
#define RDMA_IRQ_ERRORS	(BIT(3) | BIT(4) | BIT(7))
#define RDMA_IRQ_MASK	(RDMA_IRQ_DONE | RDMA_IRQ_ERRORS)

struct vortex_rdma_irq {
	ktime_t start;
	void __iomem *regs;
	struct completion done;
	u32 status;
	int irq;
	unsigned int count;
};

static irqreturn_t vortex_rdma_irq_handler(int irq, void *data)
{
	struct vortex_rdma_irq *ctx = data;
	u32 status = readl(ctx->regs + RDMA_INTSTA);

	if (!status)
		return IRQ_NONE;

	/* Vendor RDMA status register is cleared by writing zero. */
	writel(0, ctx->regs + RDMA_INTSTA);
	readl(ctx->regs + RDMA_INTSTA);

	ctx->status |= status;
	ctx->count++;

	if (status & RDMA_IRQ_MASK)
		complete(&ctx->done);

	return IRQ_HANDLED;
}

static int vortex_dbi_byte(void __iomem *dbi,
			   unsigned int reg, u8 value)
{
	u32 status;
	int ret;

	ret = readl_poll_timeout(dbi + DBI_STATUS, status,
				 !(status & DBI_BUSY), 1, 10000);
	if (ret)
		return ret;

	writel(value, dbi + reg);
	return 0;
}


static int vortex_dbi_wait(void __iomem *dbi)
{
	u32 status;

	return readl_poll_timeout(dbi + DBI_STATUS, status,
				 !(status & DBI_BUSY), 1, 10000);
}

static int vortex_panel_init(void __iomem *base)
{
	static const struct {
		u8 cmd;
		u8 len;
		u8 data[14];
		u16 delay;
	} seq[] = {
		{ 0x11, 0, {}, 120 },
		{ 0xb2, 5, {0x0c,0x0c,0x00,0x33,0x33}, 0 },
		{ 0xb7, 1, {0x04}, 0 },
		{ 0x3a, 1, {0x05}, 0 },
		{ 0x35, 1, {0x00}, 0 },
		{ 0x44, 2, {0x00,0x00}, 0 },
		{ 0x36, 1, {0x00}, 0 },
		{ 0xbb, 1, {0x1c}, 0 },
		{ 0xc0, 1, {0x2c}, 0 },
		{ 0xc2, 1, {0x01}, 0 },
		{ 0xc3, 1, {0x13}, 0 },
		{ 0xc4, 1, {0x20}, 0 },
		{ 0xc6, 1, {0x0f}, 0 },
		{ 0xd0, 2, {0xa7,0xa1}, 5 },
		{ 0xd0, 2, {0xa4,0xa1}, 0 },
		{ 0xd6, 1, {0xa1}, 0 },
		{ 0xd3, 1, {0x01}, 0 },
		{ 0xe0, 14, {
			0xd0,0x05,0x11,0x17,0x17,0x1f,0x3c,
			0x43,0x4b,0x3d,0x13,0x11,0x1a,0x1d
		}, 0 },
		{ 0xe1, 14, {
			0xd0,0x03,0x0a,0x0b,0x0c,0x26,0x3c,
			0x44,0x4c,0x2a,0x19,0x1a,0x1f,0x23
		}, 0 },
		{ 0x20, 0, {}, 0 },
		{ 0x29, 0, {}, 20 },
	};
	unsigned int i, j;
	int ret;

	ret = vortex_dbi_wait(base);
	if (ret)
		return ret;

	/* Vendor ST7789P3 hardware reset sequence. */
	writel(1, base + 0x010);
	msleep(10);
	writel(0, base + 0x010);
	msleep(10);
	writel(1, base + 0x010);
	msleep(120);

	for (i = 0; i < ARRAY_SIZE(seq); i++) {
		ret = vortex_dbi_byte(base,
				       DBI_CMD, seq[i].cmd);
		if (ret)
			return ret;

		for (j = 0; j < seq[i].len; j++) {
			ret = vortex_dbi_byte(base,
				DBI_DATA, seq[i].data[j]);
			if (ret)
				return ret;
		}

		ret = vortex_dbi_wait(base);
		if (ret)
			return ret;

		if (seq[i].delay)
			msleep(seq[i].delay);
	}

	return 0;
}

static int vortex_dbi_window(void __iomem *dbi)
{
	static const struct {
		unsigned int reg;
		u8 value;
	} seq[] = {
		{ DBI_CMD, 0x2a },
		{ DBI_DATA, 0x00 },
		{ DBI_DATA, 0x00 },
		{ DBI_DATA, 0x00 },
		{ DBI_DATA, 0xef },
		{ DBI_CMD, 0x2b },
		{ DBI_DATA, 0x00 },
		{ DBI_DATA, 0x00 },
		{ DBI_DATA, 0x01 },
		{ DBI_DATA, 0x3f },
		{ DBI_CMD, 0x2c },
	};

	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(seq); i++) {
		ret = vortex_dbi_byte(dbi,
				     seq[i].reg, seq[i].value);
		if (ret)
			return ret;
	}

	return 0;
}

/*
 * How the pixels of a frame are sent; commands always use the boot loader's settings. Writable while running, for
 * finding the panel's limits: a wrong value gives a wrong picture until the next frame with a right one.
 */
#define DBI_PIX_CON_BASE	0x0000080a
#define DBI_TIMING_BASE		0x00117700
#define DBI_ROICON_BASE		0x00000010
#define DBI_PIX_2PIN		BIT(4)		/* with 2PIN_SIZE 2: 16 bits on two pins */
#define DBI_ROICON_16BIT	BIT(6)
#define DBI_SCNF_BASE		0x11000048

/* chip select stays low through a frame: 24.7 ms instead of 30 */
static unsigned int link_pixels = DBI_PIX_CON_BASE | BIT(7);
module_param(link_pixels, uint, 0644);
MODULE_PARM_DESC(link_pixels, "DBI pixel format; bit 7: chip select stays low");

static unsigned int link_timing = 0x00007700;
module_param(link_timing, uint, 0644);
MODULE_PARM_DESC(link_timing, "DBI serial timing; bits 16-23: pauses around each transfer");

static unsigned int link_format = DBI_ROICON_BASE;
module_param(link_format, uint, 0644);
MODULE_PARM_DESC(link_format, "DBI picture format; bits 6-7: 8 or 16 bits per transfer");

static unsigned int link_config = DBI_SCNF_BASE;
module_param(link_config, uint, 0644);
MODULE_PARM_DESC(link_config, "DBI serial configuration; bits 0-2: word size");

static bool link_two_lanes = true;
module_param(link_two_lanes, bool, 0644);
MODULE_PARM_DESC(link_two_lanes, "send pixels on two data pins");

static bool link_lanes_now;

/* The panel's SPI2EN, sent when the setting changes. */
static int vortex_panel_lanes(void __iomem *dbi)
{
	bool want = READ_ONCE(link_two_lanes);
	int ret;

	if (link_lanes_now == want)
		return 0;

	ret = vortex_dbi_byte(dbi, DBI_CMD, 0xe7);
	if (!ret)
		ret = vortex_dbi_byte(dbi, DBI_DATA, want ? 0x10 : 0x00);
	if (!ret)
		ret = vortex_dbi_wait(dbi);
	if (!ret)
		link_lanes_now = want;

	return ret;
}

/* Send one picture; vortex_rdma_finish() must follow. */
static int vortex_rdma_start(struct device *dev,
				   void __iomem *rdma,
				   void __iomem *dbi,
				   void __iomem *mutex,
				   dma_addr_t dma,
				   struct vortex_rdma_irq *ctx)
{
	u32 global, status;
	int ret;

	/* Stop the bootloader's direct-link engine. */
	writel(0, rdma + RDMA_INTEN);

	global = readl(rdma + RDMA_GLOBAL);
	writel(global & ~RDMA_ENABLE, rdma + RDMA_GLOBAL);

	ret = readl_poll_timeout(rdma + RDMA_GLOBAL, global,
				 !(global & (RDMA_ENABLE |
					     RDMA_SMI_BUSY)),
				 10, 100000);
	if (ret) {
		dev_err(dev, "V3DMA: inherited RDMA stop failed\n");
		return ret;
	}

	ret = readl_poll_timeout(dbi + DBI_STATUS, status,
				 !(status & DBI_BUSY), 10, 100000);
	if (ret)
		return ret;


	dev_dbg(dev,
		 "V3DMA: inherited MUTEX CFG=%08x EN=%08x GET=%08x SOF=%08x MOD=%08x\n",
		 readl(mutex + MUTEX_CFG),
		 readl(mutex + MUTEX0_EN),
		 readl(mutex + MUTEX0_GET),
		 readl(mutex + MUTEX0_SOF),
		 readl(mutex + MUTEX0_MOD));

	/* Stop inherited mutex0 before reconfiguration. */
	writel(0, mutex + MUTEX0_EN);

	ret = readl_poll_timeout(mutex + MUTEX0_EN,
				 status, !(status & BIT(0)),
				 10, 10000);
	if (ret)
		return ret;

	writel(0, mutex + MUTEX_CFG);
	writel(0, mutex + MUTEX0_SOF);
	writel(MUTEX_RDMA0, mutex + MUTEX0_MOD);

	dev_dbg(dev,
		 "V3DMA: configured MUTEX EN=%08x SOF=%08x MOD=%08x\n",
		 readl(mutex + MUTEX0_EN),
		 readl(mutex + MUTEX0_SOF),
		 readl(mutex + MUTEX0_MOD));

	if (readl(mutex + MUTEX0_SOF) != 0 ||
	    readl(mutex + MUTEX0_MOD) != MUTEX_RDMA0)
		return -EIO;

	/* Preserve inherited FIFO and QoS configuration. */
	writel(0, rdma + RDMA_INTSTA);
	writel(2, rdma + RDMA_SHADOW);

	writel(V3_WIDTH, rdma + RDMA_WIDTH);
	writel(V3_HEIGHT, rdma + RDMA_HEIGHT);
	writel(BIT(12), rdma + RDMA_MEM_CON);
	writel(V3_PITCH, rdma + RDMA_PITCH);
	writel(lower_32_bits(dma), rdma + RDMA_ADDRESS);

	/* Linear RGB565 memory mode, engine still disabled. */
	writel((global & ~RDMA_ENABLE) | RDMA_MEMORY,
	       rdma + RDMA_GLOBAL);

	/* Verified single-pin DBI hardware pixel format. */
	writel(0, dbi + DBI_INTEN);
	writel(0, dbi + DBI_PATTERN);
	writel(DBI_PIX_CON_BASE, dbi + DBI_PIX_CON);
	writel(DBI_ROICON_BASE, dbi + DBI_ROICON);
	writel(DBI_SCNF_BASE, dbi + DBI_SCNF);
	writel(0x80, dbi + DBI_ROI_CADD);
	writel(0x90, dbi + DBI_ROI_DADD);

	writel((V3_HEIGHT << 16) | V3_WIDTH,
	       dbi + DBI_ROI_SIZE);

	ret = vortex_panel_lanes(dbi);
	if (ret)
		return ret;

	ret = vortex_dbi_window(dbi);
	if (!ret)
		ret = vortex_dbi_wait(dbi);
	if (ret)
		return ret;

	writel(READ_ONCE(link_timing), dbi + DBI_TIMING);
	writel(READ_ONCE(link_config), dbi + DBI_SCNF);
	writel(READ_ONCE(link_pixels) | (link_lanes_now ? DBI_PIX_2PIN : 0),
	       dbi + DBI_PIX_CON);
	writel(READ_ONCE(link_format) | (link_lanes_now ? DBI_ROICON_16BIT : 0),
	       dbi + DBI_ROICON);

	dev_dbg(dev,
		 "V3DMA: prepared GLOBAL=%08x MEM=%08x ADDR=%08x PITCH=%08x\n",
		 readl(rdma + RDMA_GLOBAL),
		 readl(rdma + RDMA_MEM_CON),
		 readl(rdma + RDMA_ADDRESS),
		 readl(rdma + RDMA_PITCH));


	/* Reset software and hardware completion state. */
	writel(0, rdma + RDMA_INTEN);
	readl(rdma + RDMA_INTEN);
	synchronize_irq(ctx->irq);

	reinit_completion(&ctx->done);
	ctx->status = 0;

	writel(0, rdma + RDMA_INTSTA);
	readl(rdma + RDMA_INTSTA);

	writel(RDMA_IRQ_MASK, rdma + RDMA_INTEN);

	/* Make framebuffer contents visible before starting DMA. */
	dma_wmb();

	ctx->start = ktime_get();

	writel(readl(rdma + RDMA_GLOBAL) | RDMA_ENABLE,
	       rdma + RDMA_GLOBAL);

	writel(0, dbi + DBI_START);
	writel(BIT(15), dbi + DBI_START);

	/* Supply a single start-of-frame event to RDMA0. */
	writel(1, mutex + MUTEX0_EN);

	return 0;
}

/* Wait until the picture is out, then stop the engine. */
static int vortex_rdma_finish(struct device *dev,
			      void __iomem *rdma,
			      void __iomem *dbi,
			      void __iomem *mutex,
			      struct vortex_rdma_irq *ctx)
{
	u32 dbi_status, dbi_irq, global, status, irq;
	ktime_t start = ctx->start;
	int ret, stop_ret;



	/* Require fresh RDMA completion or a hardware error. */

	ret = wait_for_completion_timeout(
		&ctx->done, msecs_to_jiffies(200)) ? 0 : -ETIMEDOUT;

	/* Prevent new IRQs and collect the final status. */
	writel(0, rdma + RDMA_INTEN);
	readl(rdma + RDMA_INTEN);
	synchronize_irq(ctx->irq);

	irq = ctx->status | readl(rdma + RDMA_INTSTA);
	writel(0, rdma + RDMA_INTSTA);

	if (!ret && !(irq & RDMA_IRQ_DONE))
		ret = -EIO;


	dbi_status = readl(dbi + DBI_STATUS);
	dbi_irq = readl(dbi + DBI_INTSTA);

	dev_dbg(dev,
		 "V3DMA: RDMA wait=%d IRQ=%08x DBI=%08x DBI_IRQ=%08x elapsed=%lld us\n",
		 ret, irq, dbi_status, dbi_irq,
		 (long long)ktime_us_delta(ktime_get(), start));

	dev_dbg(dev,
		 "V3DMA: counters IN=%u/%u OUT=%u/%u\n",
		 readl(rdma + 0x0f0),
		 readl(rdma + 0x0f4),
		 readl(rdma + 0x0f8),
		 readl(rdma + 0x0fc));

	if (!ret && (irq & (BIT(3) | BIT(4) | BIT(7))))
		ret = -EIO;

	if (!ret)
		ret = readl_poll_timeout(dbi + DBI_STATUS,
					 status,
					 !(status & DBI_BUSY),
					 10, 200000);

	dev_dbg(dev,
		 "V3DMA: transfer result=%d total=%lld us\n",
		 ret,
		 (long long)ktime_us_delta(ktime_get(), start));


	dev_dbg(dev,
		 "V3DMA: post-transfer MUTEX EN=%08x GET=%08x GLOBAL=%08x\n",
		 readl(mutex + MUTEX0_EN),
		 readl(mutex + MUTEX0_GET),
		 readl(rdma + RDMA_GLOBAL));

	/* Prevent further frame triggers. */
	writel(0, mutex + MUTEX0_EN);

	/* Stop memory fetching before releasing any resources. */
	writel(readl(rdma + RDMA_GLOBAL) & ~RDMA_ENABLE,
	       rdma + RDMA_GLOBAL);

	stop_ret = readl_poll_timeout(rdma + RDMA_GLOBAL,
				      global,
				      !(global & (RDMA_ENABLE |
						  RDMA_SMI_BUSY)),
				      10, 100000);

	dev_dbg(dev, "V3DMA: stop=%d GLOBAL=%08x\n",
		 stop_ret, global);

	if (stop_ret) {
		dev_err(dev,
			"V3DMA: engine not quiescent; retain buffer and clocks\n");
		return stop_ret;
	}

	writel(0, rdma + RDMA_INTEN);

	if (readl(dbi + DBI_STATUS) & DBI_BUSY) {
		writel(BIT(0), dbi + DBI_START);
		writel(0, dbi + DBI_START);
	}

	writel(0, dbi + DBI_START);
	writel(DBI_PIX_CON_BASE, dbi + DBI_PIX_CON);
	writel(DBI_ROICON_BASE, dbi + DBI_ROICON);
	writel(DBI_SCNF_BASE, dbi + DBI_SCNF);
	writel(DBI_TIMING_BASE, dbi + DBI_TIMING);

	return ret;
}


struct vortex_drm {
	struct drm_device drm;
	struct work_struct finish;	/* waits for the picture being sent */
	struct workqueue_struct *finish_wq;
	struct drm_simple_display_pipe pipe;
	struct drm_connector connector;

	struct mutex lock;
	__le32 line[V3_WIDTH];	/* one XRGB8888 line, under lock */
	struct vortex_rdma_irq irq;

	void __iomem *rdma;
	void __iomem *dbi;
	void __iomem *mutex;
	void __iomem *mmsys;
	void __iomem *larb;

	/* one is being sent while the next picture goes into the other */
	void *scanout[2];
	dma_addr_t scanout_dma[2];
	unsigned int back;

	struct backlight_device *backlight;
	bool panel_asleep;
	bool enabled;
	bool faulted;
	unsigned long frames;
};

static const struct drm_display_mode vortex_mode = {
	DRM_MODE("240x320", DRM_MODE_TYPE_DRIVER |
		 DRM_MODE_TYPE_PREFERRED,
		 2304,
		 240, 240, 240, 240, 0,
		 320, 320, 320, 320, 0, 0),
};

static int vortex_connector_get_modes(
	struct drm_connector *connector)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &vortex_mode);
	if (!mode)
		return 0;

	drm_mode_probed_add(connector, mode);
	return 1;
}

static enum drm_connector_status vortex_connector_detect(
	struct drm_connector *connector, bool force)
{
	return connector_status_connected;
}

static const struct drm_connector_helper_funcs
vortex_connector_helper_funcs = {
	.get_modes = vortex_connector_get_modes,
};

static const struct drm_connector_funcs vortex_connector_funcs = {
	.detect = vortex_connector_detect,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.reset = drm_atomic_helper_connector_reset,
	.atomic_duplicate_state =
		drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state =
		drm_atomic_helper_connector_destroy_state,
};

static enum drm_mode_status vortex_pipe_mode_valid(
	struct drm_simple_display_pipe *pipe,
	const struct drm_display_mode *mode)
{
	if (mode->hdisplay != V3_WIDTH)
		return MODE_BAD_HVALUE;

	if (mode->vdisplay != V3_HEIGHT)
		return MODE_BAD_VVALUE;

	if (drm_mode_vrefresh(mode) != 30)
		return MODE_BAD;

	return MODE_OK;
}

static int vortex_pipe_check(
	struct drm_simple_display_pipe *pipe,
	struct drm_plane_state *plane_state,
	struct drm_crtc_state *crtc_state)
{
	struct drm_framebuffer *fb = plane_state->fb;
	struct drm_gem_dma_object *obj;
	u64 end;

	crtc_state->no_vblank = true;

	if (!fb)
		return 0;

	if (fb->format->format != DRM_FORMAT_RGB565 &&
	    fb->format->format != DRM_FORMAT_XRGB8888)
		return -EINVAL;

	if (fb->modifier != DRM_FORMAT_MOD_LINEAR)
		return -EINVAL;

	if (fb->width != V3_WIDTH ||
	    fb->height != V3_HEIGHT ||
	    fb->pitches[0] < V3_WIDTH * fb->format->cpp[0])
		return -EINVAL;

	if (plane_state->src_x || plane_state->src_y)
		return -EINVAL;

	if (plane_state->src_w != (V3_WIDTH << 16) ||
	    plane_state->src_h != (V3_HEIGHT << 16))
		return -EINVAL;

	obj = drm_fb_dma_get_gem_obj(fb, 0);
	if (!obj || !obj->vaddr)
		return -EINVAL;

	/* Initial implementation accepts local GEM allocations only. */
	if (obj->base.import_attach || obj->map_noncoherent)
		return -EINVAL;

	end = (u64)fb->offsets[0] +
	      (u64)(V3_HEIGHT - 1) * fb->pitches[0] +
	      V3_WIDTH * fb->format->cpp[0];

	if (end > obj->base.size)
		return -EINVAL;

	return 0;
}

static void vortex_finish_work(struct work_struct *work)
{
	struct vortex_drm *v = container_of(work, struct vortex_drm, finish);
	int ret;

	ret = vortex_rdma_finish(v->drm.dev, v->rdma, v->dbi, v->mutex, &v->irq);
	if (ret) {
		v->faulted = true;
		dev_err(v->drm.dev,
			"V3DRM: transfer failed: %d; rendering disabled\n",
			ret);
		return;
	}

	v->frames++;

	if (v->frames == 1 || !(v->frames % 120))
		dev_info(v->drm.dev,
			 "V3DRM: rendered=%lu IRQs=%u\n",
			 v->frames, v->irq.count);
}

static void vortex_flush_locked(
	struct vortex_drm *v,
	struct drm_framebuffer *fb)
{
	struct drm_gem_dma_object *obj;
	const u8 *src;
	u8 *dst;
	unsigned int y;
	int ret;

	if (!fb || !v->enabled || v->faulted)
		return;

	obj = drm_fb_dma_get_gem_obj(fb, 0);
	if (!obj || !obj->vaddr)
		return;

	src = (const u8 *)obj->vaddr + fb->offsets[0];
	dst = v->scanout[v->back];

	if (fb->format->format == DRM_FORMAT_RGB565) {
		for (y = 0; y < V3_HEIGHT; y++) {
			memcpy(dst + y * V3_PITCH,
			       src + y * fb->pitches[0],
			       V3_PITCH);
		}
	} else {
		unsigned int x;

		/*
		 * The framebuffer is mapped uncached, where each load costs
		 * the same whatever its size: copy a line at a time instead
		 * of reading single bytes (30.4 ms a frame against 2.1 ms).
		 */
		for (y = 0; y < V3_HEIGHT; y++) {
			__le16 *out = (__le16 *)(dst + y * V3_PITCH);

			memcpy(v->line, src + y * fb->pitches[0],
			       sizeof(v->line));

			for (x = 0; x < V3_WIDTH; x++) {
				u32 pixel = le32_to_cpu(v->line[x]);

				out[x] = cpu_to_le16(((pixel >> 8) & 0xf800) |
						     ((pixel >> 5) & 0x07e0) |
						     ((pixel >> 3) & 0x001f));
			}
		}
	}

	dma_wmb();

	/* The previous picture must be out before the engine is touched. */
	flush_work(&v->finish);
	if (v->faulted)
		return;

	if (readl(v->rdma + RDMA_GLOBAL) &
	    (RDMA_ENABLE | RDMA_SMI_BUSY)) {
		v->faulted = true;
		dev_err(v->drm.dev,
			"V3DRM: RDMA unexpectedly active; rendering disabled\n");
		return;
	}

	ret = vortex_rdma_start(v->drm.dev, v->rdma, v->dbi, v->mutex,
				v->scanout_dma[v->back], &v->irq);
	if (ret) {
		v->faulted = true;
		dev_err(v->drm.dev,
			"V3DRM: start failed: %d; rendering disabled\n", ret);
		return;
	}

	v->back ^= 1;
	queue_work(v->finish_wq, &v->finish);
}


/* Caller must hold v->lock and ensure RDMA is quiescent. */
static int vortex_panel_command(struct vortex_drm *v,
				u8 cmd, unsigned int delay_ms)
{
	int ret;

	ret = vortex_dbi_byte(v->dbi, DBI_CMD, cmd);
	if (ret)
		return ret;

	ret = vortex_dbi_wait(v->dbi);
	if (ret)
		return ret;

	if (delay_ms)
		msleep(delay_ms);

	return 0;
}

static int vortex_panel_sleep(struct vortex_drm *v)
{
	int ret;

	if (v->panel_asleep)
		return 0;

	backlight_disable(v->backlight);
	flush_work(&v->finish);

	if (readl(v->rdma + RDMA_GLOBAL) &
	    (RDMA_ENABLE | RDMA_SMI_BUSY))
		return -EBUSY;

	ret = vortex_panel_command(v, 0x28, 50);
	if (ret)
		return ret;

	ret = vortex_panel_command(v, 0x10, 120);
	if (ret)
		return ret;

	v->panel_asleep = true;

	dev_info(v->drm.dev, "V3PANEL: entered sleep\n");

	return 0;
}

static int vortex_panel_wake(struct vortex_drm *v)
{
	int ret;

	if (!v->panel_asleep)
		return 0;

	ret = vortex_panel_command(v, 0x11, 120);
	if (ret)
		return ret;

	ret = vortex_panel_command(v, 0x29, 20);
	if (ret)
		return ret;

	v->panel_asleep = false;

	dev_info(v->drm.dev, "V3PANEL: exited sleep\n");

	return 0;
}

static void vortex_pipe_enable(
	struct drm_simple_display_pipe *pipe,
	struct drm_crtc_state *crtc_state,
	struct drm_plane_state *plane_state)
{
	struct vortex_drm *v =
		container_of(pipe, struct vortex_drm, pipe);

	int ret;

	mutex_lock(&v->lock);

	if (v->faulted)
		goto out;

	ret = vortex_panel_wake(v);
	if (ret) {
		v->faulted = true;
		dev_err(v->drm.dev,
			"V3PANEL: wake failed: %d\n", ret);
		goto out;
	}

	v->enabled = true;

	vortex_flush_locked(v, plane_state->fb);
	flush_work(&v->finish);		/* no light before the picture is there */

	if (!v->faulted)
		backlight_enable(v->backlight);

out:
	mutex_unlock(&v->lock);
}

static void vortex_pipe_disable(
	struct drm_simple_display_pipe *pipe)
{
	struct vortex_drm *v =
		container_of(pipe, struct vortex_drm, pipe);

	mutex_lock(&v->lock);

	v->enabled = false;

	if (vortex_panel_sleep(v)) {
		v->faulted = true;
		dev_err(v->drm.dev, "V3PANEL: sleep failed\n");
	}

	mutex_unlock(&v->lock);
}

static void vortex_pipe_update(
	struct drm_simple_display_pipe *pipe,
	struct drm_plane_state *old_state)
{
	struct vortex_drm *v =
		container_of(pipe, struct vortex_drm, pipe);

	mutex_lock(&v->lock);

	vortex_flush_locked(v, pipe->plane.state->fb);

	mutex_unlock(&v->lock);
}

static const struct drm_simple_display_pipe_funcs
vortex_pipe_funcs = {
	.mode_valid = vortex_pipe_mode_valid,
	.check = vortex_pipe_check,
	.enable = vortex_pipe_enable,
	.disable = vortex_pipe_disable,
	.update = vortex_pipe_update,
};

static const struct drm_mode_config_funcs
vortex_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

static const u32 vortex_formats[] = {
	DRM_FORMAT_RGB565,
	DRM_FORMAT_XRGB8888,
};

static const u64 vortex_modifiers[] = {
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID,
};

DEFINE_DRM_GEM_DMA_FOPS(vortex_drm_fops);

static const struct drm_driver vortex_drm_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET |
			   DRIVER_ATOMIC,
	.fops = &vortex_drm_fops,
	DRM_GEM_DMA_DRIVER_OPS,
	DRM_FBDEV_DMA_DRIVER_OPS,
	.name = "vortex-inner",
	.desc = "Vortex V3 internal LCD",
	.major = 1,
	.minor = 0,
};

static int vortex_dbi_dma_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct vortex_drm *v;
	struct drm_device *drm;
	void __iomem *spm;
	u32 global, clocks;
	int i, ret;

	v = devm_drm_dev_alloc(dev, &vortex_drm_driver,
			       struct vortex_drm, drm);
	if (IS_ERR(v))
		return PTR_ERR(v);

	drm = &v->drm;

	v->backlight = devm_of_find_backlight(dev);
	if (IS_ERR(v->backlight))
		return dev_err_probe(dev, PTR_ERR(v->backlight),
				     "Failed to acquire internal backlight\n");
	if (!v->backlight)
		return -ENODEV;

	mutex_init(&v->lock);
	platform_set_drvdata(pdev, v);

	v->rdma = devm_platform_ioremap_resource(pdev, 0);
	v->mmsys = devm_platform_ioremap_resource(pdev, 1);
	v->larb = devm_platform_ioremap_resource(pdev, 2);
	v->mutex = devm_platform_ioremap_resource(pdev, 3);
	v->dbi = devm_platform_ioremap_resource(pdev, 4);

	spm = devm_ioremap(dev, 0x10006000, 0x1000);

	if (IS_ERR(v->rdma) || IS_ERR(v->mmsys) ||
	    IS_ERR(v->larb) || IS_ERR(v->mutex) ||
	    IS_ERR(v->dbi) || !spm)
		return -ENODEV;

	/* Verify inherited power-domain configuration. */
	if (!(readl(spm + 0x180) & BIT(3)) ||
	    !(readl(spm + 0x184) & BIT(3)))
		return -ENODEV;

	clocks = readl(v->mmsys + MMSYS_CG_CON0);

	if (clocks & (DMA_CLOCKS | BIT(22) | BIT(23))) {
		dev_err(dev, "V3DRM: inherited clocks unavailable\n");
		return -EIO;
	}

	if (readl(v->mmsys + 0xf20) != 3 ||
	    readl(v->mmsys + 0xf28) != 1 ||
	    (readl(v->larb + 0x384) & BIT(0))) {
		dev_err(dev, "V3DRM: invalid display routing\n");
		return -EIO;
	}

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	/* Stop inherited direct-link RDMA operation. */
	writel(0, v->rdma + RDMA_INTEN);

	writel(readl(v->rdma + RDMA_GLOBAL) & ~RDMA_ENABLE,
	       v->rdma + RDMA_GLOBAL);

	ret = readl_poll_timeout(v->rdma + RDMA_GLOBAL,
				 global,
				 !(global & (RDMA_ENABLE |
					     RDMA_SMI_BUSY)),
				 10, 100000);
	if (ret)
		return ret;


	/*
	 * Preserve the verified inherited DBI bus configuration.
	 * Refuse panel initialization if it is unexpected.
	 */
	if (readl(v->dbi + DBI_TIMING) != 0x00117700 ||
	    readl(v->dbi + DBI_SCNF) != 0x11000048) {
		dev_err(dev, "V3PANEL: unexpected DBI configuration\n");
		return -EIO;
	}

	writel(0, v->mutex + MUTEX0_EN);
	writel(0, v->dbi + DBI_INTEN);
	writel(0, v->dbi + DBI_PATTERN);

	backlight_disable(v->backlight);

	ret = vortex_panel_init(v->dbi);
	if (ret)
		return dev_err_probe(dev, ret,
				     "V3PANEL: initialization failed\n");

	dev_info(dev, "V3PANEL: ST7789P3 initialized by DRM driver\n");

	for (i = 0; i < ARRAY_SIZE(v->scanout); i++) {
		v->scanout[i] = dmam_alloc_coherent(dev, V3_FB_SIZE,
						    &v->scanout_dma[i],
						    GFP_KERNEL);
		if (!v->scanout[i])
			return -ENOMEM;

		if ((u64)v->scanout_dma[i] + V3_FB_SIZE - 1 >
		    DMA_BIT_MASK(32))
			return -ERANGE;
	}

	INIT_WORK(&v->finish, vortex_finish_work);
	v->finish_wq = devm_alloc_ordered_workqueue(dev, "vortex-inner",
						    WQ_HIGHPRI);
	if (!v->finish_wq)
		return -ENOMEM;

	v->irq.regs = v->rdma;
	v->irq.irq = platform_get_irq(pdev, 0);

	if (v->irq.irq < 0)
		return v->irq.irq;

	init_completion(&v->irq.done);

	writel(0, v->rdma + RDMA_INTEN);
	writel(0, v->rdma + RDMA_INTSTA);
	readl(v->rdma + RDMA_INTSTA);

	ret = devm_request_irq(dev, v->irq.irq,
			       vortex_rdma_irq_handler, 0,
			       "vortex-inner-rdma", &v->irq);
	if (ret)
		return ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	drm->mode_config.min_width = V3_WIDTH;
	drm->mode_config.max_width = V3_WIDTH;
	drm->mode_config.min_height = V3_HEIGHT;
	drm->mode_config.max_height = V3_HEIGHT;
	drm->mode_config.preferred_depth = 16;
	drm->mode_config.funcs = &vortex_mode_config_funcs;

	ret = drm_connector_init(
		drm, &v->connector, &vortex_connector_funcs,
		DRM_MODE_CONNECTOR_DPI);
	if (ret)
		return ret;

	drm_connector_helper_add(
		&v->connector, &vortex_connector_helper_funcs);

	ret = drm_simple_display_pipe_init(
		drm, &v->pipe, &vortex_pipe_funcs,
		vortex_formats, ARRAY_SIZE(vortex_formats),
		vortex_modifiers, &v->connector);

	if (ret)
		return ret;

	drm_mode_config_reset(drm);

	mutex_lock(&v->lock);

	memset(v->scanout[0], 0, V3_FB_SIZE);
	dma_wmb();

	ret = vortex_rdma_start(dev, v->rdma, v->dbi, v->mutex,
				v->scanout_dma[0], &v->irq);
	if (!ret)
		ret = vortex_rdma_finish(dev, v->rdma, v->dbi, v->mutex,
					 &v->irq);

	if (ret) {
		v->faulted = true;
		dev_err(dev,
			"V3PANEL: initial black frame failed: %d\n",
			ret);
	} else {
		dev_info(dev,
			 "V3PANEL: initial black frame completed\n");
	}

	if (!v->faulted) {
		ret = vortex_panel_sleep(v);
		if (ret) {
			v->faulted = true;
			dev_err(dev, "V3PANEL: initial sleep failed: %d\n",
				ret);
		}
	}

	mutex_unlock(&v->lock);

	ret = drm_dev_register(drm, 0);
	if (ret)
		return ret;

	drm_client_setup(drm, NULL);

	dev_info(dev,
		 "V3DRM: registered internal LCD, scanout=%pad IRQ=%d\n",
		 &v->scanout_dma[0], v->irq.irq);

	return 0;
}


static void vortex_dbi_dma_shutdown(struct platform_device *pdev)
{
	struct vortex_drm *v = platform_get_drvdata(pdev);

	drm_atomic_helper_shutdown(&v->drm);

	mutex_lock(&v->lock);

	v->enabled = false;

	if (!v->panel_asleep && vortex_panel_sleep(v))
		dev_warn(&pdev->dev, "V3PANEL: shutdown sleep failed\n");

	mutex_unlock(&v->lock);
}

static int __maybe_unused vortex_dbi_dma_suspend(struct device *dev)
{
	struct vortex_drm *v = dev_get_drvdata(dev);
	int ret;

	ret = drm_mode_config_helper_suspend(&v->drm);
	if (ret)
		return ret;

	mutex_lock(&v->lock);

	if (!v->panel_asleep || v->faulted)
		ret = -EIO;

	mutex_unlock(&v->lock);

	if (ret) {
		drm_mode_config_helper_resume(&v->drm);
		return ret;
	}

	dev_info(dev, "V3DISPLAY: system suspend prepared\n");

	return 0;
}

static int __maybe_unused vortex_dbi_dma_resume(struct device *dev)
{
	struct vortex_drm *v = dev_get_drvdata(dev);
	int ret;

	ret = drm_mode_config_helper_resume(&v->drm);
	if (ret)
		return ret;

	dev_info(dev, "V3DISPLAY: system resume completed\n");

	return 0;
}

static const struct dev_pm_ops vortex_dbi_dma_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(vortex_dbi_dma_suspend,
				vortex_dbi_dma_resume)
};

static const struct of_device_id vortex_dbi_dma_of_match[] = {
	{ .compatible = "vortex,v3-display-dma-trial" },
	{ }
};

MODULE_DEVICE_TABLE(of, vortex_dbi_dma_of_match);

static struct platform_driver vortex_dbi_dma_driver = {
	.probe = vortex_dbi_dma_probe,
	.shutdown = vortex_dbi_dma_shutdown,
	.driver = {
		.name = "vortex-inner-drm",
		.pm = &vortex_dbi_dma_pm_ops,
		.suppress_bind_attrs = true,
		.of_match_table = vortex_dbi_dma_of_match,
	},
};

module_platform_driver(vortex_dbi_dma_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Vortex V3 internal LCD DRM driver");
