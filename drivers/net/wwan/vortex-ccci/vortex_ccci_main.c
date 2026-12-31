// SPDX-License-Identifier: GPL-2.0-only
/*
 * vortex-ccci: MT6739 MD1 (Gen93 LR12A modem) driver for the Linux WWAN
 * subsystem, so that ModemManager can drive the Vortex V3 modem.
 *
 * This is a draft skeleton: it compiles against Linux 6.18 but has not run
 * on hardware. The sequence below follows MediaTek's GPL vendor driver
 * (eccci/mt6739/md_sys1_platform.c md_cd_power_on / md_cd_let_md_go and
 * clk/mediatek/clk-mt6739-pg.c spm_mtcmos_ctrl_md1) step by step; each step
 * says where it came from.
 *
 * The modem firmware is loaded and authenticated by MediaTek LK before Linux
 * starts. This driver never reads or writes md1img/md1dsp/nvram partitions.
 */
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/seq_file.h>
#include <linux/slab.h>

#include "vortex_ccci.h"

/* ---- module parameters ------------------------------------------------- */

static char *lk_info;
module_param(lk_info, charp, 0444);
MODULE_PARM_DESC(lk_info,
	"LK ccci,modem_info_v2 as <base>,<size>,<tags>,<version> (from the boot hand-off)");

/* Off: an unverified modem power-on must be somebody's decision ("start" in the control file). */
static bool autostart;
module_param(autostart, bool, 0644);
MODULE_PARM_DESC(autostart,
	"Start the modem as soon as the fs and rpc services have opened their devices (default off)");
/* The modem's carrier profile (SBP), sent in its boot data; read at every start, so a stop and start applies a change */
unsigned int vccci_sbp;
module_param_named(sbp, vccci_sbp, uint, 0644);
MODULE_PARM_DESC(sbp, "carrier profile (SBP id) the modem boots with; 0 is the generic one");

static unsigned int hs2_timeout_s = 120;
module_param(hs2_timeout_s, uint, 0644);
MODULE_PARM_DESC(hs2_timeout_s, "Seconds to wait for handshake 2 (NVRAM reads happen here)");

/* ---- register offsets -------------------------------------------------- */

/* infracfg_ao (0x10001000), eccci/mt6739/cldma_reg.h */
#define INFRA_AP2MD_DUMMY	0x370
#define INFRA_AP2MD_DUMMY_BIT	BIT(0)
#define INFRA_PERI2MD_PROT_EN	0x220
#define INFRA_PERI2MD_PROT_RDY	0x228
#define INFRA_PERI2MD_PROT_SET	0x2a0
#define INFRA_PERI2MD_PROT_CLR	0x2a4
#define INFRA_PERI2MD_BIT	BIT(7)
#define INFRA_MD2PERI_PROT_EN	0x250
#define INFRA_MD2PERI_PROT_RDY	0x258
#define INFRA_MD2PERI_PROT_SET	0x2a8
#define INFRA_MD2PERI_PROT_CLR	0x2ac
#define INFRA_MD2PERI_BIT	BIT(6)
#define INFRA_AO_MD_SRCCLKENA	0xf0c
/* MD1 MTCMOS bus protection, clk-mt6739-pg.c */
#define INFRA_TOPAXI_PROTECTEN_STA1	0x228
#define INFRA_TOPAXI_PROTECTEN_STA1_1	0x258
#define MD1_PROT_MASK		(BIT(3) | BIT(4) | BIT(7))
#define MD1_PROT_2ND_MASK	BIT(6)

/* SPM (0x10006000), clk-mt6739-pg.c */
#define SPM_POWERON_CONFIG_EN	0x000
#define SPM_PROJECT_CODE	0x0b16
#define SPM_PWR_STATUS		0x180
#define SPM_PWR_STATUS_2ND	0x184
#define SPM_MD1_PWR_CON		0x320
#define SPM_MD_SRAM_ISO_CON	0x394
#define SPM_MD_EXTRA_PWR_CON	0x398
#define PWR_RST_B		BIT(0)
#define PWR_ISO			BIT(1)
#define PWR_ON			BIT(2)
#define PWR_ON_2ND		BIT(3)
#define MD_PWR_CLK_DIS		BIT(5)
#define MD1_SRAM_PDN		BIT(6)
#define MD1_PWR_STA		BIT(0)

/* topckgen (0x10000000) CLK_MODE: md1 clock gating bits 8-9 */
#define TOPCKGEN_CLK_MODE	0x000
#define TOP_MD1_CLK_GATE	(BIT(8) | BIT(9))

/* AP-visible modem registers, eccci/mt6739/modem_reg_base.h */
#define MD_BOOT_VECTOR_EN	0x20000024
#define MD_RGU_BASE		0x200f0100
#define MDTOP_PLLMIXED_BASE	0x20140000
#define MDTOP_CLKSW_BASE	0x20150000
#define MD1_CFG_BOOT_STATS	0x1020e300
#define WDT_MD_MODE		0x0000
#define WDT_MD_MODE_KEY		0x55000030

#define VMODEM_UV		800000	/* vmd1_pmic_setting_on(): vosel 0x30 */

/* ---- state ------------------------------------------------------------- */

static const char * const state_names[] = {
	[VCCCI_GATED] = "md1:0",
	[VCCCI_BOOT_HS1] = "md1:1",
	[VCCCI_BOOT_HS2] = "md1:3",
	[VCCCI_READY] = "md1:4",
	[VCCCI_EXCEPTION] = "md1:5",
	[VCCCI_STOPPED] = "md1:0",
};

/* May be called from hard IRQ context: the sleeping parts go to a work. */
void vccci_set_state(struct vccci *md, enum vccci_md_state st)
{
	if (md->state == st)
		return;
	dev_info(md->dev, "modem state %s -> %s\n", state_names[md->state],
		 state_names[st]);
	md->state = st;
	schedule_work(&md->state_work);
}

static void vccci_state_work(struct work_struct *work)
{
	struct vccci *md = container_of(work, struct vccci, state_work);

	sysfs_notify(&md->dev->kobj, NULL, "state");
	vccci_net_state(md);
	vccci_ccb_state_changed(md);
	if (md->state == VCCCI_EXCEPTION) {
		/* ModemManager sees the ports vanish and drops the modem.
		 * TODO: collect the EE record, then power-cycle and reboot MD. */
		vccci_ports_hide(md);
	}
}

/* ---- LK hand-off ------------------------------------------------------- */

static int vccci_parse_lk_param(struct vccci *md)
{
	unsigned long long base;
	unsigned int size, count, ver;

	if (!lk_info || sscanf(lk_info, "%llx,%x,%u,%u", &base, &size, &count, &ver) != 4)
		return dev_err_probe(md->dev, -EINVAL,
				     "missing vortex_ccci.lk_info=<base>,<size>,<tags>,<version>\n");
	if (!base || !size || size > VCCCI_LK_INFO_MAX || !count || ver < 2)
		return dev_err_probe(md->dev, -EINVAL, "implausible LK modem info\n");

	md->lk_info_base = base;
	md->lk_info_size = size;
	md->lk_tag_count = count;
	md->lk_tag_version = ver;
	return 0;
}

/* find_ccci_tag_inf(): returns the tag's size, or -ENOENT */
static int vccci_lk_tag(struct vccci *md, const void __iomem *lk,
			const char *name, void *out, size_t out_len)
{
	u32 off = 0, i;

	for (i = 0; i < md->lk_tag_count; i++) {
		struct vccci_lk_tag_v2 tag;

		if (off + sizeof(tag) > md->lk_info_size)
			break;
		memcpy_fromio(&tag, lk + off, sizeof(tag));
		tag.name[sizeof(tag.name) - 1] = 0;
		if (!strcmp(tag.name, name)) {
			if (tag.data_offset + tag.data_size > md->lk_info_size)
				return -EINVAL;
			memcpy_fromio(out, lk + tag.data_offset,
				      min_t(size_t, out_len, tag.data_size));
			return tag.data_size;
		}
		if (tag.next_tag_offset <= off)
			break;
		off = tag.next_tag_offset;
	}
	return -ENOENT;
}

static int vccci_read_lk_tags(struct vccci *md)
{
	struct vccci_md_mem_info imgs[4] = {};
	void __iomem *lk;
	int hdr_count = 0, ret;

	lk = ioremap(md->lk_info_base, md->lk_info_size);
	if (!lk)
		return -ENOMEM;

	ret = vccci_lk_tag(md, lk, "smem_layout", &md->smem_layout,
			   sizeof(md->smem_layout));
	if (ret != sizeof(md->smem_layout)) {
		dev_err(md->dev, "LK smem_layout tag missing (%d)\n", ret);
		ret = -ENODEV;
		goto out;
	}
	if (vccci_lk_tag(md, lk, "ccb_info", &md->ccb, sizeof(md->ccb)) < 0)
		dev_warn(md->dev, "LK ccb_info tag missing\n");
	if (vccci_lk_tag(md, lk, "md1_smem_cahce_offset", &md->md1_smem_cache_offset,
			 sizeof(md->md1_smem_cache_offset)) < 0) {
		/* stock logs show cached smem at modem address 0x4e000000 */
		md->md1_smem_cache_offset = VCCCI_MD_VIEW_SMEM_C - VCCCI_MD_VIEW_SMEM_NC;
	}
	if (vccci_lk_tag(md, lk, "hdr_count", &hdr_count, sizeof(hdr_count)) < 0 ||
	    hdr_count < 1 ||
	    vccci_lk_tag(md, lk, "hdr_tbl_inf", imgs, sizeof(imgs)) < 0) {
		dev_err(md->dev, "LK did not load a modem image\n");
		ret = -ENODEV;
		goto out;
	}
	md->md_img = imgs[0];	/* MD1 is entry 0 on this single-modem board */
	if (vccci_lk_tag(md, lk, "md1img", &md->md_img_size, sizeof(md->md_img_size)) !=
	    sizeof(md->md_img_size) || !md->md_img_size || md->md_img_size > imgs[0].size) {
		dev_err(md->dev, "LK md1img size tag missing or implausible\n");
		ret = -ENODEV;
		goto out;
	}
	{
		u32 gear = 0;

		/*
		 * The CCB data buffer is the start of the cached share memory, below the DHL raw region at +2 MB.
		 * Stock Android on this phone (LK ccb_gear_id 2) reports 0x178000 (captured runtime data); the 4.14
		 * vendor source does not show how the gear maps to a size, so other gears are refused, not guessed.
		 */
		vccci_lk_tag(md, lk, "ccb_gear_id", &gear, sizeof(gear));
		if (gear != 2) {
			dev_err(md->dev, "unknown CCB gear %u\n", gear);
			ret = -ENODEV;
			goto out;
		}
		md->ccb_data_size = 0x178000;
	}
	if (md->md_img.err_no) {
		dev_err(md->dev, "LK modem load error %d\n", md->md_img.err_no);
		ret = -EIO;
		goto out;
	}

	md->smem_nc_phys = md->smem_layout.base_addr + md->smem_layout.ap_md1_smem_offset;
	md->smem_nc_size = md->smem_layout.ap_md1_smem_size;
	dev_info(md->dev, "LK: image %pa+%#x, smem %pa+%#x, ccb %#llx+%#x\n",
		 &(phys_addr_t){ md->md_img.base_addr }, md->md_img.size,
		 &md->smem_nc_phys, md->smem_nc_size,
		 md->ccb.ccb_data_buffer_addr, md->ccb.ccb_data_buffer_size);
	ret = 0;
out:
	iounmap(lk);
	return ret;
}

/*
 * The share memory must be reserved no-map in the kernel DT; check that the
 * LK addresses match memory-region 0 (non-cached) and take the cached region
 * from memory-region 1.
 */
static int vccci_map_smem(struct vccci *md)
{
	struct device_node *np = md->dev->of_node;
	struct reserved_mem *nc, *c;
	struct device_node *rn;

	rn = of_parse_phandle(np, "memory-region", 0);
	nc = rn ? of_reserved_mem_lookup(rn) : NULL;
	of_node_put(rn);
	rn = of_parse_phandle(np, "memory-region", 1);
	c = rn ? of_reserved_mem_lookup(rn) : NULL;
	of_node_put(rn);
	if (!nc || !c)
		return dev_err_probe(md->dev, -ENODEV, "memory-region 0/1 missing\n");

	if (md->smem_nc_phys < nc->base ||
	    md->smem_nc_phys + md->smem_nc_size > nc->base + nc->size)
		return dev_err_probe(md->dev, -EINVAL,
				     "LK smem %pa is outside the reserved region %pa\n",
				     &md->smem_nc_phys, &nc->base);
	if (md->smem_nc_size < SMEM_LEN_NC_MIN)
		return dev_err_probe(md->dev, -EINVAL, "share memory too small\n");

	md->smem_c_phys = c->base;
	md->smem_c_size = c->size;

	md->smem_nc = devm_ioremap_wc(md->dev, md->smem_nc_phys, md->smem_nc_size);
	md->smem_c = devm_ioremap_wc(md->dev, md->smem_c_phys, md->smem_c_size);
	if (!md->smem_nc || !md->smem_c)
		return -ENOMEM;
	return 0;
}

/* ---- power ------------------------------------------------------------- */

static int vccci_poll_infra(struct vccci *md, u32 reg, u32 mask, bool set)
{
	u32 val;

	return regmap_read_poll_timeout(md->infracfg, reg, val,
					set ? (val & mask) == mask : !(val & mask),
					10, 100000);
}

/* spm_mtcmos_ctrl_md1(STA_POWER_ON) */
static int vccci_md1_mtcmos_on(struct vccci *md)
{
	u32 val;
	int ret;

	regmap_write(md->spm, SPM_POWERON_CONFIG_EN, (SPM_PROJECT_CODE << 16) | BIT(0));
	regmap_clear_bits(md->spm, SPM_MD1_PWR_CON, PWR_RST_B);
	regmap_set_bits(md->spm, SPM_MD1_PWR_CON, PWR_ON);
	regmap_set_bits(md->spm, SPM_MD1_PWR_CON, PWR_ON_2ND);
	ret = regmap_read_poll_timeout(md->spm, SPM_PWR_STATUS, val, val & MD1_PWR_STA,
				       10, 100000);
	if (!ret)
		ret = regmap_read_poll_timeout(md->spm, SPM_PWR_STATUS_2ND, val,
					       val & MD1_PWR_STA, 10, 100000);
	if (ret)
		return dev_err_probe(md->dev, ret, "MD1 MTCMOS did not power up\n");

	regmap_clear_bits(md->spm, SPM_MD1_PWR_CON, MD1_SRAM_PDN);
	regmap_set_bits(md->spm, SPM_MD_SRAM_ISO_CON, BIT(0));
	regmap_clear_bits(md->spm, SPM_MD1_PWR_CON, PWR_ISO);
	regmap_clear_bits(md->spm, SPM_MD1_PWR_CON, MD_PWR_CLK_DIS);
	regmap_set_bits(md->spm, SPM_MD1_PWR_CON, PWR_RST_B);
	regmap_clear_bits(md->spm, SPM_MD_EXTRA_PWR_CON, BIT(0));
	regmap_write(md->infracfg, 0x2ac, MD1_PROT_2ND_MASK);	/* PROTECTEN_1_CLR */
	regmap_write(md->infracfg, 0x2a4, MD1_PROT_MASK);	/* PROTECTEN_CLR */
	udelay(250);
	return 0;
}

static void vccci_md1_mtcmos_off(struct vccci *md)
{
	u32 val;

	regmap_write(md->infracfg, 0x2a0, MD1_PROT_MASK);	/* PROTECTEN_SET */
	regmap_read_poll_timeout(md->infracfg, INFRA_TOPAXI_PROTECTEN_STA1, val,
				 (val & MD1_PROT_MASK) == MD1_PROT_MASK, 10, 100000);
	regmap_write(md->infracfg, 0x2a8, MD1_PROT_2ND_MASK);	/* PROTECTEN_1_SET */
	regmap_read_poll_timeout(md->infracfg, INFRA_TOPAXI_PROTECTEN_STA1_1, val,
				 (val & MD1_PROT_2ND_MASK) == MD1_PROT_2ND_MASK, 10, 100000);
	regmap_set_bits(md->spm, SPM_MD_EXTRA_PWR_CON, BIT(0));
	regmap_set_bits(md->spm, SPM_MD1_PWR_CON, MD_PWR_CLK_DIS);
	regmap_set_bits(md->spm, SPM_MD1_PWR_CON, PWR_ISO);
	regmap_clear_bits(md->spm, SPM_MD_SRAM_ISO_CON, BIT(0));
	regmap_set_bits(md->spm, SPM_MD1_PWR_CON, MD1_SRAM_PDN);
	regmap_clear_bits(md->spm, SPM_MD1_PWR_CON, PWR_ON | PWR_ON_2ND);
	regmap_read_poll_timeout(md->spm, SPM_PWR_STATUS, val, !(val & MD1_PWR_STA),
				 10, 100000);
	regmap_clear_bits(md->spm, SPM_MD1_PWR_CON, PWR_RST_B);
}

/* md1_pll_init(): runs on the modem's own PLL block through the AP window */
static int vccci_md1_pll_init(struct vccci *md)
{
	void __iomem *pll = md->md_pll, *sw = md->md_clksw;
	u32 val;
	int ret, tries;

	ret = readl_poll_timeout(pll, val, val != 0, 1000, 1000000);
	if (ret)
		return dev_err_probe(md->dev, ret, "MD PLL block not readable\n");

	/* TODO: AP_PLL_CON0 |= BIT(1) (26 MHz square1 low-pass) via apmixed */
	writel(0x80118000, pll + 0x60);
	writel(0x800b8a00, pll + 0x58);
	writel(0x80114e00, pll + 0x50);
	writel(0x80114e00, pll + 0x48);
	writel(0x800b8a00, pll + 0x40);
	ret = readl_poll_timeout(pll + 0xc00, val, !(val & BIT(14)), 10, 100000);
	if (ret)
		return ret;
	writel(readl(pll + 0x108) & ~BIT(16), pll + 0x108);
	writel(0x10000, pll + 0x14);
	writel(0x10001, pll + 0x14);
	udelay(100);
	writel(0x10000, pll + 0x14);
	writel(0x0, pll + 0x14);
	writel(readl(pll + 0x108) | BIT(16), pll + 0x108);
	udelay(1);
	writel(readl(pll + 0x104) & ~BIT(26), pll + 0x104);
	udelay(1);
	for (tries = 0; tries < 50; tries++) {
		writel(0x100010, pll + 0x10);
		msleep(20);
		if (readl(pll + 0x10) == 0x100010)
			break;
	}
	if (tries == 50)
		return -ETIMEDOUT;
	ret = readl_poll_timeout(sw + 0x84, val, val & BIT(15), 20000, 2000000);
	if (ret)
		return ret;
	writel(readl(sw + 0x24) | 0x3, sw + 0x24);
	writel(readl(sw + 0x24) | 0x58103fc, sw + 0x24);
	writel(readl(sw + 0x28) | 0x10, sw + 0x28);
	writel(0x1, sw + 0x20);
	writel(0xffff, pll + 0x314);
	writel(0xffff, pll + 0x318);
	writel(0x62930000, pll + 0xf00);	/* "PLL initialised" marker */
	return 0;
}

/* md_cd_power_on() */
static int vccci_md_power_on(struct vccci *md)
{
	int ret;

	regmap_clear_bits(md->topckgen, TOPCKGEN_CLK_MODE, TOP_MD1_CLK_GATE);

	ret = regulator_set_voltage(md->vmodem, VMODEM_UV, VMODEM_UV);
	if (!ret)
		ret = regulator_enable(md->vmodem);
	if (ret)
		return dev_err_probe(md->dev, ret, "vmodem\n");

	ret = vccci_md1_mtcmos_on(md);
	if (ret)
		goto err_reg;
	ret = clk_bulk_prepare_enable(md->num_clks, md->clks);
	if (ret)
		goto err_mtcmos;

	/* md1_pre_access_md_reg() */
	regmap_clear_bits(md->infracfg, INFRA_AP2MD_DUMMY, INFRA_AP2MD_DUMMY_BIT);
	regmap_write(md->infracfg, INFRA_MD2PERI_PROT_SET, INFRA_MD2PERI_BIT);
	ret = vccci_poll_infra(md, INFRA_MD2PERI_PROT_RDY, INFRA_MD2PERI_BIT, true);
	if (ret)
		goto err_clk;

	/* TODO: dvfsrc_mdsrclkena_control(1); no mainline DVFSRC on MT6739 */
	regmap_update_bits(md->infracfg, INFRA_AO_MD_SRCCLKENA, 0xff, 0x21);

	ret = vccci_md1_pll_init(md);
	if (ret)
		goto err_clk;

	writel(WDT_MD_MODE_KEY, md->md_rgu + WDT_MD_MODE);	/* MD WDT off */
	return 0;

err_clk:
	clk_bulk_disable_unprepare(md->num_clks, md->clks);
err_mtcmos:
	vccci_md1_mtcmos_off(md);
err_reg:
	regulator_disable(md->vmodem);
	return ret;
}

/* md_cd_let_md_go() + md1_post_access_md_reg() */
static int vccci_md_let_go(struct vccci *md)
{
	int ret;

	writel(1, md->md_boot_slave_en);

	regmap_write(md->infracfg, INFRA_PERI2MD_PROT_SET, INFRA_PERI2MD_BIT);
	ret = vccci_poll_infra(md, INFRA_PERI2MD_PROT_RDY, INFRA_PERI2MD_BIT, true);
	if (ret)
		return ret;
	regmap_write(md->infracfg, INFRA_MD2PERI_PROT_CLR, INFRA_MD2PERI_BIT);
	ret = vccci_poll_infra(md, INFRA_MD2PERI_PROT_RDY, INFRA_MD2PERI_BIT, false);
	if (ret)
		return ret;
	regmap_set_bits(md->infracfg, INFRA_AP2MD_DUMMY, INFRA_AP2MD_DUMMY_BIT);
	return 0;
}

/* md_cd_power_off() */
static void vccci_md_power_off(struct vccci *md)
{
	clk_bulk_disable_unprepare(md->num_clks, md->clks);
	vccci_md1_mtcmos_off(md);
	regmap_update_bits(md->infracfg, INFRA_AO_MD_SRCCLKENA, 0xff, 0);
	regulator_disable(md->vmodem);
	regmap_set_bits(md->topckgen, TOPCKGEN_CLK_MODE, TOP_MD1_CLK_GATE);
}

/*
 * ccci_md_clear_smem(first_boot): the vendor driver zeroes every share memory region before the first start, so the
 * modem never parses what an earlier boot (LK, Android, an earlier start) left there. The rings and CCB headers are
 * written after this.
 */
static void vccci_clear_smem(struct vccci *md)
{
	memset_io(md->smem_nc, 0, md->smem_nc_size);
	memset_io(md->smem_c, 0, md->smem_c_size);
	wmb();
}

/* md_cd_smem_sub_region_init(): DBM guards, done with the runtime data */
static void vccci_init_dbm(struct vccci *md)
{
	void __iomem *p = md->smem_nc + SMEM_OFF_DBM;

	writel(SMEM_DBM_GUARD, p);
	writel(SMEM_DBM_GUARD, p + 4);
	memset_io(p + 8, 0, SMEM_LEN_DBM - 16);
	writel(SMEM_DBM_GUARD, p + SMEM_LEN_DBM - 8);
	writel(SMEM_DBM_GUARD, p + SMEM_LEN_DBM - 4);
}

/* ---- state machine ----------------------------------------------------- */

static void vccci_start_work(struct work_struct *work)
{
	struct vccci *md = container_of(work, struct vccci, start_work);
	unsigned long left;
	int ret;

	mutex_lock(&md->fsm_lock);
	if (md->state != VCCCI_GATED)
		goto out;
	if (md->boot_count) {
		/*
		 * TODO: a second boot needs the image re-staged from md1img
		 * (read-only), as the stock driver does when LK did not load it.
		 * Until that exists, a modem restart needs a phone reboot.
		 */
		dev_err(md->dev, "modem restart without reboot is not implemented\n");
		goto out;
	}

	reinit_completion(&md->hs1_done);
	reinit_completion(&md->hs2_done);
	md->md_query_valid = false;

	vccci_clear_smem(md);
	vccci_cldma_hw_reset(md);	/* ccci_md_hif_start(1) */
	ret = vccci_md_power_on(md);
	if (ret)
		goto out;
	vccci_ccif_reset_hw(md);
	ret = vccci_ccif_init_queues(md);
	if (ret)
		goto err_power;
	vccci_ccif_init_exp_rings(md);
	vccci_seed_ccb_headers(md);
	/* TODO: EMI MPU regions for the modem (ccci_set_mem_access_protection_*)
	 * through the ATF SiP call, so the modem can only reach its own memory. */

	enable_irq(md->irq_ccif0);
	if (md->irq_ccif1 > 0)
		enable_irq(md->irq_ccif1);
	enable_irq(md->irq_wdt);
	vccci_set_state(md, VCCCI_BOOT_HS1);
	md->boot_count++;
	ret = vccci_md_let_go(md);
	if (ret)
		goto err_irq;
	vccci_cldma_start(md);	/* ccci_md_hif_start(2) */
	enable_irq(md->irq_cldma);

	left = wait_for_completion_timeout(&md->hs1_done, 30 * HZ);
	if (!left || !md->md_query_valid) {
		dev_err(md->dev, "no handshake 1 from the modem (boot stats %08x %08x)\n",
			readl(md->md_boot_stats), readl(md->md_boot_stats + 4));
		if (left)	/* an answer without the feature query: what came, to tell a race from a refusal */
			dev_err(md->dev, "handshake 1 query patterns %08x %08x (want %08x)\n",
				le32_to_cpu(md->md_query.head_pattern), le32_to_cpu(md->md_query.tail_pattern),
				MD_FEATURE_QUERY_PATTERN);
		if (left)
			print_hex_dump(KERN_ERR, "vortex-ccci sram: ", DUMP_PREFIX_OFFSET, 32, 4, vccci_ccif_sram(md), 64, false);
		goto err_ee;
	}

	vccci_init_dbm(md);
	ret = vccci_send_runtime_data(md);
	if (ret) {
		dev_err(md->dev, "runtime data: %d\n", ret);
		goto err_ee;
	}
	vccci_set_state(md, VCCCI_BOOT_HS2);

	left = wait_for_completion_timeout(&md->hs2_done, hs2_timeout_s * HZ);
	if (!left) {
		dev_err(md->dev, "no handshake 2: is the filesystem service running?\n");
		goto err_ee;
	}
	if (md->state == VCCCI_EXCEPTION)
		goto out;

	vccci_set_state(md, VCCCI_READY);
	vccci_ports_expose(md);
	goto out;

err_ee:
	vccci_set_state(md, VCCCI_EXCEPTION);
	goto out;
err_irq:
	disable_irq(md->irq_wdt);
	disable_irq(md->irq_ccif0);
	if (md->irq_ccif1 > 0)
		disable_irq(md->irq_ccif1);
	vccci_set_state(md, VCCCI_GATED);
err_power:
	vccci_md_power_off(md);
out:
	mutex_unlock(&md->fsm_lock);
}

int vccci_md_start(struct vccci *md)
{
	if (md->state != VCCCI_GATED)
		return -EBUSY;
	queue_work(system_long_wq, &md->start_work);
	return 0;
}

void vccci_md_stop(struct vccci *md)
{
	unsigned int i;

	cancel_work_sync(&md->start_work);
	mutex_lock(&md->fsm_lock);
	if (md->state != VCCCI_GATED && md->state != VCCCI_STOPPED) {
		vccci_ports_hide(md);
		disable_irq(md->irq_wdt);
		disable_irq(md->irq_ccif0);
		if (md->irq_ccif1 > 0)
			disable_irq(md->irq_ccif1);
		disable_irq(md->irq_cldma);
		cancel_work_sync(&md->ee_work);
		vccci_cldma_stop(md);
		for (i = 0; i < VCCCI_QUEUE_NUM; i++)
			cancel_work_sync(&md->q[i].rx_work);
		/* TODO: polite stop first: AT+EPOF / MD power-off notice */
		vccci_md_power_off(md);
		vccci_set_state(md, VCCCI_STOPPED);
	}
	mutex_unlock(&md->fsm_lock);
}

static irqreturn_t vccci_wdt_isr(int irq, void *data)
{
	struct vccci *md = data;

	dev_err(md->dev, "modem watchdog fired\n");
	vccci_set_state(md, VCCCI_EXCEPTION);
	return IRQ_HANDLED;
}

/*
 * ap_ccif0 irq1: the vendor driver's md_cd_ccif_isr. It takes the upper channels (exception handshake, peer wakeup,
 * sequence error) and acks only those, leaving the data channels to irq0.
 */
/*
 * The modem's exception handshake, as md_cd_exception() and md_cd_ccif_delayed_work() answer it, so that the
 * modem sends its exception record (vccci_ctrl_rx keeps it). No recovery: diagnosis only.
 *  INIT: ack.
 *  CLEARQ_DONE: stop and reset the CLDMA, move every CCIF queue to the exception rings with fresh sequence
 *    numbers, then CLEARQ_ACK tells the modem to reset its side.
 *  ALLQ_RESET: start the CLDMA again; the record arrives on exception queue 0.
 * The steps sleep (cancel_work_sync), hence a work item; the modem may raise several bits in one interrupt,
 * so they are taken in handshake order.
 */
static void vccci_ee_work(struct work_struct *work)
{
	struct vccci *md = container_of(work, struct vccci, ee_work);
	unsigned int i;
	u32 ch;

	spin_lock_irq(&md->ee_lock);
	ch = md->ee_pending;
	md->ee_pending = 0;
	spin_unlock_irq(&md->ee_lock);

	if (ch & BIT(D2H_EXCEPTION_INIT))
		vccci_ccif_kick(md, H2D_EXCEPTION_ACK);
	if (ch & BIT(D2H_EXCEPTION_CLEARQ_DONE)) {
		vccci_cldma_stop(md);
		for (i = 0; i < VCCCI_QUEUE_NUM; i++)
			cancel_work_sync(&md->q[i].rx_work);
		vccci_ccif_switch_to_exp(md);
		vccci_ccif_kick(md, H2D_EXCEPTION_CLEARQ_ACK);
		dev_info(md->dev, "exception: on the exception rings, CLEARQ_ACK sent\n");
	}
	if (ch & BIT(D2H_EXCEPTION_ALLQ_RESET)) {
		vccci_cldma_start(md);
		/* the modem may have written its first message before the switch */
		for (i = 0; i < VCCCI_QUEUE_NUM; i++)
			queue_work(system_highpri_wq, &md->q[i].rx_work);
	}
}

static irqreturn_t vccci_ccif1_isr(int irq, void *data)
{
	struct vccci *md = data;
	u32 ch = readl(md->ap_ccif + APCCIF_RCHNUM);

	writel(ch & (0xffff << (RINGQ_EXP_BASE + 1)), md->ap_ccif + APCCIF_ACK);
	atomic_inc(&md->ccif1_irqs);
	md->ccif1_last_ch = ch;
	if (ch & (BIT(D2H_EXCEPTION_INIT) | BIT(D2H_EXCEPTION_INIT_DONE) |
		  BIT(D2H_EXCEPTION_CLEARQ_DONE) | BIT(D2H_EXCEPTION_ALLQ_RESET))) {
		dev_err(md->dev, "modem exception (irq1), channels 0x%x\n", ch);
		vccci_set_state(md, VCCCI_EXCEPTION);
		spin_lock(&md->ee_lock);
		md->ee_pending |= ch;
		spin_unlock(&md->ee_lock);
		queue_work(system_highpri_wq, &md->ee_work);
	} else if (ch & BIT(AP_MD_SEQ_ERROR)) {
		dev_err(md->dev, "modem reports a sequence error, channels 0x%x\n", ch);
	}
	return IRQ_HANDLED;
}

/* ---- debugfs: bring-up dump -------------------------------------------- */

static void vccci_dump_hex(struct seq_file *m, const char *name, void __iomem *p, size_t len)
{
	u32 w[8];
	size_t off;

	seq_printf(m, "%s:\n", name);
	for (off = 0; off < len; off += sizeof(w)) {
		memcpy_fromio(w, p + off, sizeof(w));
		seq_printf(m, "  %04zx: %08x %08x %08x %08x %08x %08x %08x %08x\n", off,
			   w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7]);
	}
}

static int vccci_dump_show(struct seq_file *m, void *unused)
{
	struct vccci *md = m->private;
	bool powered = md->state != VCCCI_GATED && md->state != VCCCI_STOPPED;
	unsigned int i;

	seq_printf(m, "state %s boot_count %u\n", state_names[md->state], md->boot_count);
	seq_printf(m, "ccif irq0 %d (last %08x) irq1 %d (last %08x)\n",
		   atomic_read(&md->ccif0_irqs), md->ccif0_last_ch,
		   atomic_read(&md->ccif1_irqs), md->ccif1_last_ch);
	vccci_cldma_dump(md, m, powered);
	if (powered) {
		seq_printf(m, "md boot stats %08x %08x\n",
			   readl(md->md_boot_stats), readl(md->md_boot_stats + 4));
		seq_printf(m, "AP ccif con %08x busy %08x start %08x tch %08x rch %08x\n",
			   readl(md->ap_ccif + APCCIF_CON), readl(md->ap_ccif + APCCIF_BUSY),
			   readl(md->ap_ccif + APCCIF_START), readl(md->ap_ccif + APCCIF_TCHNUM),
			   readl(md->ap_ccif + APCCIF_RCHNUM));
		seq_printf(m, "MD ccif con %08x busy %08x start %08x tch %08x rch %08x\n",
			   readl(md->md_ccif + APCCIF_CON), readl(md->md_ccif + APCCIF_BUSY),
			   readl(md->md_ccif + APCCIF_START), readl(md->md_ccif + APCCIF_TCHNUM),
			   readl(md->md_ccif + APCCIF_RCHNUM));
	}
	for (i = 0; i < VCCCI_QUEUE_NUM; i++) {
		struct vccci_queue *q = &md->q[i];

		if (!q->rb)
			continue;
		seq_printf(m, "Q%u rx r=%u w=%u len=%u  tx r=%u w=%u len=%u  guards %08x/%08x\n", i,
			   readl(&q->rb->rx.read), readl(&q->rb->rx.write), readl(&q->rb->rx.length),
			   readl(&q->rb->tx.read), readl(&q->rb->tx.write), readl(&q->rb->tx.length),
			   readl(q->base), readl(q->base + VCCCI_RINGBUF_CTL_LEN + q->rx_len + q->tx_len - 4));
	}
	vccci_dump_hex(m, "MDCCCI_DBG", md->smem_nc + SMEM_OFF_MDCCCI_DBG, 256);
	vccci_dump_hex(m, "MDSS_DBG", md->smem_nc + SMEM_OFF_MDSS_DBG, 512);
	vccci_dump_hex(m, "runtime data, MD half", md->smem_nc + SMEM_OFF_RUNTIME_DATA + SMEM_LEN_RUNTIME_AP, 256);
	vccci_dump_hex(m, "force assert", md->smem_nc + SMEM_OFF_FORCE_ASSERT, 64);
	vccci_dump_hex(m, "CCB control", md->smem_nc + SMEM_OFF_CCB_CTRL, 256);
	if (powered)
		vccci_dump_hex(m, "CCIF SRAM", vccci_ccif_sram(md), CCIF_SRAM_SIZE);
	for (i = 0; i < VCCCI_QUEUE_NUM; i++) {
		struct vccci_queue *e = &md->exp_q[i];
		char name[48];

		if (!e->base || !e->rx_len)
			continue;
		seq_printf(m, "EXP Q%u rx r=%u w=%u len=%u tx r=%u w=%u\n", i, readl(&e->rb->rx.read),
			   readl(&e->rb->rx.write), e->rx_len, readl(&e->rb->tx.read), readl(&e->rb->tx.write));
		snprintf(name, sizeof(name), "EXP Q%u rx data", i);
		vccci_dump_hex(m, name, e->rx_buf, min_t(u32, e->rx_len, 2048));
	}
	if (smp_load_acquire(&md->ee_record)) {
		seq_printf(m, "exception record, %u bytes:\n", md->ee_record_len);
		seq_hex_dump(m, "  ", DUMP_PREFIX_OFFSET, 32, 4, md->ee_record, md->ee_record_len, true);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(vccci_dump);

/* Raw images of the share memory, for reading the modem's records and logs on the computer. */
static ssize_t vccci_smem_read(struct file *f, char __user *buf, size_t count, loff_t *ppos,
			       void __iomem *base, size_t size)
{
	void *tmp;
	ssize_t ret;

	if (*ppos >= size)
		return 0;
	count = min_t(size_t, count, min_t(size_t, size - *ppos, PAGE_SIZE));
	tmp = kmalloc(count, GFP_KERNEL);
	if (!tmp)
		return -ENOMEM;
	memcpy_fromio(tmp, base + *ppos, count);
	ret = copy_to_user(buf, tmp, count) ? -EFAULT : count;
	kfree(tmp);
	if (ret > 0)
		*ppos += ret;
	return ret;
}

static ssize_t vccci_smem_nc_read(struct file *f, char __user *buf, size_t count, loff_t *ppos)
{
	struct vccci *md = f->private_data;

	return vccci_smem_read(f, buf, count, ppos, md->smem_nc, md->smem_nc_size);
}

static ssize_t vccci_smem_c_read(struct file *f, char __user *buf, size_t count, loff_t *ppos)
{
	struct vccci *md = f->private_data;

	return vccci_smem_read(f, buf, count, ppos, md->smem_c, md->smem_c_size);
}

static ssize_t vccci_lk_read(struct file *f, char __user *buf, size_t count, loff_t *ppos)
{
	struct vccci *md = f->private_data;
	void __iomem *lk = ioremap(md->lk_info_base, md->lk_info_size);
	ssize_t ret;

	if (!lk)
		return -ENOMEM;
	ret = vccci_smem_read(f, buf, count, ppos, lk, md->lk_info_size);
	iounmap(lk);
	return ret;
}

static const struct file_operations vccci_lk_fops = {
	.owner = THIS_MODULE, .open = simple_open, .read = vccci_lk_read, .llseek = default_llseek,
};

static const struct file_operations vccci_smem_nc_fops = {
	.owner = THIS_MODULE, .open = simple_open, .read = vccci_smem_nc_read, .llseek = default_llseek,
};
static const struct file_operations vccci_smem_c_fops = {
	.owner = THIS_MODULE, .open = simple_open, .read = vccci_smem_c_read, .llseek = default_llseek,
};

/* ---- sysfs ------------------------------------------------------------- */

static ssize_t state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct vccci *md = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", state_names[md->state]);
}
static DEVICE_ATTR_RO(state);

static ssize_t control_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct vccci *md = dev_get_drvdata(dev);
	int ret = 0;

	if (sysfs_streq(buf, "start"))
		ret = vccci_md_start(md);
	else if (sysfs_streq(buf, "stop"))
		vccci_md_stop(md);
	else
		ret = -EINVAL;
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(control);

static struct attribute *vccci_attrs[] = {
	&dev_attr_state.attr,
	&dev_attr_control.attr,
	NULL,
};
ATTRIBUTE_GROUPS(vccci);

/* ---- probe ------------------------------------------------------------- */

static void vccci_autostart_poll(struct work_struct *work);
static DECLARE_DELAYED_WORK(vccci_autostart_dwork, vccci_autostart_poll);
static struct vccci *vccci_autostart_md;

static void vccci_autostart_poll(struct work_struct *work)
{
	struct vccci *md = vccci_autostart_md;

	if (!md || !autostart || md->state != VCCCI_GATED)
		return;
	if (vccci_ports_critical_ready(md))
		vccci_md_start(md);
	else
		schedule_delayed_work(&vccci_autostart_dwork, HZ / 2);
}

static void __iomem *vccci_map_fixed(struct vccci *md, phys_addr_t pa, size_t len)
{
	return devm_ioremap(md->dev, pa, len);
}

static int vccci_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct vccci *md;
	int ret;

	md = devm_kzalloc(dev, sizeof(*md), GFP_KERNEL);
	if (!md)
		return -ENOMEM;
	md->dev = dev;
	platform_set_drvdata(pdev, md);
	mutex_init(&md->fsm_lock);
	init_completion(&md->hs1_done);
	init_completion(&md->hs2_done);
	INIT_WORK(&md->start_work, vccci_start_work);
	INIT_WORK(&md->state_work, vccci_state_work);
	INIT_WORK(&md->ee_work, vccci_ee_work);
	spin_lock_init(&md->ee_lock);
	md->state = VCCCI_GATED;

	ret = vccci_parse_lk_param(md);
	if (ret)
		return ret;
	ret = vccci_read_lk_tags(md);
	if (ret)
		return ret;
	ret = vccci_map_smem(md);
	if (ret)
		return ret;

	md->cldma_ao = devm_platform_ioremap_resource_byname(pdev, "cldma-ao");
	md->cldma_pdn = devm_platform_ioremap_resource_byname(pdev, "cldma-pdn");
	md->ap_ccif = devm_platform_ioremap_resource_byname(pdev, "ap-ccif");
	md->md_ccif = devm_platform_ioremap_resource_byname(pdev, "md-ccif");
	if (IS_ERR(md->cldma_ao) || IS_ERR(md->cldma_pdn) ||
	    IS_ERR(md->ap_ccif) || IS_ERR(md->md_ccif))
		return dev_err_probe(dev, -ENODEV, "register blocks missing\n");

	md->infracfg = syscon_regmap_lookup_by_phandle(np, "mediatek,infracfg");
	md->spm = syscon_regmap_lookup_by_phandle(np, "mediatek,spm");
	md->topckgen = syscon_regmap_lookup_by_phandle(np, "mediatek,topckgen");
	if (IS_ERR(md->infracfg) || IS_ERR(md->spm) || IS_ERR(md->topckgen))
		return dev_err_probe(dev, -EPROBE_DEFER, "syscon phandles\n");

	md->md_boot_slave_en = vccci_map_fixed(md, MD_BOOT_VECTOR_EN, 4);
	md->md_rgu = vccci_map_fixed(md, MD_RGU_BASE, 0x300);
	md->md_pll = vccci_map_fixed(md, MDTOP_PLLMIXED_BASE, 0x1000);
	md->md_clksw = vccci_map_fixed(md, MDTOP_CLKSW_BASE, 0x1000);
	md->md_boot_stats = vccci_map_fixed(md, MD1_CFG_BOOT_STATS, 8);
	if (!md->md_boot_slave_en || !md->md_rgu || !md->md_pll ||
	    !md->md_clksw || !md->md_boot_stats)
		return -ENOMEM;

	ret = devm_clk_bulk_get_all(dev, &md->clks);
	if (ret < 0)
		return dev_err_probe(dev, ret, "clocks\n");
	md->num_clks = ret;

	md->vmodem = devm_regulator_get(dev, "vmodem");
	if (IS_ERR(md->vmodem))
		return dev_err_probe(dev, PTR_ERR(md->vmodem), "vmodem supply\n");

	md->irq_cldma = platform_get_irq_byname(pdev, "cldma");
	md->irq_ccif0 = platform_get_irq_byname(pdev, "ccif0");
	md->irq_ccif1 = platform_get_irq_byname(pdev, "ccif1");
	md->irq_wdt = platform_get_irq_byname(pdev, "mdwdt");
	if (md->irq_ccif0 < 0 || md->irq_wdt < 0 || md->irq_cldma < 0)
		return dev_err_probe(dev, -ENODEV, "interrupts\n");

	ret = devm_request_irq(dev, md->irq_ccif0, vccci_ccif_isr, IRQF_NO_AUTOEN,
			       "vortex-ccci-ccif", md);
	if (ret)
		return ret;
	ret = devm_request_irq(dev, md->irq_wdt, vccci_wdt_isr, IRQF_NO_AUTOEN,
			       "vortex-ccci-mdwdt", md);
	if (ret)
		return ret;
	if (md->irq_ccif1 > 0) {
		ret = devm_request_irq(dev, md->irq_ccif1, vccci_ccif1_isr, IRQF_NO_AUTOEN,
				       "vortex-ccci-ccif1", md);
		if (ret)
			return ret;
	}
	ret = vccci_cldma_init(md);
	if (ret)
		return dev_err_probe(dev, ret, "cldma\n");
	device_init_wakeup(dev, true);

	ret = vccci_ports_init(md);
	if (ret)
		return ret;
	ret = vccci_net_init(md);
	if (ret) {
		vccci_ports_exit(md);
		return ret;
	}

	ret = vccci_coex_init(md);
	if (ret) {
		vccci_net_exit(md);
		vccci_ports_exit(md);
		return ret;
	}
	ret = vccci_ccb_init(md);
	if (ret) {
		vccci_coex_exit(md);
		vccci_net_exit(md);
		vccci_ports_exit(md);
		return ret;
	}

	md->debugfs = debugfs_create_dir(VCCCI_NAME, NULL);
	vccci_coex_debugfs(md);
	debugfs_create_file("dump", 0400, md->debugfs, md, &vccci_dump_fops);
	debugfs_create_file("smem-noncached", 0400, md->debugfs, md, &vccci_smem_nc_fops);
	debugfs_create_file("smem-cached", 0400, md->debugfs, md, &vccci_smem_c_fops);
	debugfs_create_file("lk-info", 0400, md->debugfs, md, &vccci_lk_fops);

	vccci_autostart_md = md;
	schedule_delayed_work(&vccci_autostart_dwork, HZ);
	dev_info(dev, "ready; waiting for the fs and rpc services\n");
	return 0;
}

static void vccci_remove(struct platform_device *pdev)
{
	struct vccci *md = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&vccci_autostart_dwork);
	vccci_autostart_md = NULL;
	debugfs_remove_recursive(md->debugfs);
	vccci_ccb_exit(md);
	vccci_coex_exit(md);
	vccci_md_stop(md);
	cancel_work_sync(&md->state_work);
	kfree(md->ee_record);
	vccci_net_exit(md);
	vccci_ports_exit(md);
}

static const struct of_device_id vccci_of_match[] = {
	{ .compatible = "vortex,mt6739-ccci" },
	{ }
};
MODULE_DEVICE_TABLE(of, vccci_of_match);

static struct platform_driver vccci_driver = {
	.probe = vccci_probe,
	.remove = vccci_remove,
	.driver = {
		.name = VCCCI_NAME,
		.of_match_table = vccci_of_match,
		.dev_groups = vccci_groups,
	},
};
module_platform_driver(vccci_driver);

MODULE_DESCRIPTION("Vortex V3 (MT6739) modem driver for the WWAN subsystem");
MODULE_LICENSE("GPL");
