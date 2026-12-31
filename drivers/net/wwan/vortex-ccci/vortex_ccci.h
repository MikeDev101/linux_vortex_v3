/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * vortex-ccci: MT6739 (Vortex V3) AP <-> MD1 modem driver for the Linux WWAN
 * subsystem.
 *
 * Draft skeleton. Protocol facts in this header come from MediaTek's GPL
 * vendor 4.14 ECCCI driver (drivers/misc/mediatek/eccci, mt6739 platform,
 * MD_GENERATION 6293) and from captures of the stock handset; each block
 * says which file it mirrors so it can be re-checked.
 */
#ifndef VORTEX_CCCI_H
#define VORTEX_CCCI_H

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/netdevice.h>
#include <linux/regmap.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/wwan.h>

#define VCCCI_NAME "vortex-ccci"

/* ------------------------------------------------------------------------
 * Boot information that MediaTek LK leaves for the kernel.
 * Mirrors ccci_util/ccci_util_lib_fo.c (lk_info_parsing_v2, find_ccci_tag_inf).
 *
 * LK writes /chosen/ccci,modem_info_v2 into the FDT that it passes in x0. The
 * Vortex kernel boots its own embedded DTB, so the early setup code must copy
 * that property out (see README, "LK hand-off") and pass it as the module
 * parameter vortex_ccci.lk_info=<base>,<size>,<tag_count>,<version>.
 * Stock values captured from the live DTB: 0x9fff0000,0xac0,20,3.
 * ------------------------------------------------------------------------ */
#define VCCCI_LK_INFO_MAX	0x10000
#define VCCCI_TAG_NAME_V1	16
#define VCCCI_TAG_NAME_V2	64

struct vccci_lk_tag_v1 {
	char name[VCCCI_TAG_NAME_V1];
	u32 data_offset;
	u32 data_size;
	u32 next_tag_offset;
} __packed;

struct vccci_lk_tag_v2 {
	char name[VCCCI_TAG_NAME_V2];
	u32 data_offset;
	u32 data_size;
	u32 next_tag_offset;
} __packed;

/*
 * The LK tags below are plain C structs in LK and in the vendor kernel (ccci_util_lib_fo.c), not packed:
 * the u64 member gives them 8-byte alignment and tail padding. LK reports their padded sizes (smem_layout
 * is 40 bytes on the phone) and the vendor parser rejects any other size.
 */
/* "smem_layout" tag */
struct vccci_smem_layout {
	u64 base_addr;
	u32 ap_md1_smem_offset;
	u32 ap_md1_smem_size;
	u32 ap_md3_smem_offset;
	u32 ap_md3_smem_size;
	u32 md1_md3_smem_offset;
	u32 md1_md3_smem_size;
	u32 total_smem_size;
};
static_assert(sizeof(struct vccci_smem_layout) == 40);

/* "ccb_info" tag: cacheable CCB data buffer */
struct vccci_ccb_layout {
	u64 ccb_data_buffer_addr;
	u32 ccb_data_buffer_size;
};
static_assert(sizeof(struct vccci_ccb_layout) == 16);

/* "hdr_tbl_inf" tag entries: where LK put each modem image */
struct vccci_md_mem_info {
	u64 base_addr;
	u32 size;
	s8 md_id;
	s8 err_no;
	s8 md_type;
	s8 ver;
	u32 reserved[2];
};
static_assert(sizeof(struct vccci_md_mem_info) == 24);

/* ------------------------------------------------------------------------
 * Modem-view addresses of the shared memory. The modem sees the AP<->MD1
 * non-cached share memory at bank4 0x40000000 and the cached part at
 * 0x40000000 + md1_smem_cahce_offset (default 0x0e000000, giving the
 * 0x4e000000 seen in stock logs: "set_md_mpu_cached_start_addr 0x4e000000").
 * ------------------------------------------------------------------------ */
#define VCCCI_MD_VIEW_SMEM_NC	0x40000000u
#define VCCCI_MD_VIEW_SMEM_C	0x4e000000u

/* Sub-regions of the non-cached share memory, md1_6293_noncacheable_fat[]
 * in eccci/ccci_modem.c. Offsets are from the start of AP<->MD1 smem. */
#define SMEM_OFF_MDCCCI_DBG	(0)
#define SMEM_OFF_MDSS_DBG	(2 * 1024)
#define SMEM_OFF_RUNTIME_DATA	(58 * 1024)
#define SMEM_LEN_RUNTIME_DATA	(4 * 1024)
#define SMEM_OFF_FORCE_ASSERT	(62 * 1024)
/* DBM: 160 bytes between two pairs of 0x44444444 guards, just below CCISM_SCP (mt6739/ccci_config.h, DBM_S) */
#define SMEM_LEN_DBM		(160 + 2 * 8)
#define SMEM_OFF_DBM		(64 * 1024 - SMEM_LEN_DBM)
#define SMEM_DBM_GUARD		0x44444444
#define SMEM_OFF_CCISM_SCP	(64 * 1024)
#define SMEM_OFF_CCB_CTRL	(96 * 1024)
/* cached share memory: the CCB data from 0, the DHL raw buffer from 2 MiB to the end (RTF_DHL_RAW_SHARE_MEMORY) */
#define VCCCI_DHL_RAW_OFF	(2 * 1024 * 1024)
#define SMEM_LEN_CCB_CTRL	(4 * 1024)
#define SMEM_OFF_NETD		(100 * 1024)
#define SMEM_OFF_USB		(104 * 1024)
#define SMEM_OFF_AUDIO		(108 * 1024)
#define SMEM_LEN_AUDIO		(52 * 1024)
#define SMEM_OFF_CCISM_MCU	(160 * 1024)
#define SMEM_LEN_CCISM_MCU	((720 + 1) * 1024)
#define SMEM_OFF_CCISM_MCU_EXP	(881 * 1024)
#define SMEM_LEN_CCISM_MCU_EXP	((120 + 1) * 1024)
#define SMEM_LEN_NC_MIN		(1024 * 1024)

/* AP and MD runtime data halves inside SMEM_OFF_RUNTIME_DATA
 * (CCCI_SMEM_SIZE_RUNTIME_AP / _MD in mt6739/ccci_config.h). */
#define SMEM_LEN_RUNTIME_AP	0x800
#define SMEM_LEN_RUNTIME_MD	0x800

/* ------------------------------------------------------------------------
 * CCIF mailbox (ap_ccif0 @ 0x10209000, md_ccif0 @ 0x1020a000).
 * mt6739/ccif_hif_platform.h, MD_GENERATION 6293 branch.
 * Note: md2md_md1_ccif0 @ 0x10211000 is the MD-to-MD mailbox, not this one.
 * ------------------------------------------------------------------------ */
#define APCCIF_CON	0x00
#define APCCIF_BUSY	0x04
#define APCCIF_START	0x08
#define APCCIF_TCHNUM	0x0c
#define APCCIF_RCHNUM	0x10
#define APCCIF_ACK	0x14
#define APCCIF_CHDATA	0x100
#define CCIF_SRAM_SIZE	512

#define CCIF_CH_NUM		24
#define RINGQ_BASE		0
#define RINGQ_SRAM		15
#define RINGQ_EXP_BASE		15

/* AP -> MD channels */
#define H2D_EXCEPTION_ACK		(RINGQ_EXP_BASE + 1)
#define H2D_EXCEPTION_CLEARQ_ACK	(RINGQ_EXP_BASE + 2)
#define H2D_FORCE_MD_ASSERT		(RINGQ_EXP_BASE + 3)
#define H2D_MPU_FORCE_ASSERT		(RINGQ_EXP_BASE + 4)
#define H2D_SRAM			RINGQ_SRAM
/* MD -> AP channels */
#define D2H_EXCEPTION_INIT		(RINGQ_EXP_BASE + 1)
#define D2H_EXCEPTION_INIT_DONE		(RINGQ_EXP_BASE + 2)
#define D2H_EXCEPTION_CLEARQ_DONE	(RINGQ_EXP_BASE + 3)
#define D2H_EXCEPTION_ALLQ_RESET	(RINGQ_EXP_BASE + 4)
#define AP_MD_PEER_WAKEUP		(RINGQ_EXP_BASE + 5)
#define AP_MD_SEQ_ERROR			(RINGQ_EXP_BASE + 6)
#define D2H_SRAM			RINGQ_SRAM
#define CCIF_RX_RESERVED_MASK \
	(BIT(RINGQ_EXP_BASE + 0) | BIT(RINGQ_EXP_BASE + 5))
#define AP_MD_CCB_WAKEUP		7

/* ------------------------------------------------------------------------
 * CCIF ring queues in the CCISM_MCU share memory region.
 * hif/ccci_hif_ccif.c (MD_GENERATION 6293: 8 queues) and hif/ccci_ringbuf.c.
 * ------------------------------------------------------------------------ */
#define VCCCI_QUEUE_NUM	8

#define CCCI_RBF_HEADER	0xEE0000EE
#define CCCI_RBF_FOOTER	0xFF0000FF
#define CCIF_PKG_HEADER	0xAABBAABB
#define CCIF_PKG_FOOTER	0xCCDDEEFF
#define CCIF_PKG_HDR_LEN	8
#define CCIF_PKG_FTR_LEN	8

/* Queue use on Gen93 (eccci/port/port_cfg.c, MD_GENERATION > 6292) */
#define Q_CTRL		0	/* control/system/status, AP ccmni fallback */
#define Q_DEFAULT	1	/* RPC, IPC, ttyC2/3, meta */
#define Q_MDLOG		2
#define Q_C2K_PPP	3
#define Q_FSD		4
#define Q_AT		5
#define Q_IMS		6
#define Q_EXP_CTRL	6

/* Shared header kept at the start of each queue's region. */
struct vccci_ringbuf_ctl {
	u32 read;
	u32 write;
	u32 length;
} __packed;

struct vccci_ringbuf {
	struct vccci_ringbuf_ctl rx;	/* MD -> AP */
	struct vccci_ringbuf_ctl tx;	/* AP -> MD */
	/* followed by rx.length bytes of RX data, then tx.length of TX data */
} __packed;

/* 8 bytes of CCCI_RBF_HEADER before, 8 bytes of CCCI_RBF_FOOTER after. */
#define VCCCI_RINGBUF_CTL_LEN	(8 + sizeof(struct vccci_ringbuf) + 8)

/* ------------------------------------------------------------------------
 * CCCI packet header (include/mt-plat/mtk_ccci_common.h, struct ccci_header)
 * ------------------------------------------------------------------------ */
struct ccci_header {
	__le32 data[2];		/* data[0] = 0 or CCCI_MAGIC_NUM; data[1] = length or msg */
	__le16 channel;
	__le16 seq_assert;	/* bits 0..14 seq_num, bit 15 assert_bit */
	__le32 reserved;
} __packed;

#define CCCI_MAGIC_NUM		0xFFFFFFFFu
#define CCCI_HDR_SEQ_MASK	GENMASK(14, 0)
#define CCCI_HDR_ASSERT		BIT(15)

/* Logical channels (eccci/inc/ccci_core.h, enum CCCI_CH) */
enum vccci_channel {
	CCCI_CONTROL_RX = 0,
	CCCI_CONTROL_TX = 1,
	CCCI_SYSTEM_RX = 2,
	CCCI_SYSTEM_TX = 3,
	CCCI_PCM_RX = 4,
	CCCI_PCM_TX = 5,
	CCCI_UART1_RX = 6,
	CCCI_UART1_TX = 8,
	CCCI_UART2_RX = 10,	/* ttyC0: AT */
	CCCI_UART2_TX = 12,
	CCCI_FS_RX = 14,	/* modem filesystem service (ccci_fsd) */
	CCCI_FS_TX = 15,
	CCCI_CCMNI1_RX = 20,
	CCCI_CCMNI1_TX = 22,
	CCCI_CCMNI2_RX = 24,
	CCCI_CCMNI2_TX = 26,
	CCCI_CCMNI3_RX = 28,
	CCCI_CCMNI3_TX = 30,
	CCCI_RPC_RX = 32,	/* modem RPC (ccci_rpcd and in-kernel ops) */
	CCCI_RPC_TX = 33,
	CCCI_IPC_RX = 34,
	CCCI_IPC_TX = 36,
	CCCI_IPC_UART_RX = 38,	/* ttyC2 */
	CCCI_IPC_UART_TX = 40,
	CCCI_MD_LOG_RX = 42,	/* ttyC1 */
	CCCI_MD_LOG_TX = 43,
	CCCI_MDL_MONITOR_DL = 94,	/* the logger's monitor channel (ccci_mdl_monitor) */
	CCCI_MDL_MONITOR_UL = 95,
	CCCI_IMSV_UL = 52,
	CCCI_IMSV_DL = 53,
	CCCI_IMSC_UL = 54,
	CCCI_IMSC_DL = 55,
	CCCI_IMSA_UL = 56,
	CCCI_IMSA_DL = 57,
	CCCI_IMSDC_UL = 58,
	CCCI_IMSDC_DL = 59,
	CCCI_ICUSB_RX = 60,	/* ttyC3 */
	CCCI_ICUSB_TX = 61,
	CCCI_STATUS_RX = 67,
	CCCI_STATUS_TX = 68,
	/* from the stock 4.14 kernel's port table (MT6739, 2024-11-30 build): ccci_imsem, ccci_imsm, ccci_woa */
	CCCI_IMSEM_UL = 101,
	CCCI_IMSEM_DL = 102,
	CCCI_IMSM_RX = 169,
	CCCI_IMSM_TX = 170,
	CCCI_WOA_RX = 171,
	CCCI_WOA_TX = 172,
	CCCI_CH_MAX = 256,
};

/* Control channel messages, data[1] (mtk_ccci_common.h) */
#define MD_INIT_START_BOOT	0x0	/* + reserved MD_INIT_CHK_ID = HS1, else HS2 */
#define MD_EX			0x4
#define CCCI_DRV_VER_ERROR	0x5
#define MD_EX_REC_OK		0x6
#define MD_EX_PASS		0x8
#define MD_INIT_CHK_ID		0x5555FFFFu
#define MD_EX_CHK_ID		0x45584350u
#define MD_EX_REC_OK_CHK_ID	0x45524543u

/* System channel messages (subset) */
#define MD_GET_BATTERY_INFO	0x105
#define MD_SIM_TYPE		0x107
#define MD_LOW_BATTERY_LEVEL	0x10A
#define CCISM_SHM_INIT		0x119
#define CCISM_SHM_INIT_ACK	0x11A
#define CCISM_SHM_INIT_DONE	0x11B

/* ------------------------------------------------------------------------
 * Runtime feature exchange (eccci/inc/ccci_modem.h, modem_sys1.c).
 * HS1 carries struct vccci_md_query; the AP answers by writing
 * struct vccci_ap_query_v2_1 + header into CCIF SRAM and kicking H2D_SRAM,
 * and the per-feature data into SMEM_OFF_RUNTIME_DATA.
 * ------------------------------------------------------------------------ */
#define FEATURE_COUNT			64
#define MD_FEATURE_QUERY_PATTERN	0x49434343u
#define AP_FEATURE_QUERY_PATTERN	0x43434349u
#define CCCI_MD_RUNTIME_RESERVED_SIZE	152

/* support_mask values */
#define CCCI_FEATURE_NOT_EXIST		0
#define CCCI_FEATURE_NOT_SUPPORT	1
#define CCCI_FEATURE_MUST_SUPPORT	2
#define CCCI_FEATURE_OPTIONAL_SUPPORT	3
#define CCCI_FEATURE_SUPPORT_BACKWARD_COMPAT 4

/* one byte: support_mask in bits 0..3, version in bits 4..7 */
#define FEAT_MASK(b)	((b) & 0x0f)
#define FEAT_VER(b)	(((b) >> 4) & 0x0f)
#define FEAT(mask, ver)	((u8)(((ver) << 4) | ((mask) & 0x0f)))

struct vccci_md_query {
	__le32 head_pattern;
	u8 feature_set[FEATURE_COUNT];
	__le32 tail_pattern;
	u8 reserved[CCCI_MD_RUNTIME_RESERVED_SIZE];
} __packed;

struct vccci_ap_query_v2_1 {
	__le32 head_pattern;
	u8 feature_set[FEATURE_COUNT];
	__le32 share_memory_support;	/* MULTI_MD_MPU_SUPPORT = 2 */
	__le32 ap_runtime_data_addr;	/* modem view */
	__le32 ap_runtime_data_size;
	__le32 md_runtime_data_addr;
	__le32 md_runtime_data_size;
	__le32 noncached_mpu_start_addr;
	__le32 noncached_mpu_total_size;
	__le32 cached_mpu_start_addr;
	__le32 cached_mpu_total_size;
	__le32 reserve_addr[12];
	__le32 tail_pattern;
} __packed;

/* one entry in the AP runtime data region */
struct vccci_rt_feature {
	u8 feature_id;
	u8 support;
	u8 reserved[2];
	__le32 data_len;
	u8 data[];
} __packed;

/* MD_CCCI_RUNTIME_FEATURE_ID */
enum vccci_rt_feature_id {
	RTF_BOOT_INFO = 0,
	RTF_EXCEPTION_SHARE_MEMORY = 1,
	RTF_CCIF_SHARE_MEMORY = 2,
	RTF_SMART_LOGGING_SHARE_MEMORY = 3,
	RTF_MD1MD3_SHARE_MEMORY = 4,
	RTF_MISC_INFO_HIF_DMA_REMAP = 5,
	RTF_MISC_INFO_RTC_32K_LESS = 6,
	RTF_MISC_INFO_RANDOM_SEED_NUM = 7,
	RTF_MISC_INFO_GPS_COCLOCK = 8,
	RTF_MISC_INFO_SBP_ID = 9,
	RTF_MISC_INFO_CCCI = 10,
	RTF_MISC_INFO_CLIB_TIME = 11,
	RTF_MISC_INFO_C2K = 12,
	RTF_MD_IMAGE_START_MEMORY = 13,
	RTF_CCISM_SHARE_MEMORY = 14,
	RTF_CCB_SHARE_MEMORY = 15,
	RTF_DHL_RAW_SHARE_MEMORY = 16,
	RTF_DT_NETD_SHARE_MEMORY = 17,
	RTF_DT_USB_SHARE_MEMORY = 18,
	RTF_EE_AFTER_EPOF = 19,
	RTF_AP_CCMNI_MTU = 20,
	RTF_MISC_INFO_CUSTOMER_VAL = 21,
	RTF_CCCI_FAST_HEADER = 22,
	RTF_MISC_INFO_C2K_MEID = 24,
	RTF_LWA_SHARE_MEMORY = 25,
	RTF_AUDIO_RAW_SHARE_MEMORY = 26,
	RTF_MULTI_MD_MPU = 27,
	RTF_CCISM_SHARE_MEMORY_EXP = 28,
	RTF_MD_PHY_CAPTURE = 29,
	RTF_MD_CONSYS_SHARE_MEMORY = 30,
	RTF_MD_USIP_SHARE_MEMORY = 31,
	RTF_MD_MTEE_SHARE_MEMORY_ENABLE = 32,
	RTF_MD_POS_SHARE_MEMORY = 33,
	RTF_UDC_RAW_SHARE_MEMORY = 34,
};

/* BOOT_INFO payload. Stock Android: booting_start_id 0x000f0000 (normal
 * boot, md logger off, 15 s memdump wait); see README "Boot data". */
struct vccci_rt_boot_info {
	__le32 boot_channel;
	__le32 booting_start_id;
	__le32 boot_attributes;
	__le32 boot_ready_id;
} __packed;

struct vccci_rt_smem {
	__le32 addr;	/* modem view */
	__le32 size;
} __packed;

/* ------------------------------------------------------------------------
 * CCB control headers (SMEM_OFF_CCB_CTRL). The V3 modem asserts in
 * ccci_shm_bm.c unless the guards and the page/buffer sizes are set and the
 * indices are zero before it boots (a cold boot leaves noise there). Same
 * values as scripts/volte-bench/phone/ccb-probe-clear.c, which started the
 * modem on the vendor kernel.
 * ------------------------------------------------------------------------ */
#define CCB_START_GUARD	0xAABBCCDDu
#define CCB_END_GUARD	0xEEFF0011u

struct vccci_ccb_header {
	__le32 dl_guard, dl_alloc, dl_free, dl_read, dl_write;
	__le32 dl_page_size, dl_buffer_size, dl_end_guard;
	__le32 ul_guard, ul_alloc, ul_free, ul_read, ul_write;
	__le32 ul_page_size, ul_buffer_size, ul_end_guard;
} __packed;

struct vccci_ccb_cfg {
	u32 dl_page, ul_page, dl_buf, ul_buf;
};

/* ------------------------------------------------------------------------
 * Driver state
 * ------------------------------------------------------------------------ */
enum vccci_md_state {
	VCCCI_GATED = 0,	/* /sys/kernel/ccci/boot "md1:0" */
	VCCCI_BOOT_HS1,		/* md1:1 waiting for handshake 1 */
	VCCCI_BOOT_HS2,		/* md1:2/3 runtime data sent, waiting for HS2 */
	VCCCI_READY,		/* md1:4 */
	VCCCI_EXCEPTION,	/* md1:5 */
	VCCCI_STOPPED,
};

struct vccci;

struct vccci_queue {
	struct vccci *md;
	unsigned int index;
	void __iomem *base;		/* start of this queue's region */
	struct vccci_ringbuf __iomem *rb;
	u8 __iomem *rx_buf;
	u8 __iomem *tx_buf;
	u32 rx_len, tx_len;
	spinlock_t tx_lock;
	struct work_struct rx_work;
	u16 tx_seq;
	u16 rx_seq;
	bool rx_seq_valid;
};

enum vccci_port_kind {
	VPORT_CTRL,	/* consumed by the driver */
	VPORT_WWAN,	/* exported through the WWAN core */
	VPORT_CHAR,	/* raw misc device with CCCI header passthrough */
};

struct vccci_port {
	struct vccci *md;
	const char *name;
	enum vccci_port_kind kind;
	enum wwan_port_type wwan_type;
	u16 tx_ch, rx_ch;
	u8 txq, rxq;
	bool user_header;	/* userspace sees/provides struct ccci_header */
	bool critical;		/* modem boot needs an opener (fsd, rpcd) */
	bool log_port;		/* modem log port (md_log only) */
	bool hold;		/* keeps what arrives before the first open (VCCCI_CHAR_HELD at most) */
	u32 smem_off, smem_len;	/* shared memory it maps (mmap); 0: none */

	struct wwan_port *wwan;
	struct miscdevice misc;
	struct sk_buff_head rxq_skbs;
	wait_queue_head_t rx_wq;
	atomic_t opened;
};

#define VCCCI_CLDMA_TXQ	4
#define VCCCI_TX_GPDS	256	/* per queue, as the stock driver's network queues */
#define VCCCI_MAX_LINKS	8	/* ccmni0..7 */
#define VCCCI_NET_MTU	1500

struct cldma_rgpd;
struct cldma_tgpd;
struct seq_file;

/* A packet the engine still reads */
struct vccci_tx_slot {
	struct sk_buff *skb;
	dma_addr_t dma;
};

/* CLDMA engine state, vortex_ccci_cldma.c */
struct vccci_cldma {
	/* TX rings, start/resume, the interrupt masks and "started" */
	spinlock_t lock;
	struct cldma_rgpd *rgpd;
	dma_addr_t rgpd_dma;
	void *rx_buf;
	dma_addr_t rx_buf_dma;
	unsigned int rx_next;
	struct cldma_tgpd *tgpd[VCCCI_CLDMA_TXQ];
	dma_addr_t tgpd_dma[VCCCI_CLDMA_TXQ];
	struct vccci_tx_slot *tx_slot[VCCCI_CLDMA_TXQ];
	unsigned int tx_prod[VCCCI_CLDMA_TXQ];	/* free running; ring slot = value % VCCCI_TX_GPDS */
	unsigned int tx_cons[VCCCI_CLDMA_TXQ];
	struct work_struct rx_work;
	struct work_struct tx_work;
	bool started;
	bool tx_started;	/* the first packet starts the TX queues */
	/* diagnostics */
	atomic_t irqs;
	u32 rx_pkts, rx_errors, last_tisar, last_risar, last_l3risar, last_len;
	u32 tx_pkts, tx_errors, last_l3tisar[2];
	u64 rx_bytes, tx_bytes;
	u8 last_head[32];
};

struct vccci {
	struct device *dev;

	/* register blocks */
	void __iomem *ap_ccif;
	void __iomem *md_ccif;
	void __iomem *cldma_ao;
	void __iomem *cldma_pdn;
	struct regmap *infracfg;	/* infracfg_ao syscon */
	struct regmap *spm;		/* SPM (sleep) syscon, MD1 MTCMOS */
	struct regmap *topckgen;
	struct regmap *apmixed;
	void __iomem *md_boot_slave_en;
	void __iomem *md_rgu;
	void __iomem *md_pll;
	void __iomem *md_clksw;
	void __iomem *md_boot_stats;

	int irq_ccif0, irq_ccif1, irq_cldma, irq_wdt;
	struct clk_bulk_data *clks;
	int num_clks;
	struct regulator *vmodem;

	/* LK hand-off */
	phys_addr_t lk_info_base;
	u32 lk_info_size, lk_tag_count, lk_tag_version;
	struct vccci_smem_layout smem_layout;
	struct vccci_ccb_layout ccb;
	struct vccci_md_mem_info md_img;
	u32 md_img_size;	/* LK "md1img": bytes of image actually loaded */
	u32 ccb_data_size;	/* CCB data part reported to the modem */
	u32 md1_smem_cache_offset;

	/* share memory */
	phys_addr_t smem_nc_phys;
	u32 smem_nc_size;
	void __iomem *smem_nc;
	phys_addr_t smem_c_phys;
	u32 smem_c_size;
	void __iomem *smem_c;

	struct vccci_queue q[VCCCI_QUEUE_NUM];

	/* state machine */
	struct mutex fsm_lock;
	enum vccci_md_state state;
	struct work_struct start_work;
	struct work_struct state_work;
	struct completion hs1_done;
	struct completion hs2_done;
	struct vccci_md_query md_query;	/* copy of HS1 payload */
	bool md_query_valid;
	u32 boot_count;
	/* bring-up diagnostics (debugfs) */
	atomic_t ccif0_irqs, ccif1_irqs;
	u32 ccif0_last_ch, ccif1_last_ch;
	struct dentry *debugfs;
	/* exception handshake (vortex_ccci_main.c vccci_ee_work) */
	struct vccci_queue exp_q[VCCCI_QUEUE_NUM];	/* geometry of the CCISM_MCU_EXP rings */
	struct work_struct ee_work;
	spinlock_t ee_lock;
	u32 ee_pending;		/* CCIF irq1 channels not handled yet */
	u8 *ee_record;		/* payload of MD_EX_REC_OK: the modem's exception overview */
	u32 ee_record_len;

	/* ports */
	struct vccci_port *ports;
	unsigned int num_ports;
	struct vccci_port *ch_to_port[CCCI_CH_MAX];

	/* data path */
	struct vccci_cldma cldma;
	struct net_device __rcu *links[VCCCI_MAX_LINKS];
	bool wwan_ops_registered;

	struct vccci_ccb *ccb_log;	/* CCB log devices (vortex_ccci_ccb.c), md_log only */
};

/* vortex_ccci_main.c */
int vccci_md_start(struct vccci *md);
void vccci_md_stop(struct vccci *md);
void vccci_set_state(struct vccci *md, enum vccci_md_state st);

/* vortex_ccci_ccif.c */
int vccci_ccif_init_queues(struct vccci *md);
void vccci_ccif_reset_hw(struct vccci *md);
void vccci_ccif_init_exp_rings(struct vccci *md);
void vccci_ccif_switch_to_exp(struct vccci *md);
int vccci_ccif_kick(struct vccci *md, unsigned int channel);
int vccci_ccif_send(struct vccci *md, unsigned int qno, struct ccci_header *h,
		    const void *data, size_t len);
int vccci_ccif_write_room(struct vccci *md, unsigned int qno, size_t len);
irqreturn_t vccci_ccif_isr(int irq, void *data);
void __iomem *vccci_ccif_sram(struct vccci *md);
/* development: the modem log channels (vortex_ccci_port.c) */
extern bool md_log;

long vccci_postfix_ioctl(unsigned int cmd, unsigned long arg);
/* vortex_ccci_ctrl.c: the CCB buffer table (stock ccb_configs) */
const struct vccci_ccb_cfg *vccci_ccb_cfgs(unsigned int *n);
/* vortex_ccci_ccb.c */
struct vccci_ccb;
int vccci_ccb_init(struct vccci *md);
void vccci_ccb_exit(struct vccci *md);
void vccci_ccb_wakeup(struct vccci *md);
void vccci_ccb_state_changed(struct vccci *md);

/* vortex_ccci_cldma.c */
int vccci_cldma_init(struct vccci *md);
void vccci_cldma_hw_reset(struct vccci *md);
void vccci_cldma_start(struct vccci *md);
void vccci_cldma_stop(struct vccci *md);
int vccci_cldma_tx(struct vccci *md, unsigned int q, u8 netif, struct sk_buff *skb);
void vccci_cldma_dump(struct vccci *md, struct seq_file *m, bool powered);

/* vortex_ccci_ctrl.c */
void vccci_ctrl_rx(struct vccci *md, struct sk_buff *skb);
void vccci_sys_rx(struct vccci *md, struct sk_buff *skb);
int vccci_ee_format(const void *rec, size_t len, char *buf, size_t size);
int vccci_send_runtime_data(struct vccci *md);
void vccci_seed_ccb_headers(struct vccci *md);

/* vortex_ccci_port.c */
int vccci_ports_init(struct vccci *md);
void vccci_ports_exit(struct vccci *md);
int vccci_ports_expose(struct vccci *md);
void vccci_ports_hide(struct vccci *md);
void vccci_port_dispatch(struct vccci *md, unsigned int qno, struct sk_buff *skb);
bool vccci_ports_critical_ready(struct vccci *md);

/* vortex_ccci_net.c */
int vccci_net_init(struct vccci *md);
void vccci_net_exit(struct vccci *md);
void vccci_net_rx(struct vccci *md, const void *data, unsigned int len);
void vccci_net_wake(struct vccci *md);
void vccci_net_state(struct vccci *md);

/* Process-context IPC coexistence bridge; packets consumed on every RX path. */
int vccci_coex_init(struct vccci *md);
void vccci_coex_debugfs(struct vccci *md);
void vccci_coex_exit(struct vccci *md);
void vccci_coex_rx(struct vccci *md, struct sk_buff *skb);

extern unsigned int vccci_sbp;

#endif /* VORTEX_CCCI_H */
