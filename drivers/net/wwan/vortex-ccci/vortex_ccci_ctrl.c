// SPDX-License-Identifier: GPL-2.0-only
/*
 * vortex-ccci: boot handshake, runtime feature exchange and the control /
 * system channels.
 *
 * Boot sequence (eccci/fsm/ccci_fsm.c fsm_routine_start):
 *   1. AP powers MD1, initialises CCIF rings and CCB headers, releases the
 *      boot vector (md state "md1:1").
 *   2. MD raises D2H_SRAM with ccci_header{reserved = MD_INIT_CHK_ID} and
 *      struct vccci_md_query in CCIF SRAM = handshake 1.
 *   3. AP writes per-feature runtime data into smem, its answer
 *      (struct vccci_ap_query_v2_1) into CCIF SRAM, and raises H2D_SRAM.
 *   4. MD opens the filesystem queue (ccci_fs) and reads NVRAM files through
 *      the userspace filesystem service; this can take tens of seconds.
 *   5. MD sends MD_INIT_START_BOOT on CCCI_CONTROL_RX without the check id
 *      = handshake 2. The modem is ready ("md1:4").
 */
#include <linux/ktime.h>
#include <linux/random.h>
#include <linux/skbuff.h>
#include <linux/timekeeping.h>

#include "vortex_ccci.h"

/* CCIF SRAM layout (hif/ccci_hif_ccif.h struct ccif_sram_layout) */
#define SRAM_DL_HEADER	0
#define SRAM_MD_RT	(SRAM_DL_HEADER + sizeof(struct ccci_header))
#define SRAM_UP_HEADER	(SRAM_MD_RT + sizeof(struct vccci_md_query))
#define SRAM_AP_RT	(SRAM_UP_HEADER + sizeof(struct ccci_header))

/* ------------------------------------------------------------------------
 * CCB control headers. Table from eccci/mt6739/ccci_platform.c ccb_configs[].
 * ------------------------------------------------------------------------ */
#define DUMMY_PAGE	128
static const struct vccci_ccb_cfg ccb_cfgs[] = {
	{ 1024, 1024, 1024 * 32, 1024 * 32 },		/* DHL ctrl */
	{ 20 * 1024, DUMMY_PAGE, 20 * 1024 * 6, DUMMY_PAGE },	/* exception */
	{ 512, 1024, 512 * 72, 1024 * 32 },		/* PS */
	{ 512, DUMMY_PAGE, 512 * 64, DUMMY_PAGE },	/* HW logger 1 */
	{ 512, DUMMY_PAGE, 512 * 64, DUMMY_PAGE },	/* HW logger 2 */
	{ 512, DUMMY_PAGE, 512 * 256, DUMMY_PAGE },	/* HW logger 3 */
	{ DUMMY_PAGE, DUMMY_PAGE, DUMMY_PAGE, DUMMY_PAGE },
	{ DUMMY_PAGE, DUMMY_PAGE, DUMMY_PAGE, DUMMY_PAGE },
	{ DUMMY_PAGE, DUMMY_PAGE, DUMMY_PAGE, DUMMY_PAGE },
	{ DUMMY_PAGE, DUMMY_PAGE, DUMMY_PAGE, DUMMY_PAGE },
	{ DUMMY_PAGE, DUMMY_PAGE, DUMMY_PAGE, DUMMY_PAGE },
	{ DUMMY_PAGE, DUMMY_PAGE, DUMMY_PAGE, DUMMY_PAGE },
	{ DUMMY_PAGE, DUMMY_PAGE, DUMMY_PAGE, DUMMY_PAGE },
	{ DUMMY_PAGE, DUMMY_PAGE, DUMMY_PAGE, DUMMY_PAGE },
	{ DUMMY_PAGE, DUMMY_PAGE, DUMMY_PAGE, DUMMY_PAGE },
	{ DUMMY_PAGE, DUMMY_PAGE, DUMMY_PAGE, DUMMY_PAGE },
	{ DUMMY_PAGE, DUMMY_PAGE, DUMMY_PAGE, DUMMY_PAGE },
	{ DUMMY_PAGE, DUMMY_PAGE, DUMMY_PAGE * 5, DUMMY_PAGE },
	{ 512, 1024, 512 * 32, 1024 * 16 },		/* MD monitor */
	/*
	 * META: the stock 4.14 kernel on this phone (boot_a, ccb_configs) uses 63 KiB uplink pages, not the 65 KiB of
	 * the published source. The modem checks that the buffers fit the CCB data region it is given (0x178000,
	 * ccci_shm_bm.c:708 asserts with 0x178000 and 0x17c000 when the pages are 65 KiB).
	 */
	{ 65 * 1024, 63 * 1024, 65 * 1024 * 8, 63 * 1024 * 8 },
};

const struct vccci_ccb_cfg *vccci_ccb_cfgs(unsigned int *n)
{
	if (n)
		*n = ARRAY_SIZE(ccb_cfgs);
	return ccb_cfgs;
}

void vccci_seed_ccb_headers(struct vccci *md)
{
	struct vccci_ccb_header __iomem *h = md->smem_nc + SMEM_OFF_CCB_CTRL;
	unsigned int i;

	BUILD_BUG_ON(sizeof(struct vccci_ccb_header) != 64);
	BUILD_BUG_ON(ARRAY_SIZE(ccb_cfgs) * 64 > SMEM_LEN_CCB_CTRL);

	for (i = 0; i < ARRAY_SIZE(ccb_cfgs); i++, h++) {
		memset_io(h, 0, sizeof(*h));
		writel(CCB_START_GUARD, &h->dl_guard);
		writel(CCB_START_GUARD, &h->ul_guard);
		writel(ccb_cfgs[i].dl_page, &h->dl_page_size);
		writel(ccb_cfgs[i].dl_buf, &h->dl_buffer_size);
		writel(ccb_cfgs[i].ul_page, &h->ul_page_size);
		writel(ccb_cfgs[i].ul_buf, &h->ul_buffer_size);
		writel(CCB_END_GUARD, &h->dl_end_guard);
		writel(CCB_END_GUARD, &h->ul_end_guard);
	}
	wmb();
}

/* ------------------------------------------------------------------------
 * Runtime data
 * ------------------------------------------------------------------------ */
static u32 md_view_nc(struct vccci *md, u32 off)
{
	return VCCCI_MD_VIEW_SMEM_NC + off;
}

static u32 md_view_c(struct vccci *md, u32 off)
{
	return VCCCI_MD_VIEW_SMEM_NC + md->md1_smem_cache_offset + off;
}

struct rt_writer {
	u8 __iomem *p;
	u8 __iomem *end;
	u8 *ap_feature_set;
};

static int rt_put(struct rt_writer *w, u8 id, u8 support, const void *data,
		  u32 len)
{
	struct vccci_rt_feature hdr = {
		.feature_id = id,
		.support = support,
		.data_len = cpu_to_le32(len),
	};

	if (w->p + sizeof(hdr) + len > w->end)
		return -ENOSPC;
	memcpy_toio(w->p, &hdr, sizeof(hdr));
	if (len)
		memcpy_toio(w->p + sizeof(hdr), data, len);
	w->p += sizeof(hdr) + len;
	w->ap_feature_set[id] = support;
	return 0;
}

static int rt_put_smem(struct rt_writer *w, u8 id, u32 addr, u32 size)
{
	struct vccci_rt_smem s = { cpu_to_le32(addr), cpu_to_le32(size) };

	return rt_put(w, id, CCCI_FEATURE_MUST_SUPPORT, &s, sizeof(s));
}

static int rt_put_misc(struct rt_writer *w, u8 id, u32 a, u32 b)
{
	__le32 v[4] = { cpu_to_le32(a), cpu_to_le32(b), 0, 0 };

	return rt_put(w, id, CCCI_FEATURE_MUST_SUPPORT, v, sizeof(v));
}

/*
 * Build the AP runtime data. The values reproduce the stock Android dump in
 * out/modem/android-ap-runtime.txt (64 entries; only the random seed and the
 * clock differ between boots). A feature the modem did not ask for is still
 * written with support 0, as the stock driver does.
 */
static int vccci_build_runtime(struct vccci *md, u8 *ap_feature_set)
{
	struct rt_writer w = {
		.p = md->smem_nc + SMEM_OFF_RUNTIME_DATA,
		.end = md->smem_nc + SMEM_OFF_RUNTIME_DATA + SMEM_LEN_RUNTIME_AP,
		.ap_feature_set = ap_feature_set,
	};
	struct vccci_rt_boot_info boot = {
		.boot_channel = 0,
		/* normal boot, logger off, 15 s memdump wait; stock value */
		.booting_start_id = cpu_to_le32(0x000f0000),
	};
	struct timespec64 now;
	u32 ccism_used = 0x000b0140;	/* sum of ring regions incl. control */
	__le32 mtu = cpu_to_le32(3584 - 16);
	__le32 zero = 0;
	unsigned int id;
	int ret = 0;

	ktime_get_real_ts64(&now);
	memset_io(w.p, 0, SMEM_LEN_RUNTIME_AP);

	ret |= rt_put(&w, RTF_BOOT_INFO, CCCI_FEATURE_MUST_SUPPORT, &boot, sizeof(boot));
	ret |= rt_put_smem(&w, RTF_EXCEPTION_SHARE_MEMORY, md_view_nc(md, 0), 64 * 1024);
	ret |= rt_put_smem(&w, RTF_CCIF_SHARE_MEMORY, md_view_nc(md, SMEM_OFF_CCISM_MCU),
			   ccism_used);
	ret |= rt_put(&w, RTF_SMART_LOGGING_SHARE_MEMORY, CCCI_FEATURE_NOT_SUPPORT, NULL, 0);
	ret |= rt_put(&w, RTF_MD1MD3_SHARE_MEMORY, CCCI_FEATURE_NOT_SUPPORT, NULL, 0);
	ret |= rt_put_misc(&w, RTF_MISC_INFO_HIF_DMA_REMAP, 0, 0);
	ret |= rt_put_misc(&w, RTF_MISC_INFO_RTC_32K_LESS, 0, 0);
	ret |= rt_put_misc(&w, RTF_MISC_INFO_RANDOM_SEED_NUM, get_random_u32(), 0);
	ret |= rt_put_misc(&w, RTF_MISC_INFO_GPS_COCLOCK, 0, 0);
	/* the carrier profile (stock ccci_mdinit: persist.vendor.mtk_usp_md_sbp_code); 0x39 is the RAT bitmap stock sends */
	ret |= rt_put_misc(&w, RTF_MISC_INFO_SBP_ID, READ_ONCE(vccci_sbp), 0x39);
	ret |= rt_put_misc(&w, RTF_MISC_INFO_CCCI, 3, 0);
	/* TODO: confirm the CLIB_TIME encoding (seconds + timezone) against
	 * ccci_md_prepare_runtime_data(); stock words 6b08a47d 000d1d5a. */
	ret |= rt_put_misc(&w, RTF_MISC_INFO_CLIB_TIME, (u32)now.tv_sec, 0);
	ret |= rt_put_misc(&w, RTF_MISC_INFO_C2K, 0, 0);
	ret |= rt_put_smem(&w, RTF_MD_IMAGE_START_MEMORY, (u32)md->md_img.base_addr,
			   md->md_img_size);
	ret |= rt_put(&w, RTF_CCISM_SHARE_MEMORY, CCCI_FEATURE_NOT_SUPPORT, NULL, 0);
	{
		__le32 ccb[4] = {
			cpu_to_le32(md_view_nc(md, SMEM_OFF_CCB_CTRL)),
			cpu_to_le32(SMEM_LEN_CCB_CTRL),
			cpu_to_le32(md_view_c(md, 0)),
			cpu_to_le32(md->ccb_data_size),
		};

		ret |= rt_put(&w, RTF_CCB_SHARE_MEMORY, CCCI_FEATURE_MUST_SUPPORT,
			      ccb, sizeof(ccb));
	}
	ret |= rt_put_smem(&w, RTF_DHL_RAW_SHARE_MEMORY, md_view_c(md, VCCCI_DHL_RAW_OFF),
			   md->smem_c_size - VCCCI_DHL_RAW_OFF);
	ret |= rt_put_smem(&w, RTF_DT_NETD_SHARE_MEMORY, md_view_nc(md, SMEM_OFF_NETD), 0x1000);
	ret |= rt_put_smem(&w, RTF_DT_USB_SHARE_MEMORY, md_view_nc(md, SMEM_OFF_USB), 0x1000);
	ret |= rt_put_misc(&w, RTF_EE_AFTER_EPOF, 0, 0);
	ret |= rt_put(&w, RTF_AP_CCMNI_MTU, CCCI_FEATURE_MUST_SUPPORT, &mtu, sizeof(mtu));
	ret |= rt_put(&w, RTF_MISC_INFO_CUSTOMER_VAL, CCCI_FEATURE_NOT_SUPPORT, NULL, 0);
	ret |= rt_put(&w, RTF_CCCI_FAST_HEADER, CCCI_FEATURE_NOT_SUPPORT, NULL, 0);
	ret |= rt_put(&w, 23, CCCI_FEATURE_NOT_SUPPORT, NULL, 0);
	ret |= rt_put(&w, RTF_MISC_INFO_C2K_MEID, CCCI_FEATURE_NOT_SUPPORT, NULL, 0);
	ret |= rt_put_smem(&w, RTF_LWA_SHARE_MEMORY, md_view_nc(md, SMEM_LEN_NC_MIN), 0);
	ret |= rt_put_smem(&w, RTF_AUDIO_RAW_SHARE_MEMORY, md_view_nc(md, SMEM_OFF_AUDIO),
			   SMEM_LEN_AUDIO);
	ret |= rt_put(&w, RTF_MULTI_MD_MPU, CCCI_FEATURE_MUST_SUPPORT, NULL, 0);
	ret |= rt_put_smem(&w, RTF_CCISM_SHARE_MEMORY_EXP,
			   md_view_nc(md, SMEM_OFF_CCISM_MCU_EXP), SMEM_LEN_CCISM_MCU_EXP);
	ret |= rt_put(&w, RTF_MD_PHY_CAPTURE, CCCI_FEATURE_NOT_SUPPORT, NULL, 0);
	/* stock reports the cached base with the DHL raw size here */
	ret |= rt_put_smem(&w, RTF_MD_CONSYS_SHARE_MEMORY, md_view_c(md, 0),
			   md->smem_c_size - VCCCI_DHL_RAW_OFF);
	ret |= rt_put(&w, RTF_MD_USIP_SHARE_MEMORY, CCCI_FEATURE_NOT_SUPPORT, NULL, 0);
	ret |= rt_put(&w, RTF_MD_MTEE_SHARE_MEMORY_ENABLE, CCCI_FEATURE_MUST_SUPPORT,
		      &zero, sizeof(zero));
	ret |= rt_put(&w, RTF_MD_POS_SHARE_MEMORY, CCCI_FEATURE_NOT_SUPPORT, NULL, 0);
	ret |= rt_put(&w, RTF_UDC_RAW_SHARE_MEMORY, CCCI_FEATURE_NOT_SUPPORT, NULL, 0);
	for (id = RTF_UDC_RAW_SHARE_MEMORY + 1; id < FEATURE_COUNT; id++)
		ret |= rt_put(&w, id, CCCI_FEATURE_NOT_EXIST, NULL, 0);

	return ret ? -ENOSPC : 0;
}

int vccci_send_runtime_data(struct vccci *md)
{
	void __iomem *sram = vccci_ccif_sram(md);
	struct vccci_ap_query_v2_1 ap = {};
	struct ccci_header up = {};
	int ret;

	ret = vccci_build_runtime(md, ap.feature_set);
	if (ret)
		return ret;

	/*
	 * config_ap_runtime_data_v2_1(): the vendor driver sends the header with every feature_set byte zero except
	 * [1], which carries version 1 and support mask 0 as a flag ("noncached size covers AP-MD1 plus MD1-MD3").
	 * The per-feature support bytes live only in the runtime data region.
	 */
	memset(ap.feature_set, 0, sizeof(ap.feature_set));
	ap.feature_set[1] = 1 << 4;	/* version 1, support mask 0 */
	ap.head_pattern = cpu_to_le32(AP_FEATURE_QUERY_PATTERN);
	ap.tail_pattern = cpu_to_le32(AP_FEATURE_QUERY_PATTERN);
	ap.share_memory_support = cpu_to_le32(2);	/* MULTI_MD_MPU_SUPPORT */
	ap.ap_runtime_data_addr = cpu_to_le32(md_view_nc(md, SMEM_OFF_RUNTIME_DATA));
	ap.ap_runtime_data_size = cpu_to_le32(SMEM_LEN_RUNTIME_AP);
	ap.md_runtime_data_addr = cpu_to_le32(md_view_nc(md, SMEM_OFF_RUNTIME_DATA) +
					      SMEM_LEN_RUNTIME_AP);
	ap.md_runtime_data_size = cpu_to_le32(SMEM_LEN_RUNTIME_MD);
	ap.noncached_mpu_start_addr = cpu_to_le32(VCCCI_MD_VIEW_SMEM_NC);
	ap.noncached_mpu_total_size = cpu_to_le32(md->smem_nc_size);
	ap.cached_mpu_start_addr = cpu_to_le32(md_view_c(md, 0));
	ap.cached_mpu_total_size = cpu_to_le32(md->smem_c_size);

	up.data[1] = cpu_to_le32(sizeof(up) + sizeof(ap));
	up.channel = cpu_to_le16(CCCI_CONTROL_TX);
	up.reserved = cpu_to_le32(MD_INIT_CHK_ID);

	/*
	 * The CCIF SRAM takes 32-bit accesses only (the vendor writes it with ccif_write32). memcpy_toio() ends an
	 * odd-sized copy with byte writes, and a byte write there lands as a whole word with the other three bytes
	 * zero: the tail pattern at 0x198 read back as 43000000, and the modem raised an exception 24 ms later.
	 */
	static_assert(sizeof(up) % 4 == 0 && sizeof(ap) % 4 == 0);
	static_assert(SRAM_UP_HEADER % 4 == 0 && SRAM_AP_RT % 4 == 0);
	__iowrite32_copy(sram + SRAM_UP_HEADER, &up, sizeof(up) / 4);
	__iowrite32_copy(sram + SRAM_AP_RT, &ap, sizeof(ap) / 4);
	wmb();
	return vccci_ccif_kick(md, H2D_SRAM);
}

/* ------------------------------------------------------------------------
 * Control channel RX: HS1 comes from CCIF SRAM (see vccci_ccif_isr), HS2 and
 * exception notices come as ordinary packets on CCCI_CONTROL_RX.
 * ------------------------------------------------------------------------ */
/* ------------------------------------------------------------------------
 * Exception record (MD_EX_REC_OK payload): the exception overview of modem generation 6293, as
 * fsm/mdee_dumper_v3.h lays it out and mdee_info_prepare_v3() reads it.
 * ------------------------------------------------------------------------ */
#define EE_CORES	8
#define EE_CLASS_ASSERT	0
#define EE_CLASS_FATAL	1
#define EE_CLASS_CUSTOM	2

struct vccci_ee_assert {
	char filepath[256];
	__le32 line, para[3], lr;
} __packed;

struct vccci_ee_fatal {
	__le32 code[3];
	char offender[8];
	u8 cadefa, has_filename, error_section, pad[5];
	__le32 status, sp, pc, lr, address, cause;
	char filename[];	/* up to the end of the union */
} __packed;

struct vccci_ee_overview {
	__le32 verno;		/* 0xABxxyyyy */
	__le32 core_num;
	struct {
		char name[11];
		u8 is_offender;
	} __packed core[EE_CORES];
	__le16 ex_type;
	u8 type_format, content_class, elm_status, sys_info1, sys_info2, pad;
	union {
		struct vccci_ee_assert assert;
		struct vccci_ee_fatal fatal;
	} __packed info;
} __packed;

static const char *vccci_ee_type(u16 t, unsigned int core, u8 cls)
{
	static const char *const cpu[] = {
		"INTERRUPT", "TLB_MOD", "TLB_MISS_LOAD", "TLB_MISS_STORE", "ADDRESS_ERROR_LOAD",
		"ADDRESS_ERROR_STORE", "INSTR_BUS_ERROR", "DATA_BUS_ERROR", "SYSTEM_CALL", "BREAKPOINT",
		"RESERVED_INSTRUCTION", "COPROCESSORS_UNUSABLE", "INTEGER_OVERFLOW", "TRAP", "MSA_FLOATING_POINT",
		"FLOATING_POINT", "COPROCESSOR_2_IS_1", "COR_EXTEND_UNUSABLE", "COPROCESSOR_2", "TLB_READ_INHIBIT",
		"TLB_EXECUTE_INHIBIT", "MSA_UNUSABLE", "MDMX", "WATCH", "MCHECK", "THREAD", "DSP_UNUSABLE",
		"RESERVED_27", "RESERVED_28", "MPU_NOT_ALLOW", "CACHE_ERROR_DBG_MODE", "RESERVED_31", "NMI",
		"CACHE_ERROR", "TLB_REFILL_LOAD", "TLB_REFILL_STORE",
	};
	static const char *const sys[] = { "STACKACCESS", "task", "buf" };
	static const char *const asrt[] = { "ASSERT", "ASSERT", "ASSERT", "fatal error (ASSERT_CUSTOM_ADDR)",
					     "fatal error (ASSERT_CUSTOM_MODID)" };
	static const char *const cc[] = { "CC_INVALID", "fatal error (CC_CS)", "fatal error (CC_MD32)",
					   "fatal error (CC_C2K)", "fatal error (CC_VOLTE)", "fatal error (CC_USIP)",
					   "fatal error (CC_SCQ)" };

	/* md_ee_set_exp_type(): only the MCU core's record carries a detailed type */
	if (core)
		return cls == EE_CLASS_ASSERT ? "ASSERT" : cls == EE_CLASS_FATAL ? "fatal error" : "invalid type";
	if (t < ARRAY_SIZE(cpu))
		return cpu[t];
	if (t >= 0x30 && t < 0x30 + ARRAY_SIZE(sys))
		return sys[t - 0x30];
	if (t >= 0x50 && t < 0x50 + ARRAY_SIZE(asrt))
		return asrt[t - 0x50];
	if (t >= 0x60 && t < 0x60 + ARRAY_SIZE(cc))
		return cc[t - 0x60];
	if (t == 0x70)
		return "fatal error (rmpu violation)";
	return "invalid type";
}

/*
 * Render the record as mdee_output_debug_info_to_buf() would, one fact per line, into @buf. Every string is
 * bounded by its field: the record comes from the modem. Returns the length, or -EINVAL when the record is not an
 * exception overview this decoder knows.
 */
int vccci_ee_format(const void *rec, size_t len, char *buf, size_t size)
{
	static const char *const sections[] = {
		"", "BRP_LTE_ROCODE", "BRP_FDD_ROCODE", "FEC_TX_C2K_ROCODE", "FEC_TX_WCDMA_ROCODE",
		"FEC_TX_LTE_ROCODE", "FEC_RX_C2K_ROCODE", "FEC_RX_WCDMA_ROCODE", "SCQ16_LTE_ROCODE",
		"SCQ16_FDD_ROCODE", "SCQ16_TDD_ROCODE", "SCQ16_C2K_ROCODE", "RAKE_FDD_ROCODE", "RAKE_C2K_ROCODE",
	};
	const struct vccci_ee_overview *o = rec;
	unsigned int core, n = 0, cores;
	const char *elm;

	if (len < sizeof(*o) || (le32_to_cpu(o->verno) & 0xffff0000) != 0xab000000 ||
	    le32_to_cpu(o->core_num) > EE_CORES)
		return -EINVAL;
	cores = le32_to_cpu(o->core_num);
	for (core = 0; core < cores && !o->core[core].is_offender; core++)
		;
	if (core == cores)
		n += scnprintf(buf + n, size - n, "offender: none marked\n");
	else if (core)
		n += scnprintf(buf + n, size - n, "offender: %.*s\n", (int)strnlen(o->core[core].name, 11),
			       o->core[core].name);
	else	/* mdee_set_core_name() */
		n += scnprintf(buf + n, size - n, "offender: %.*s_core%u,vpe%u,tc%u(VPE%u)\n",
			       (int)strnlen(o->core[0].name, 11), o->core[0].name, o->sys_info1 >> 1,
			       o->sys_info1 & 1, o->sys_info2, o->sys_info1);
	n += scnprintf(buf + n, size - n, "type: %s (0x%x)\n",
		       vccci_ee_type(le16_to_cpu(o->ex_type), core == cores ? 0 : core, o->content_class),
		       le16_to_cpu(o->ex_type));

	if (o->content_class == EE_CLASS_ASSERT) {
		const struct vccci_ee_assert *a = &o->info.assert;

		n += scnprintf(buf + n, size - n, "file: %.*s\nline: %u\n",
			       (int)strnlen(a->filepath, sizeof(a->filepath)), a->filepath, le32_to_cpu(a->line));
		n += scnprintf(buf + n, size - n, "p1: 0x%08x\np2: 0x%08x\np3: 0x%08x\nlr: 0x%08x\n",
			       le32_to_cpu(a->para[0]), le32_to_cpu(a->para[1]), le32_to_cpu(a->para[2]),
			       le32_to_cpu(a->lr));
	} else if (o->content_class == EE_CLASS_FATAL || o->content_class == EE_CLASS_CUSTOM) {
		const struct vccci_ee_fatal *f = &o->info.fatal;
		size_t fmax = sizeof(o->info) - offsetof(struct vccci_ee_fatal, filename);

		n += scnprintf(buf + n, size - n, "err_code1: 0x%08x\nerr_code2: 0x%08x\nerr_code3: 0x%08x\n",
			       le32_to_cpu(f->code[0]), le32_to_cpu(f->code[1]), le32_to_cpu(f->code[2]));
		n += scnprintf(buf + n, size - n, "pc: 0x%08x\nlr: 0x%08x\nsp: 0x%08x\naddress: 0x%08x\n"
			       "cause: 0x%08x\nstatus: 0x%08x\n", le32_to_cpu(f->pc), le32_to_cpu(f->lr),
			       le32_to_cpu(f->sp), le32_to_cpu(f->address), le32_to_cpu(f->cause),
			       le32_to_cpu(f->status));
		if (f->offender[0] && (u8)f->offender[0] != 0xcc)
			n += scnprintf(buf + n, size - n, "offending unit: %.*s\n",
				       (int)strnlen(f->offender, sizeof(f->offender)), f->offender);
		if (f->has_filename == 1)
			n += scnprintf(buf + n, size - n, "%s: %.*s\n",
				       o->content_class == EE_CLASS_CUSTOM ? "original offending file" :
				       "offending file", (int)strnlen(f->filename, fmax), f->filename);
		if (f->error_section && f->error_section < ARRAY_SIZE(sections))
			n += scnprintf(buf + n, size - n, "section: %s\n", sections[f->error_section]);
		if (f->cadefa == 1)
			n += scnprintf(buf + n, size - n, "CaDeFa supported\n");
	} else {
		n += scnprintf(buf + n, size - n, "content class %u: not decoded\n", o->content_class);
	}

	switch (o->elm_status) {
	case 0xff: elm = "no ELM info"; break;
	case 0xae: elm = "ELM rlat: FAIL"; break;
	case 0xbe: elm = "ELM wlat: FAIL"; break;
	case 0xde: elm = "ELM r/wlat: PASS"; break;
	default: elm = NULL;
	}
	if (elm)
		n += scnprintf(buf + n, size - n, "%s\n", elm);
	return n;
}

/* Log the decoded record, one kernel log line per fact, and the whole record in hex at debug level. */
static void vccci_ee_log(struct vccci *md, const u8 *rec, u32 len)
{
	char *buf = kmalloc(1024, GFP_KERNEL), *line, *p;

	if (!buf)
		return;
	if (vccci_ee_format(rec, len, buf, 1024) < 0) {
		dev_err(md->dev, "modem exception record: unknown format, %u bytes (hex at debug level)\n", len);
	} else {
		for (p = buf; (line = strsep(&p, "\n")) && *line;)
			dev_err(md->dev, "modem exception %s\n", line);
	}
	kfree(buf);
	print_hex_dump_debug("vortex-ccci ee: ", DUMP_PREFIX_OFFSET, 32, 4, rec, len, false);
}

/* ccci_port_send_msg_to_md(): a header-only message on the control channel */
static void vccci_ctrl_send_msg(struct vccci *md, u32 msg, u32 reserved)
{
	struct ccci_header h = {
		.data = { cpu_to_le32(CCCI_MAGIC_NUM), cpu_to_le32(msg) },
		.channel = cpu_to_le16(CCCI_CONTROL_TX),
		.reserved = cpu_to_le32(reserved),
	};
	int ret = vccci_ccif_send(md, Q_CTRL, &h, NULL, 0);

	if (ret)
		dev_err(md->dev, "control message 0x%x not sent: %d\n", msg, ret);
}

void vccci_ctrl_rx(struct vccci *md, struct sk_buff *skb)
{
	struct ccci_header *h = (struct ccci_header *)skb->data;
	u32 msg = le32_to_cpu(h->data[1]);
	u32 chk = le32_to_cpu(h->reserved);

	switch (msg) {
	case MD_INIT_START_BOOT:
		if (chk == MD_INIT_CHK_ID) {
			if (skb->len < sizeof(*h) + sizeof(md->md_query))
				dev_err(md->dev, "handshake 1 in a packet of %u bytes, without the feature query\n", skb->len);
			if (skb->len >= sizeof(*h) + sizeof(md->md_query)) {
				memcpy(&md->md_query, skb->data + sizeof(*h),
				       sizeof(md->md_query));
				md->md_query_valid =
					le32_to_cpu(md->md_query.head_pattern) ==
					MD_FEATURE_QUERY_PATTERN;
			}
			complete(&md->hs1_done);
		} else {
			complete(&md->hs2_done);
		}
		break;
	/* ccci_fsm_ee.c fsm_ee_message_handler: answer MD_EX, keep the record MD_EX_REC_OK carries */
	case MD_EX:
		dev_err(md->dev, "modem exception message MD_EX (check id %08x)\n", chk);
		vccci_set_state(md, VCCCI_EXCEPTION);
		if (chk == MD_EX_CHK_ID)
			vccci_ctrl_send_msg(md, MD_EX, MD_EX_CHK_ID);
		break;
	case MD_EX_REC_OK:
		dev_err(md->dev, "modem exception record, %u bytes (check id %08x)\n",
			skb->len - (u32)sizeof(*h), chk);
		vccci_set_state(md, VCCCI_EXCEPTION);
		if (chk == MD_EX_REC_OK_CHK_ID && !md->ee_record && skb->len > sizeof(*h)) {
			void *rec = kmemdup(skb->data + sizeof(*h), skb->len - sizeof(*h), GFP_KERNEL);

			/* the debugfs dump reads the pair without a lock: length first */
			md->ee_record_len = skb->len - sizeof(*h);
			smp_store_release(&md->ee_record, rec);
		}
		if (chk == MD_EX_REC_OK_CHK_ID)
			vccci_ee_log(md, skb->data + sizeof(*h), skb->len - sizeof(*h));
		break;
	case MD_EX_PASS:
		dev_err(md->dev, "modem exception message MD_EX_PASS\n");
		vccci_set_state(md, VCCCI_EXCEPTION);
		break;
	case CCCI_DRV_VER_ERROR:
		dev_err(md->dev, "modem rejected the AP driver version\n");
		vccci_set_state(md, VCCCI_EXCEPTION);
		break;
	default:
		dev_dbg(md->dev, "control message 0x%x\n", msg);
	}
	dev_consume_skb_any(skb);
}

/*
 * System channel: modem requests for battery level, SIM type and the CCISM
 * handshake. The stock driver answers some of these from kernel callbacks.
 */
void vccci_sys_rx(struct vccci *md, struct sk_buff *skb)
{
	struct ccci_header *h = (struct ccci_header *)skb->data;
	u32 msg = le32_to_cpu(h->data[1]);

	switch (msg) {
	case MD_GET_BATTERY_INFO:
		/* TODO: answer with the battery voltage from mt6357-battery
		 * (power_supply_get_by_name("battery")), as ccci_get_bat_info does. */
		break;
	case MD_SIM_TYPE:
		dev_info(md->dev, "SIM type 0x%x\n", le32_to_cpu(h->reserved));
		break;
	default:
		dev_dbg(md->dev, "system message 0x%x\n", msg);
	}
	dev_consume_skb_any(skb);
}
