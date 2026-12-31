// SPDX-License-Identifier: GPL-2.0-only
/*
 * vortex-ccci: the modem's CCB log buffers, for development (module option md_log).
 *
 * Stock Android logs the modem through CCB, buffers in the share memory, not through ttyC1: emdlogger1 and
 * libccci_util open /dev/ccci_ccb_ctrl and /dev/ccci_ccb_dhl (eccci port/port_smem.c), map the CCB control headers
 * and the DHL data buffers, tell the modem with CCIF channel AP_MD_CCB_WAKEUP and wait for its CCB interrupt
 * (CCIF channel 7) in CCCI_IOC_SMEM_RX_POLL. These two devices give the same interface, so the stock logger can run:
 *
 *   /dev/vortex-ccci-ccbctrl  CCB_CTRL_BASE/LEN, CCB_CTRL_INFO, GET_CCB_CONFIG(_LENGTH); mmap: the control headers
 *   /dev/vortex-ccci-ccbdhl   SMEM_BASE/LEN, CCB_CTRL_OFFSET, SMEM_TX_NOTIFY, SMEM_RX_POLL, SMEM_SET/GET_STATE;
 *                             mmap: the DHL user's part of the CCB data region
 *   /dev/vortex-ccci-rawdhl   SMEM_BASE/LEN; mmap: the DHL raw buffer (stock ccci_raw_dhl)
 *
 * The 32-bit stock programs call these ioctls too: every argument is a u32 or a struct of them (compat_ptr_ioctl).
 */
#include <linux/compat.h>
#include <linux/fs.h>
#include <linux/hrtimer.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#include "vortex_ccci.h"

#define CCCI_IOC_MAGIC 'C'
#define CCCI_IOC_GET_MD_STATE		_IOR(CCCI_IOC_MAGIC, 1, unsigned int)
#define CCCI_IOC_SMEM_BASE		_IOR(CCCI_IOC_MAGIC, 48, unsigned int)
#define CCCI_IOC_SMEM_LEN		_IOR(CCCI_IOC_MAGIC, 49, unsigned int)
#define CCCI_IOC_SMEM_TX_NOTIFY		_IOW(CCCI_IOC_MAGIC, 50, unsigned int)
#define CCCI_IOC_SMEM_RX_POLL		_IOR(CCCI_IOC_MAGIC, 51, unsigned int)
#define CCCI_IOC_SMEM_SET_STATE		_IOW(CCCI_IOC_MAGIC, 52, unsigned int)
#define CCCI_IOC_SMEM_GET_STATE		_IOR(CCCI_IOC_MAGIC, 53, unsigned int)
#define CCCI_IOC_CCB_CTRL_BASE		_IOR(CCCI_IOC_MAGIC, 61, unsigned int)
#define CCCI_IOC_CCB_CTRL_LEN		_IOR(CCCI_IOC_MAGIC, 62, unsigned int)
#define CCCI_IOC_GET_CCB_CONFIG_LENGTH	_IOR(CCCI_IOC_MAGIC, 63, unsigned int)
#define CCCI_IOC_GET_CCB_CONFIG		_IOWR(CCCI_IOC_MAGIC, 64, struct vccci_ccb_config_user)
#define CCCI_IOC_CCB_CTRL_OFFSET	_IOR(CCCI_IOC_MAGIC, 65, unsigned int)
#define CCCI_IOC_CCB_CTRL_INFO		_IOWR(CCCI_IOC_MAGIC, 71, struct vccci_ccb_ctrl_info)

/* eccci inc/ccci_core.h, the same layout for 32- and 64-bit callers */
struct vccci_ccb_config_user {
	u32 user_id;
	u8 core_id;
	u32 dl_page_size, ul_page_size, dl_buff_size, ul_buff_size;
};

struct vccci_ccb_ctrl_info {
	u32 user_id, ctrl_offset, ctrl_addr, ctrl_length;
};

/* the CCB users, in the order of ccb_cfgs (vortex_ccci_ctrl.c): DHL, MD monitor, META */
#define CCB_USERS	3
#define CCB_DHL		0
static const u8 ccb_first[CCB_USERS + 1] = { 0, 18, 19, 20 };
#define P_CORE		0
#define CCB_USER_INVALID	0	/* port_smem.h */
#define CCB_USER_OK	1

struct vccci_ccb {
	struct vccci *md;
	struct miscdevice ctrl, dhl, raw;
	u32 dhl_off, dhl_len;		/* the DHL part of the CCB data region */
	spinlock_t lock;
	u32 wakeup;			/* poll bits not consumed yet */
	u32 state;			/* CCCI_IOC_SMEM_SET/GET_STATE: the logger's own value */
	wait_queue_head_t wq;
	struct hrtimer notify;		/* at most one tx notify per millisecond, as port_smem_tx_nofity */
};

static u32 ccb_user_len(unsigned int user)
{
	const struct vccci_ccb_cfg *cfg = vccci_ccb_cfgs(NULL);
	u32 len = 0;
	unsigned int i;

	for (i = ccb_first[user]; i < ccb_first[user + 1]; i++)
		len += cfg[i].dl_buf + cfg[i].ul_buf;
	return ALIGN(len, SZ_4K);		/* collect_ccb_info() */
}

/* port_smem_tx_nofity tells the modem at once and again 1 ms later, for what was written in between */
static enum hrtimer_restart ccb_notify_done(struct hrtimer *t)
{
	struct vccci_ccb *c = container_of(t, struct vccci_ccb, notify);

	if (c->md->state == VCCCI_READY)
		vccci_ccif_kick(c->md, AP_MD_CCB_WAKEUP);
	return HRTIMER_NORESTART;
}

/* The modem raised its CCB channel (CCIF channel 7): every waiting poll returns, as port_smem_rx_wakeup. */
void vccci_ccb_wakeup(struct vccci *md)
{
	struct vccci_ccb *c = md->ccb_log;
	unsigned long flags;

	if (!c)
		return;
	spin_lock_irqsave(&c->lock, flags);
	c->wakeup = ~0u;
	spin_unlock_irqrestore(&c->lock, flags);
	wake_up_all(&c->wq);
}

static bool ccb_woken(struct vccci_ccb *c, u32 mask)
{
	return (READ_ONCE(c->wakeup) & mask) || c->md->state != VCCCI_READY;
}

static long ccb_poll(struct vccci_ccb *c, u32 mask)
{
	unsigned long flags;
	int ret;

	ret = wait_event_interruptible(c->wq, ccb_woken(c, mask));
	spin_lock_irqsave(&c->lock, flags);
	c->wakeup &= ~mask;
	spin_unlock_irqrestore(&c->lock, flags);
	if (ret)
		return -EINTR;
	return c->md->state == VCCCI_READY ? 0 : -ENODEV;
}

static int ccb_put(unsigned long arg, u32 v)
{
	return put_user(v, (u32 __user *)arg);
}

static u32 ccb_md_state(struct vccci *md)
{
	/* ccci_fsm_get_md_state_for_user(): 0 invalid, 1 booting, 2 ready, 3 exception */
	switch (md->state) {
	case VCCCI_READY:
		return 2;
	case VCCCI_EXCEPTION:
		return 3;
	case VCCCI_BOOT_HS1:
	case VCCCI_BOOT_HS2:
		return 1;
	default:
		return 0;
	}
}

static long ccb_ctrl_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	struct vccci_ccb *c = container_of(f->private_data, struct vccci_ccb, ctrl);
	const struct vccci_ccb_cfg *cfg;
	unsigned int n, user;

	cfg = vccci_ccb_cfgs(&n);
	switch (cmd) {
	case CCCI_IOC_CCB_CTRL_BASE:
		return ccb_put(arg, c->md->smem_nc_phys + SMEM_OFF_CCB_CTRL);
	case CCCI_IOC_CCB_CTRL_LEN:
		return ccb_put(arg, SMEM_LEN_CCB_CTRL);
	case CCCI_IOC_GET_CCB_CONFIG_LENGTH:
		return ccb_put(arg, n);
	case CCCI_IOC_GET_CCB_CONFIG: {
		/* in: the index of an entry of the table; out: that entry, its user counted from the first CCB user */
		struct vccci_ccb_config_user u;
		u32 idx;

		if (copy_from_user(&u, (void __user *)arg, sizeof(u)))
			return -EFAULT;
		idx = u.user_id;
		if (idx >= n)
			return -EINVAL;
		for (user = 0; idx >= ccb_first[user + 1]; user++)
			;
		memset(&u, 0, sizeof(u));
		u.user_id = user;
		u.core_id = P_CORE;
		u.dl_page_size = cfg[idx].dl_page;
		u.ul_page_size = cfg[idx].ul_page;
		u.dl_buff_size = cfg[idx].dl_buf;
		u.ul_buff_size = cfg[idx].ul_buf;
		return copy_to_user((void __user *)arg, &u, sizeof(u)) ? -EFAULT : 0;
	}
	case CCCI_IOC_CCB_CTRL_INFO: {
		struct vccci_ccb_ctrl_info info;

		if (copy_from_user(&info, (void __user *)arg, sizeof(info)))
			return -EFAULT;
		if (info.user_id >= CCB_USERS)
			return -EINVAL;
		info.ctrl_offset = ccb_first[info.user_id];
		info.ctrl_addr = c->md->smem_nc_phys + SMEM_OFF_CCB_CTRL;
		info.ctrl_length = SMEM_LEN_CCB_CTRL;
		if (copy_to_user((void __user *)arg, &info, sizeof(info)))
			return -EFAULT;
		/* stock: the user's state becomes CCB_USER_OK; libccci_util registers only a user in that state */
		if (info.user_id == CCB_DHL)
			WRITE_ONCE(c->state, CCB_USER_OK);
		return 0;
	}
	case CCCI_IOC_GET_MD_STATE:
		return ccb_put(arg, ccb_md_state(c->md));
	}
	return vccci_postfix_ioctl(cmd, arg);
}

static long ccb_dhl_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	struct vccci_ccb *c = container_of(f->private_data, struct vccci_ccb, dhl);
	u32 v;

	switch (cmd) {
	case CCCI_IOC_SMEM_BASE:
		return ccb_put(arg, c->md->smem_c_phys + c->dhl_off);
	case CCCI_IOC_SMEM_LEN:
		return ccb_put(arg, c->dhl_len);
	case CCCI_IOC_CCB_CTRL_OFFSET:
		return ccb_put(arg, ccb_first[CCB_DHL]);
	case CCCI_IOC_SMEM_TX_NOTIFY:
		if (get_user(v, (u32 __user *)arg))
			return -EFAULT;
		if (v != P_CORE)
			return 0;		/* md_cd_send_ccb_tx_notify: the other cores are not told */
		if (c->md->state != VCCCI_READY)
			return -ENODEV;
		if (!hrtimer_active(&c->notify)) {
			vccci_ccif_kick(c->md, AP_MD_CCB_WAKEUP);	/* busy: the modem has not taken the last one */
			hrtimer_start(&c->notify, ms_to_ktime(1), HRTIMER_MODE_REL);
		}
		return 0;
	case CCCI_IOC_SMEM_RX_POLL:
		if (get_user(v, (u32 __user *)arg))
			return -EFAULT;
		return ccb_poll(c, v);
	case CCCI_IOC_SMEM_SET_STATE:
		if (get_user(v, (u32 __user *)arg))
			return -EFAULT;
		WRITE_ONCE(c->state, v);
		return 0;
	case CCCI_IOC_SMEM_GET_STATE:
		return ccb_put(arg, READ_ONCE(c->state));
	case CCCI_IOC_GET_MD_STATE:
		return ccb_put(arg, ccb_md_state(c->md));
	}
	return vccci_postfix_ioctl(cmd, arg);
}

static int ccb_map(struct vm_area_struct *vma, phys_addr_t base, u32 len)
{
	if (vma->vm_pgoff || vma->vm_end - vma->vm_start > PAGE_ALIGN(len))
		return -EINVAL;
	/* as the driver maps the share memory: write-combined, never in the AP's caches */
	vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);
	return vm_iomap_memory(vma, base, len);
}

static int ccb_ctrl_mmap(struct file *f, struct vm_area_struct *vma)
{
	struct vccci_ccb *c = container_of(f->private_data, struct vccci_ccb, ctrl);

	return ccb_map(vma, c->md->smem_nc_phys + SMEM_OFF_CCB_CTRL, SMEM_LEN_CCB_CTRL);
}

static int ccb_dhl_mmap(struct file *f, struct vm_area_struct *vma)
{
	struct vccci_ccb *c = container_of(f->private_data, struct vccci_ccb, dhl);

	return ccb_map(vma, c->md->smem_c_phys + c->dhl_off, c->dhl_len);
}

/* the DHL raw buffer (CCCI_SMEM_CH user SMEM_USER_RAW_DHL, RTF_DHL_RAW_SHARE_MEMORY): emdlogger1 maps it too */
static long ccb_raw_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	struct vccci_ccb *c = container_of(f->private_data, struct vccci_ccb, raw);

	switch (cmd) {
	case CCCI_IOC_SMEM_BASE:
		return ccb_put(arg, c->md->smem_c_phys + VCCCI_DHL_RAW_OFF);
	case CCCI_IOC_SMEM_LEN:
		return ccb_put(arg, c->md->smem_c_size - VCCCI_DHL_RAW_OFF);
	case CCCI_IOC_GET_MD_STATE:
		return ccb_put(arg, ccb_md_state(c->md));
	}
	return vccci_postfix_ioctl(cmd, arg);
}

static int ccb_raw_mmap(struct file *f, struct vm_area_struct *vma)
{
	struct vccci_ccb *c = container_of(f->private_data, struct vccci_ccb, raw);

	return ccb_map(vma, c->md->smem_c_phys + VCCCI_DHL_RAW_OFF, c->md->smem_c_size - VCCCI_DHL_RAW_OFF);
}

static const struct file_operations ccb_ctrl_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = ccb_ctrl_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.mmap = ccb_ctrl_mmap,
	.llseek = noop_llseek,
};

static const struct file_operations ccb_raw_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = ccb_raw_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.mmap = ccb_raw_mmap,
	.llseek = noop_llseek,
};

static const struct file_operations ccb_dhl_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = ccb_dhl_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.mmap = ccb_dhl_mmap,
	.llseek = noop_llseek,
};

/*
 * A stopped or crashed modem ends every poll (port_smem_md_state_notify). On stock, ccci_mdinit makes the CCB users
 * ready at each modem start (libccci_util ccci_ccb_init_users: the control headers, which this driver seeds before
 * the start, then CCCI_IOC_CCB_CTRL_INFO, which sets the user's state to CCB_USER_OK); libccci_util's
 * ccci_ccb_register refuses a user in any other state. Here the driver does it when the modem is ready.
 */
void vccci_ccb_state_changed(struct vccci *md)
{
	struct vccci_ccb *c = md->ccb_log;

	if (!c)
		return;
	WRITE_ONCE(c->state, md->state == VCCCI_READY ? CCB_USER_OK : CCB_USER_INVALID);
	wake_up_all(&c->wq);
}

int vccci_ccb_init(struct vccci *md)
{
	struct vccci_ccb *c;
	int ret;

	if (!md_log)
		return 0;
	c = devm_kzalloc(md->dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->md = md;
	c->dhl_off = 0;				/* the first CCB user: the start of the CCB data region */
	c->dhl_len = ccb_user_len(CCB_DHL);
	if (c->dhl_len > md->ccb_data_size || md->smem_c_size <= VCCCI_DHL_RAW_OFF) {
		dev_err(md->dev, "CCB DHL buffers (%u bytes) do not fit the CCB data region\n", c->dhl_len);
		return -EINVAL;
	}
	spin_lock_init(&c->lock);
	init_waitqueue_head(&c->wq);
	hrtimer_setup(&c->notify, ccb_notify_done, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	c->ctrl = (struct miscdevice){ .minor = MISC_DYNAMIC_MINOR, .name = VCCCI_NAME "-ccbctrl",
				       .fops = &ccb_ctrl_fops, .parent = md->dev };
	c->dhl = (struct miscdevice){ .minor = MISC_DYNAMIC_MINOR, .name = VCCCI_NAME "-ccbdhl",
				      .fops = &ccb_dhl_fops, .parent = md->dev };
	ret = misc_register(&c->ctrl);
	if (ret)
		return ret;
	c->raw = (struct miscdevice){ .minor = MISC_DYNAMIC_MINOR, .name = VCCCI_NAME "-rawdhl",
				      .fops = &ccb_raw_fops, .parent = md->dev };
	ret = misc_register(&c->dhl);
	if (ret) {
		misc_deregister(&c->ctrl);
		return ret;
	}
	ret = misc_register(&c->raw);
	if (ret) {
		misc_deregister(&c->dhl);
		misc_deregister(&c->ctrl);
		return ret;
	}
	md->ccb_log = c;
	return 0;
}

void vccci_ccb_exit(struct vccci *md)
{
	struct vccci_ccb *c = md->ccb_log;

	if (!c)
		return;
	md->ccb_log = NULL;
	misc_deregister(&c->raw);
	misc_deregister(&c->dhl);
	misc_deregister(&c->ctrl);
	hrtimer_cancel(&c->notify);
	wake_up_all(&c->wq);
}
