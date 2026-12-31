// SPDX-License-Identifier: GPL-2.0-only
/*
 * vortex-ccci: logical ports.
 *
 *   AT (ttyC0)     -> WWAN AT port, /dev/wwan0at0, used by ModemManager
 *   AT2 (ttyC2)    -> second WWAN AT port (experimental, see README)
 *   fs (ccci_fs)   -> /dev/vortex-ccci-fs: filesystem service for the modem
 *   rpc (ccci_rpc) -> /dev/vortex-ccci-rpc: modem RPC service
 *   IMS channels   -> raw misc devices /dev/vortex-ccci-ims*, -woa, for the stock VoLTE services (ims_ports=0: none).
 *                     Nothing is queued for a device that is not open, so they cost nothing until then.
 *   control/system/status -> consumed in the driver
 *
 * Port numbers, channels and queues come from eccci/port/port_cfg.c
 * (md1_ccci_ports[], MD_GENERATION 6293).
 */
#include <linux/fs.h>
#include <linux/module.h>
#include <linux/poll.h>
#include <linux/skbuff.h>
#include <linux/compat.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include "vortex_ccci.h"

static bool ims_ports = true;
module_param(ims_ports, bool, 0444);
MODULE_PARM_DESC(ims_ports, "Expose the IMS and Wi-Fi calling channels as misc devices (default on)");

bool md_log;
module_param(md_log, bool, 0444);
MODULE_PARM_DESC(md_log, "Expose the modem log channel (ttyC1) as /dev/vortex-ccci-mdlog, for development (default off)");

/* stock ccci_get_md_check_hdr_inf: "1_" + the image type of the modem image's check header + "_n"; stock names the
 * modem's filter and trace database files by it (vendor/etc/firmware/catcher_filter_<postfix>.bin) */
static char *md_postfix = "";
module_param(md_postfix, charp, 0444);
MODULE_PARM_DESC(md_postfix, "With md_log: the modem image's postfix, answered to CCCI_IOC_GET_EXT_MD_POST_FIX on the log ports");

static bool second_at;
module_param(second_at, bool, 0444);
MODULE_PARM_DESC(second_at, "Expose ttyC2 (IPC UART channel) as a second WWAN AT port");

#define VCCCI_AT_FRAG	(3584 - 128 - sizeof(struct ccci_header))
/* CCCI_MTU, mt6739/ccci_config.h: payload limit of one packet */
#define VCCCI_RAW_MAX	(3584 - 128)
/* unread packets kept for an open device: at the MTU about 1.7 MB */
#define VCCCI_CHAR_BACKLOG	512
#define VCCCI_CHAR_HELD		16	/* messages kept for a port no one has open yet (.hold) */

struct vccci_port_desc {
	const char *name;
	enum vccci_port_kind kind;
	enum wwan_port_type wwan_type;
	u16 tx_ch, rx_ch;
	u8 txq, rxq;
	bool user_header;
	bool critical;
	bool *enable;	/* NULL: always */
	bool log_port;	/* a modem log port (md_log): answers the image postfix ioctl */
	bool hold;	/* what the modem sends before anyone opens it is kept for the first reader */
	u32 smem_off, smem_len;	/* shared memory the device maps (mmap), at this offset of the non-cached region */
};

static const struct vccci_port_desc port_table[] = {
	{ "ctrl", VPORT_CTRL, 0, CCCI_CONTROL_TX, CCCI_CONTROL_RX, Q_CTRL, Q_CTRL },
	{ "sys", VPORT_CTRL, 0, CCCI_SYSTEM_TX, CCCI_SYSTEM_RX, Q_CTRL, Q_CTRL },
	{ "status", VPORT_CTRL, 0, CCCI_STATUS_TX, CCCI_STATUS_RX, Q_CTRL, Q_CTRL },
	{ "at", VPORT_WWAN, WWAN_PORT_AT, CCCI_UART2_TX, CCCI_UART2_RX, Q_AT, Q_AT },
	{ "at2", VPORT_WWAN, WWAN_PORT_AT, CCCI_IPC_UART_TX, CCCI_IPC_UART_RX,
	  Q_DEFAULT, Q_DEFAULT, .enable = &second_at },
	{ "fs", VPORT_CHAR, 0, CCCI_FS_TX, CCCI_FS_RX, Q_FSD, Q_FSD,
	  .user_header = true, .critical = true },
	{ "rpc", VPORT_CHAR, 0, CCCI_RPC_TX, CCCI_RPC_RX, Q_DEFAULT, Q_DEFAULT,
	  .user_header = true, .critical = true },
	/* the speech task (stock ccci_aud): speech messages with the CCCI header from user space, and the audio region of
	 * the shared memory (stock ccci_raw_audio) mapped on the same device for the speech parameters */
	{ "aud", VPORT_CHAR, 0, CCCI_PCM_TX, CCCI_PCM_RX, Q_CTRL, Q_CTRL,
	  .user_header = true, .smem_off = SMEM_OFF_AUDIO, .smem_len = SMEM_LEN_AUDIO },
	{ "imsc", VPORT_CHAR, 0, CCCI_IMSC_UL, CCCI_IMSC_DL, Q_IMS, Q_IMS,
	  .enable = &ims_ports },
	{ "imsv", VPORT_CHAR, 0, CCCI_IMSV_UL, CCCI_IMSV_DL, Q_IMS, Q_IMS,
	  .enable = &ims_ports },
	/* Wi-Fi calling's audio relay (stock wfca). The modem greets it once, right at its start (seen on the phone,
	 * 2026-12-24: a message on IMSA_DL 25 ms after READY) and relays a call's audio through it only after that
	 * greeting is answered. Stock starts wfca in class core, before the modem; ours starts with Wi-Fi calling, after
	 * it, so the greeting is held for it. */
	{ "imsa", VPORT_CHAR, 0, CCCI_IMSA_UL, CCCI_IMSA_DL, Q_IMS, Q_IMS,
	  .enable = &ims_ports, .hold = true },
	{ "imsdc", VPORT_CHAR, 0, CCCI_IMSDC_UL, CCCI_IMSDC_DL, Q_IMS, Q_IMS,
	  .enable = &ims_ports },
	{ "imsem", VPORT_CHAR, 0, CCCI_IMSEM_UL, CCCI_IMSEM_DL, Q_IMS, Q_IMS,
	  .enable = &ims_ports },
	{ "imsm", VPORT_CHAR, 0, CCCI_IMSM_TX, CCCI_IMSM_RX, Q_DEFAULT, Q_DEFAULT,
	  .enable = &ims_ports },
	{ "woa", VPORT_CHAR, 0, CCCI_WOA_TX, CCCI_WOA_RX, Q_DEFAULT, Q_DEFAULT,
	  .enable = &ims_ports },
	/* the modem's trace (stock mdlogger's ttyC1): read only to find out what the modem reports there */
	{ "mdlog", VPORT_CHAR, 0, CCCI_MD_LOG_TX, CCCI_MD_LOG_RX, Q_MDLOG, Q_MDLOG,
	  .enable = &md_log, .log_port = true },
	/* and its control channels (eccci port_cfg.c: ccci_md_log_ctrl on UART1, ccci_mdl_monitor), which stock
	 * emdlogger1 opens to start the modem's logging when there is no CCB */
	{ "mdlogctrl", VPORT_CHAR, 0, CCCI_UART1_TX, CCCI_UART1_RX, Q_DEFAULT, Q_DEFAULT,
	  .enable = &md_log, .log_port = true },
	{ "mdlmon", VPORT_CHAR, 0, CCCI_MDL_MONITOR_UL, CCCI_MDL_MONITOR_DL, Q_DEFAULT, Q_DEFAULT,
	  .enable = &md_log, .log_port = true },
};

static void vccci_fill_header(struct ccci_header *h, u16 ch, u32 len)
{
	memset(h, 0, sizeof(*h));
	h->data[1] = cpu_to_le32(len);	/* data[0] = 0: length in data[1] */
	h->channel = cpu_to_le16(ch);
}

/* ------------------------------------------------------------------------
 * WWAN ports
 * ------------------------------------------------------------------------ */
static int vccci_wwan_start(struct wwan_port *wport)
{
	struct vccci_port *port = wwan_port_get_drvdata(wport);

	atomic_inc(&port->opened);
	return 0;
}

static void vccci_wwan_stop(struct wwan_port *wport)
{
	struct vccci_port *port = wwan_port_get_drvdata(wport);

	atomic_dec(&port->opened);
}

static int vccci_wwan_tx_one(struct vccci_port *port, struct sk_buff *frag)
{
	struct ccci_header h;

	vccci_fill_header(&h, port->tx_ch, sizeof(h) + skb_headlen(frag));
	return vccci_ccif_send(port->md, port->txq, &h, frag->data,
			       skb_headlen(frag));
}

static int vccci_wwan_tx(struct wwan_port *wport, struct sk_buff *skb)
{
	struct vccci_port *port = wwan_port_get_drvdata(wport);
	struct sk_buff *frag;
	int ret;

	if (port->md->state != VCCCI_READY)
		return -ENODEV;

	ret = vccci_wwan_tx_one(port, skb);
	skb_walk_frags(skb, frag) {
		if (ret)
			break;
		ret = vccci_wwan_tx_one(port, frag);
	}
	if (ret == -ENOSPC) {
		/* TODO: wwan_port_txoff() here and txon from the TX-done
		 * path once the modem moves tx.read. */
		return -EAGAIN;
	}
	if (!ret)
		consume_skb(skb);
	return ret;
}

static const struct wwan_port_ops vccci_wwan_ops = {
	.start = vccci_wwan_start,
	.stop = vccci_wwan_stop,
	.tx = vccci_wwan_tx,
};

/* ------------------------------------------------------------------------
 * Raw misc devices for the filesystem and RPC services.
 * With user_header the reader gets whole CCCI packets (header included) and
 * writes whole packets; this is the format ccci_fsd/ccci_rpcd use, so a
 * replacement daemon can be tested against captures of the stock one.
 * ------------------------------------------------------------------------ */
static struct vccci_port *misc_to_port(struct file *f)
{
	return container_of(f->private_data, struct vccci_port, misc);
}

static int vccci_char_open(struct inode *inode, struct file *f)
{
	struct vccci_port *port = misc_to_port(f);

	if (atomic_cmpxchg(&port->opened, 0, 1))
		return -EBUSY;
	return 0;
}

static int vccci_char_release(struct inode *inode, struct file *f)
{
	struct vccci_port *port = misc_to_port(f);

	skb_queue_purge(&port->rxq_skbs);
	atomic_set(&port->opened, 0);
	return 0;
}

static ssize_t vccci_char_read(struct file *f, char __user *buf, size_t count,
			       loff_t *ppos)
{
	struct vccci_port *port = misc_to_port(f);
	struct sk_buff *skb;
	size_t len;
	int ret;

	for (;;) {
		skb = skb_dequeue(&port->rxq_skbs);
		if (skb)
			break;
		if (f->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(port->rx_wq,
					       !skb_queue_empty(&port->rxq_skbs));
		if (ret)
			return ret;
	}

	/*
	 * At most one message per read; what does not fit stays for the next read (eccci port_char.c). volte_imsm_93
	 * reads a message's 8-byte header first, then its body. One reader per device (open is exclusive).
	 */
	len = min_t(size_t, count, skb->len);
	if (copy_to_user(buf, skb->data, len)) {
		skb_queue_head(&port->rxq_skbs, skb);
		return -EFAULT;
	}
	if (len < skb->len) {
		skb_pull(skb, len);
		skb_queue_head(&port->rxq_skbs, skb);
	} else {
		consume_skb(skb);
	}
	return len;
}

static ssize_t vccci_char_write(struct file *f, const char __user *buf,
				size_t count, loff_t *ppos)
{
	struct vccci_port *port = misc_to_port(f);
	struct ccci_header h;
	void *payload;
	size_t plen;
	int ret;

	if (port->md->state < VCCCI_BOOT_HS1 || port->md->state > VCCCI_READY)
		return -ENODEV;
	if (!count)
		return -EINVAL;

	/*
	 * port_dev_write(): a daemon that writes its own header may send the MTU plus that header, plus the
	 * 4-byte operation id on the filesystem channel (a ccci_fsd reply to op 0x1022 needs that room);
	 * other ports send at most the MTU per write and get a short count back.
	 */
	if (port->user_header) {
		size_t hlen = sizeof(h) + (port->rx_ch == CCCI_FS_RX ? sizeof(u32) : 0);

		if (count < sizeof(h))
			return -EINVAL;
		if (count > VCCCI_RAW_MAX + hlen)
			return -EMSGSIZE;
		if (copy_from_user(&h, buf, sizeof(h)))
			return -EFAULT;
		/* the daemon may not pick channels: force ours */
		h.channel = cpu_to_le16(port->tx_ch);
		/* header only: data[0] is the magic and data[1] the daemon's value; else data[1] is the length */
		if (count == sizeof(h))
			h.data[0] = cpu_to_le32(CCCI_MAGIC_NUM);
		else
			h.data[1] = cpu_to_le32(count);
		buf += sizeof(h);
		plen = count - sizeof(h);
	} else {
		count = min_t(size_t, count, VCCCI_RAW_MAX);
		plen = count;
		vccci_fill_header(&h, port->tx_ch, sizeof(h) + plen);
	}

	payload = memdup_user(buf, plen);
	if (IS_ERR(payload))
		return PTR_ERR(payload);
	ret = vccci_ccif_send(port->md, port->txq, &h, payload, plen);
	kfree(payload);
	if (ret == -ENOSPC)
		return -EAGAIN;
	return ret ? ret : count;
}

static __poll_t vccci_char_poll(struct file *f, poll_table *wait)
{
	struct vccci_port *port = misc_to_port(f);
	__poll_t mask = 0;

	poll_wait(f, &port->rx_wq, wait);
	if (!skb_queue_empty(&port->rxq_skbs))
		mask |= EPOLLIN | EPOLLRDNORM;
	if (vccci_ccif_write_room(port->md, port->txq, VCCCI_RAW_MAX) > 0)
		mask |= EPOLLOUT | EPOLLWRNORM;
	if (port->md->state == VCCCI_EXCEPTION)
		mask |= EPOLLERR;
	return mask;
}

#define CCCI_IOC_GET_EXT_MD_POST_FIX	_IOR('C', 34, unsigned int)
#define VCCCI_POSTFIX_LEN		16	/* IMG_POSTFIX_LEN */

/* The image postfix, for the log ports and the CCB log devices (eccci fsm/ccci_fsm_ioctl.c answers it on every port) */
long vccci_postfix_ioctl(unsigned int cmd, unsigned long arg)
{
	char fix[VCCCI_POSTFIX_LEN] = {};

	if (cmd != CCCI_IOC_GET_EXT_MD_POST_FIX || !md_postfix[0])
		return -ENOTTY;
	strscpy(fix, md_postfix, sizeof(fix));
	return copy_to_user((void __user *)arg, fix, sizeof(fix)) ? -EFAULT : 0;
}

/* emdlogger1 asks the log control port for it; nothing else is answered */
static long vccci_char_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	return misc_to_port(f)->log_port ? vccci_postfix_ioctl(cmd, arg) : -ENOTTY;
}

static int vccci_char_mmap(struct file *f, struct vm_area_struct *vma)
{
	struct vccci_port *port = misc_to_port(f);

	if (!port->smem_len)
		return -ENODEV;
	if (vma->vm_pgoff || vma->vm_end - vma->vm_start > PAGE_ALIGN(port->smem_len))
		return -EINVAL;
	/* as the driver maps it: write-combined (the modem reads it without the AP's caches) */
	vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);
	return vm_iomap_memory(vma, port->md->smem_nc_phys + port->smem_off, port->smem_len);
}

static const struct file_operations vccci_char_fops = {
	.mmap = vccci_char_mmap,
	.unlocked_ioctl = vccci_char_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.owner = THIS_MODULE,
	.open = vccci_char_open,
	.release = vccci_char_release,
	.read = vccci_char_read,
	.write = vccci_char_write,
	.poll = vccci_char_poll,
	.llseek = noop_llseek,
};

/* ------------------------------------------------------------------------
 * RX dispatch from the CCIF queues
 * ------------------------------------------------------------------------ */
void vccci_port_dispatch(struct vccci *md, unsigned int qno, struct sk_buff *skb)
{
	struct ccci_header *h = (struct ccci_header *)skb->data;
	struct vccci_port *port;
	u16 ch;

	if (skb->len < sizeof(*h))
		goto drop;
	ch = le16_to_cpu(h->channel);
	if (ch == CCCI_IPC_RX) {
		vccci_coex_rx(md, skb);
		return;
	}
	if (ch >= CCCI_CH_MAX || !(port = md->ch_to_port[ch]))
		goto drop;

	switch (port->kind) {
	case VPORT_CTRL:
		if (ch == CCCI_CONTROL_RX)
			vccci_ctrl_rx(md, skb);
		else if (ch == CCCI_SYSTEM_RX)
			vccci_sys_rx(md, skb);
		else
			dev_consume_skb_any(skb);	/* TODO: status poller */
		return;
	case VPORT_WWAN:
		if (!port->wwan)
			goto drop;
		skb_pull(skb, sizeof(*h));
		wwan_port_rx(port->wwan, skb);
		return;
	case VPORT_CHAR:
		/* a reader that has stopped must not take the phone's memory with it */
		if (atomic_read(&port->opened) ? skb_queue_len(&port->rxq_skbs) >= VCCCI_CHAR_BACKLOG :
		    !port->hold || skb_queue_len(&port->rxq_skbs) >= VCCCI_CHAR_HELD)
			goto drop;
		if (!port->user_header)
			skb_pull(skb, sizeof(*h));	/* the reader gets the payload only */
		skb_queue_tail(&port->rxq_skbs, skb);
		wake_up_interruptible(&port->rx_wq);
		return;
	}
drop:
	dev_dbg_ratelimited(md->dev, "Q%u: dropping packet for channel %u\n", qno,
			    skb->len >= sizeof(*h) ? le16_to_cpu(h->channel) : 0xffff);
	dev_kfree_skb_any(skb);
}

/* The modem's NVRAM reads need the fs and rpc services before HS2. */
bool vccci_ports_critical_ready(struct vccci *md)
{
	unsigned int i;

	for (i = 0; i < md->num_ports; i++)
		if (md->ports[i].critical && !atomic_read(&md->ports[i].opened))
			return false;
	return true;
}

/* Called once at probe: char devices exist from the start so that the
 * services can open them before the modem is started. */
int vccci_ports_init(struct vccci *md)
{
	unsigned int i, n = 0;
	int ret;

	md->ports = devm_kcalloc(md->dev, ARRAY_SIZE(port_table),
				 sizeof(*md->ports), GFP_KERNEL);
	if (!md->ports)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(port_table); i++) {
		const struct vccci_port_desc *d = &port_table[i];
		struct vccci_port *p;

		if (d->enable && !*d->enable)
			continue;
		p = &md->ports[n++];
		p->md = md;
		p->name = d->name;
		p->kind = d->kind;
		p->wwan_type = d->wwan_type;
		p->tx_ch = d->tx_ch;
		p->rx_ch = d->rx_ch;
		p->txq = d->txq;
		p->rxq = d->rxq;
		p->user_header = d->user_header;
		p->critical = d->critical;
		p->log_port = d->log_port;
		p->hold = d->hold;
		p->smem_off = d->smem_off;
		p->smem_len = d->smem_len;
		skb_queue_head_init(&p->rxq_skbs);
		init_waitqueue_head(&p->rx_wq);
		md->ch_to_port[d->rx_ch] = p;

		if (p->kind == VPORT_CHAR) {
			p->misc.minor = MISC_DYNAMIC_MINOR;
			p->misc.name = devm_kasprintf(md->dev, GFP_KERNEL,
						      VCCCI_NAME "-%s", d->name);
			p->misc.fops = &vccci_char_fops;
			p->misc.parent = md->dev;
			ret = misc_register(&p->misc);
			if (ret) {
				md->num_ports = n - 1;
				vccci_ports_exit(md);
				return ret;
			}
		}
	}
	md->num_ports = n;
	return 0;
}

void vccci_ports_exit(struct vccci *md)
{
	unsigned int i;

	vccci_ports_hide(md);
	for (i = 0; i < md->num_ports; i++) {
		struct vccci_port *p = &md->ports[i];

		if (p->kind == VPORT_CHAR && p->misc.name)
			misc_deregister(&p->misc);
		skb_queue_purge(&p->rxq_skbs);
	}
}

/* WWAN ports appear only when the modem is READY, so ModemManager probes a
 * modem that answers. They are removed again on exception or stop. */
int vccci_ports_expose(struct vccci *md)
{
	struct wwan_port_caps caps = {
		.frag_len = VCCCI_AT_FRAG,
		.headroom_len = 0,
	};
	unsigned int i;

	for (i = 0; i < md->num_ports; i++) {
		struct vccci_port *p = &md->ports[i];

		if (p->kind != VPORT_WWAN || p->wwan)
			continue;
		p->wwan = wwan_create_port(md->dev, p->wwan_type, &vccci_wwan_ops,
					   &caps, p);
		if (IS_ERR(p->wwan)) {
			int ret = PTR_ERR(p->wwan);

			p->wwan = NULL;
			dev_err(md->dev, "cannot create WWAN port %s: %d\n", p->name, ret);
			return ret;
		}
	}
	return 0;
}

void vccci_ports_hide(struct vccci *md)
{
	unsigned int i;

	for (i = 0; i < md->num_ports; i++) {
		struct vccci_port *p = &md->ports[i];

		if (p->wwan) {
			wwan_remove_port(p->wwan);
			p->wwan = NULL;
		}
	}
}
