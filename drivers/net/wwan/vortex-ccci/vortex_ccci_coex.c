// SPDX-License-Identifier: GPL-2.0-only
/* Bounded CCCI IPC transport for WMT/LTE coexistence. Native callback ABI is
 * separate from the six-word ARM32 ILM wire header. No firmware pointers used. */
#include <linux/module.h>
#include <linux/debugfs.h>
#include <linux/seq_file.h>
#include <linux/notifier.h>
#include <linux/unaligned.h>
#include "vortex_ccci.h"
#include "vortex_ccci_coex.h"

#define COEX_MAX_LOCAL 1204 /* 1200-byte WMT command payload + local header */
#define COEX_MAX_QUEUED 32
struct coex_wire_ilm { __le32 src, dst, sap, msg, local, peer; };
static DEFINE_MUTEX(coex_md_lock);
static DEFINE_MUTEX(coex_registration_lock);
static struct vccci *coex_md;
static struct workqueue_struct *coex_wq;
static struct sk_buff_head coex_rxq;
static struct work_struct coex_work;
static BLOCKING_NOTIFIER_HEAD(coex_notifiers);
static atomic64_t coex_rx_count = ATOMIC64_INIT(0);
static atomic64_t coex_tx_count = ATOMIC64_INIT(0);
static atomic64_t coex_drop_count = ATOMIC64_INIT(0);
static atomic64_t coex_delivery_errors = ATOMIC64_INIT(0);
static atomic64_t coex_no_consumer = ATOMIC64_INIT(0);
static int (*coex_receive)(struct ipc_ilm *);

static int coex_notify(struct notifier_block *nb, unsigned long event, void *data)
{
	return coex_receive ? notifier_from_errno(coex_receive(data)) : NOTIFY_DONE;
}
static struct notifier_block coex_nb = { .notifier_call = coex_notify };

int mtk_conn_md_bridge_reg(u32 id, struct conn_md_bridge_ops *ops)
{
	int ret;
	if (id != AP_MOD_WMT || !ops || !ops->rx_cb)
		return -EINVAL;
	mutex_lock(&coex_registration_lock);
	if (coex_receive) {
		ret = -EBUSY;
	} else {
		coex_receive = ops->rx_cb;
		ret = blocking_notifier_chain_register(&coex_notifiers, &coex_nb);
		if (ret)
			coex_receive = NULL;
	}
	mutex_unlock(&coex_registration_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_conn_md_bridge_reg);

int mtk_conn_md_bridge_unreg(u32 id)
{
	if (id != AP_MOD_WMT)
		return -EINVAL;
	mutex_lock(&coex_registration_lock);
	if (coex_receive) {
		/* Wait for callbacks before the WMT module's text can disappear. */
		blocking_notifier_chain_unregister(&coex_notifiers, &coex_nb);
		coex_receive = NULL;
	}
	mutex_unlock(&coex_registration_lock);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_conn_md_bridge_unreg);

int mtk_conn_md_bridge_send_msg(struct ipc_ilm *ilm)
{
	struct coex_wire_ilm *wire;
	struct ccci_header header = {};
	u8 *data;
	size_t len;
	int ret = -ENODEV;
	if (!ilm || ilm->src_mod_id != AP_MOD_WMT || ilm->dest_mod_id != MD_MOD_EL1 ||
	    !ilm->local_para_ptr || ilm->peer_buff_ptr)
		return -EINVAL;
	len = ilm->local_para_ptr->msg_len;
	if (len < sizeof(struct local_para) || len > COEX_MAX_LOCAL ||
	    ilm->msg_id <= IPC_EL1_MSG_ID_BEGIN ||
	    ilm->msg_id >= IPC_EL1_MSG_ID_BEGIN + IPC_EL1_MSG_ID_RANGE)
		return -EMSGSIZE;
	data = kzalloc(sizeof(*wire) + len, GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	wire = (struct coex_wire_ilm *)data;
	wire->src = cpu_to_le32(ilm->src_mod_id);
	wire->dst = cpu_to_le32(ilm->dest_mod_id);
	wire->sap = cpu_to_le32(ilm->sap_id);
	wire->msg = cpu_to_le32(ilm->msg_id);
	wire->local = cpu_to_le32(1);
	memcpy(data + sizeof(*wire), ilm->local_para_ptr, len);
	header.data[1] = cpu_to_le32(sizeof(header) + sizeof(*wire) + len);
	header.channel = cpu_to_le16(CCCI_IPC_TX);
	header.reserved = cpu_to_le32(MD_MOD_EL1);
	mutex_lock(&coex_md_lock);
	if (coex_md && coex_md->state == VCCCI_READY)
		ret = vccci_ccif_send(coex_md, Q_DEFAULT, &header, data, sizeof(*wire) + len);
	mutex_unlock(&coex_md_lock);
	if (!ret)
		atomic64_inc(&coex_tx_count);
	kfree(data);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_conn_md_bridge_send_msg);

static void coex_rx_work(struct work_struct *work)
{
	struct sk_buff *skb;
	while ((skb = skb_dequeue(&coex_rxq))) {
		struct ccci_header *h = (void *)skb->data;
		struct coex_wire_ilm *wire = (void *)(h + 1);
		struct local_para *local = (void *)(wire + 1);
		struct ipc_ilm ilm = {
			.src_mod_id = le32_to_cpu(wire->src),
			.dest_mod_id = AP_MOD_WMT,
			.sap_id = le32_to_cpu(wire->sap),
			.msg_id = le32_to_cpu(wire->msg),
			.local_para_ptr = local,
		};
		int result = blocking_notifier_call_chain(&coex_notifiers, 0, &ilm);
		if (result == NOTIFY_DONE)
			atomic64_inc(&coex_no_consumer);
		else if (notifier_to_errno(result))
			atomic64_inc(&coex_delivery_errors);
		kfree_skb(skb);
	}
}

static bool coex_valid_frame(const void *data, size_t size)
{
	const struct ccci_header *h = (const void *)data;
	const struct coex_wire_ilm *wire;
	size_t base = sizeof(*h) + sizeof(*wire), len;
	if (size < base + sizeof(struct local_para))
		return false;
	wire = (const void *)(h + 1);
	len = get_unaligned_le16((const u8 *)data + base + 2);
	if (le32_to_cpu(h->reserved) != AP_MOD_WMT ||
	    (le32_to_cpu(wire->src) != MD_MOD_EL1 &&
	     le32_to_cpu(wire->src) != MD_MOD_GMMGR) || !wire->local || wire->peer ||
	    le32_to_cpu(wire->msg) <= IPC_EL1_MSG_ID_BEGIN ||
	    le32_to_cpu(wire->msg) >= IPC_EL1_MSG_ID_BEGIN + IPC_EL1_MSG_ID_RANGE ||
	    len < sizeof(struct local_para) || len > COEX_MAX_LOCAL ||
	    size != base + len || le32_to_cpu(h->data[1]) != size)
		return false;
	return true;
}

void vccci_coex_rx(struct vccci *md, struct sk_buff *skb)
{
	if (!coex_valid_frame(skb->data, skb->len))
		goto drop;
	mutex_lock(&coex_md_lock);
	if (coex_md == md && coex_wq && skb_queue_len(&coex_rxq) < COEX_MAX_QUEUED) {
		atomic64_inc(&coex_rx_count);
		skb_queue_tail(&coex_rxq, skb);
		queue_work(coex_wq, &coex_work);
		mutex_unlock(&coex_md_lock);
		return;
	}
	mutex_unlock(&coex_md_lock);
drop:
	atomic64_inc(&coex_drop_count);
	dev_warn_ratelimited(md->dev, "coexistence IPC dropped: invalid frame or unavailable queue\n");
	kfree_skb(skb);
}

int vccci_coex_init(struct vccci *md)
{
	int ret = 0;
	mutex_lock(&coex_md_lock);
	if (coex_md) {
		ret = -EBUSY;
		goto out;
	}
	coex_wq = alloc_ordered_workqueue("vortex-coex", WQ_MEM_RECLAIM);
	if (!coex_wq) {
		ret = -ENOMEM;
		goto out;
	}
	skb_queue_head_init(&coex_rxq);
	INIT_WORK(&coex_work, coex_rx_work);
	coex_md = md;
out:
	mutex_unlock(&coex_md_lock);
	return ret;
}

void vccci_coex_exit(struct vccci *md)
{
	struct workqueue_struct *wq = NULL;
	mutex_lock(&coex_md_lock);
	if (coex_md == md) {
		coex_md = NULL;
		wq = coex_wq;
		coex_wq = NULL;
	}
	mutex_unlock(&coex_md_lock);
	if (wq) {
		destroy_workqueue(wq);
		skb_queue_purge(&coex_rxq);
	}
}

static int coex_stats_show(struct seq_file *m, void *unused)
{
	seq_printf(m, "rx=%lld tx=%lld dropped=%lld delivery_errors=%lld no_consumer=%lld\n",
		atomic64_read(&coex_rx_count), atomic64_read(&coex_tx_count),
		atomic64_read(&coex_drop_count), atomic64_read(&coex_delivery_errors),
		atomic64_read(&coex_no_consumer));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(coex_stats);
void vccci_coex_debugfs(struct vccci *md)
{
	debugfs_create_file("coexistence", 0400, md->debugfs, NULL, &coex_stats_fops);
}
