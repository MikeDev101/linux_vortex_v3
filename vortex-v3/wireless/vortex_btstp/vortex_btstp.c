// SPDX-License-Identifier: GPL-2.0
/*
 * vortex_btstp - Bluetooth HCI driver for the MT6739 CONSYS (chip 0x0699)
 *                on the Vortex V3, layered on the ported MediaTek WMT/STP/BTIF
 *                modules.
 *
 * Tested on the phone: see README.md for what works and what is open.
 *
 * Data path
 *   BlueZ  <-> hci_dev (this driver) <-> STP channel BT_TASK_INDX
 *          <-> STP core (vendor module) <-> BTIF <-> CONSYS BGF subsystem
 *
 * This replaces the vendor stp_chrdev_bt (/dev/stpbt + Android
 * libbluetooth_mtk) with a native hci_dev, so stock BlueZ can drive the
 * controller.  The STP BT channel carries plain H:4 frames (packet type byte
 * first), exactly what userspace writes to /dev/stpbt on stock Android.
 *
 * Power: BT is switched on with mtk_wcn_wmt_func_on(WMTDRV_TYPE_BT).  WMT
 * owns CONSYS power, the BGF wake EINT, the ROM patch download and STP
 * sleep/wake (PSM).  This driver does not touch registers, clocks or IRQs.
 *
 * Reference designs:
 *   - drivers/bluetooth/btmtkuart.c (MT7622 SoC BT over BTIF + STP framing)
 *   - MediaTek's old combo hci_stp.c (BlueZ HCI driver on top of STP)
 *   - MediaTek stp_chrdev_bt.c (current vendor char device)
 */

#include <linux/delay.h>
#include <linux/kernel_read_file.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/skbuff.h>
#include <linux/version.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 12, 0)
#include <linux/unaligned.h>
#else
#include <asm/unaligned.h>
#endif

#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>

#include "connsys_stp_api.h"

#define DRV_NAME		"vortex-btstp"

#ifndef hci_set_quirk		/* < 6.16: quirks were a plain bitmap */
#define hci_set_quirk(hdev, nr)	set_bit((nr), &(hdev)->quirks)
#endif

#define VX_RX_CHUNK		1024
#define VX_TX_RETRIES		50	/* x VX_TX_RETRY_MS */
#define VX_TX_RETRY_MS		2
#define VX_WAKE_HOLD_MS		100	/* see BT_event_cb() in stp_chrdev_bt.c */

enum {
	VX_RUNNING,		/* hdev open, STP callbacks armed */
	VX_CHIP_RESET,		/* WMT whole-chip reset in progress */
};

struct vx_bt {
	struct device *dev;
	struct hci_dev *hdev;
	unsigned long flags;

	struct workqueue_struct *wq;
	struct work_struct rx_work;
	struct work_struct tx_work;
	struct sk_buff_head txq;

	/* H:4 reassembly state (STP delivers a byte stream) */
	struct sk_buff *rx_skb;
	unsigned int rx_expect;
	bool rx_hdr_done;
	u8 rxbuf[VX_RX_CHUNK];
};

/* STP/WMT callbacks carry no context pointer, so there is one instance. */
static struct vx_bt *vx_inst;

static bool standalone = true;
module_param(standalone, bool, 0444);
MODULE_PARM_DESC(standalone,
		 "Register our own platform device (no DT node needed)");

/* ------------------------------------------------------------------------
 * Vendor setup, as the stock library does it.
 *
 * libbluetooth_mtk.so of the Vortex firmware picks its "consys" script for chip
 * 0x6739: BD address (0xfc1a), the three commands below, HCI Reset. Their
 * parameters come from the phone's NVRAM record BT_Addr. BlueZ sends the BD
 * address (vx_set_bdaddr) and the Reset right after setup.
 *
 * Stock then also sends 0x1804, Write Simple Pairing Debug Mode = 1. That makes
 * the controller pair with the publicly known debug key, so it is left out.
 * ---------------------------------------------------------------------- */
#define VX_NVRAM_PATH	"/etc/firmware/nvram/BT_Addr"	/* scripts/vortex-nvram.py */
#define VX_NVRAM_SIZE	440	/* 438-byte record + 0xaa + checksum */
#define VX_NVRAM_CMDS	12	/* the first command's parameters */

struct vx_init_cmd {
	u16 opcode;
	u8 plen;
	u8 nvram;		/* offset of the parameters in the record */
	u8 param[7];		/* without a record: the stock library's defaults */
	const char *what;
};

static const struct vx_init_cmd vx_init_cmds[] = {
	{ 0xfc79, 6, 12, { 0x07, 0x80, 0x00, 0x06, 0x07, 0x07 }, "radio" },
	{ 0xfc93, 3, 27, { 0xff, 0xff, 0xff }, "TX power offset" },
	{ 0xfc7a, 7, 18, { 0x03, 0x40, 0x1f, 0x40, 0x1f, 0x00, 0x04 }, "sleep mode" },
};

/* MediaTek NVRAM checksum: add at even offsets, XOR at odd ones. */
static bool vx_nvram_valid(const u8 *rec, ssize_t len)
{
	u8 sum = 0;
	int i;

	if (len != VX_NVRAM_SIZE || rec[VX_NVRAM_SIZE - 2] != 0xaa)
		return false;
	for (i = 0; i < VX_NVRAM_SIZE - 2; i++)
		sum = i & 1 ? sum ^ rec[i] : sum + rec[i];
	/* An all-zero record has no settings: stock uses its defaults too. */
	return sum == rec[VX_NVRAM_SIZE - 1] &&
	       memchr_inv(rec + VX_NVRAM_CMDS, 0, VX_NVRAM_SIZE - 2 - VX_NVRAM_CMDS);
}

/* The phone's record, or NULL. The caller frees it. */
static u8 *vx_nvram_read(struct hci_dev *hdev)
{
	void *rec = NULL;
	ssize_t len;

	len = kernel_read_file_from_path(VX_NVRAM_PATH, 0, &rec, VX_NVRAM_SIZE,
					 NULL, READING_FIRMWARE);
	if (len >= 0 && vx_nvram_valid(rec, len))
		return rec;

	bt_dev_warn(hdev, "%s: %s: using stock defaults, no BD address",
		    VX_NVRAM_PATH, len < 0 ? "not readable" : "not valid");
	if (len >= 0)
		vfree(rec);
	return NULL;
}

/* ------------------------------------------------------------------------
 * RX: STP event callback -> work -> drain BT rx queue -> H:4 reassembly
 * ---------------------------------------------------------------------- */
static int vx_h4_hdr_len(u8 type)
{
	switch (type) {
	case HCI_EVENT_PKT:	return HCI_EVENT_HDR_SIZE;
	case HCI_ACLDATA_PKT:	return HCI_ACL_HDR_SIZE;
	case HCI_SCODATA_PKT:	return HCI_SCO_HDR_SIZE;
	case HCI_ISODATA_PKT:	return HCI_ISO_HDR_SIZE;
	default:		return -EILSEQ;
	}
}

static unsigned int vx_h4_payload_len(u8 type, const u8 *hdr)
{
	switch (type) {
	case HCI_EVENT_PKT:	return hdr[1];
	case HCI_ACLDATA_PKT:	return get_unaligned_le16(hdr + 2);
	case HCI_SCODATA_PKT:	return hdr[2];
	case HCI_ISODATA_PKT:	return get_unaligned_le16(hdr + 2) & 0x3fff;
	default:		return 0;
	}
}

static void vx_rx_drop(struct vx_bt *bt)
{
	kfree_skb(bt->rx_skb);
	bt->rx_skb = NULL;
	bt->hdev->stat.err_rx++;
}

/* The controller has every LE command of Bluetooth 4.0 but leaves them out of its
 * Read Local Supported Commands answer. The HCI core then masks the events of LE
 * scans and connections, and neither works. Add them to the answer. (The newer
 * ones it really does not have: it answers Unknown HCI Command.)
 */
static void vx_fix_supported_commands(struct sk_buff *skb)
{
	struct {
		struct hci_event_hdr hdr;
		struct hci_ev_cmd_complete cc;
		struct hci_rp_read_local_commands rp;
	} __packed *ev = (void *)skb->data;

	if (hci_skb_pkt_type(skb) != HCI_EVENT_PKT || skb->len < sizeof(*ev) ||
	    ev->hdr.evt != HCI_EV_CMD_COMPLETE ||
	    ev->cc.opcode != cpu_to_le16(HCI_OP_READ_LOCAL_COMMANDS) ||
	    ev->rp.status)
		return;

	ev->rp.commands[25] |= 0xf7;	/* bit 3 is reserved */
	ev->rp.commands[26] |= 0xff;
	ev->rp.commands[27] |= 0xff;
	ev->rp.commands[28] |= 0x0f;	/* bits 4 to 6: LE tests, not checked */
}

static void vx_rx_bytes(struct vx_bt *bt, const u8 *p, int n)
{
	struct hci_dev *hdev = bt->hdev;

	while (n > 0) {
		struct sk_buff *skb = bt->rx_skb;
		unsigned int take;

		if (!skb) {
			u8 type = *p++;
			int hl;

			n--;
			hl = vx_h4_hdr_len(type);
			if (hl < 0) {
				bt_dev_err(hdev, "bad H:4 type 0x%02x", type);
				hdev->stat.err_rx++;
				continue;	/* resync byte by byte */
			}
			skb = bt_skb_alloc(HCI_MAX_FRAME_SIZE, GFP_KERNEL);
			if (!skb) {
				hdev->stat.err_rx++;
				return;
			}
			hci_skb_pkt_type(skb) = type;
			bt->rx_skb = skb;
			bt->rx_expect = hl;
			bt->rx_hdr_done = false;
			continue;
		}

		take = min_t(unsigned int, n, bt->rx_expect);
		skb_put_data(skb, p, take);
		p += take;
		n -= take;
		bt->rx_expect -= take;
		if (bt->rx_expect)
			continue;

		if (!bt->rx_hdr_done) {
			unsigned int pl;

			pl = vx_h4_payload_len(hci_skb_pkt_type(skb), skb->data);
			bt->rx_hdr_done = true;
			if (pl > skb_tailroom(skb)) {
				bt_dev_err(hdev, "H:4 payload too long (%u)", pl);
				vx_rx_drop(bt);
				continue;
			}
			bt->rx_expect = pl;
			if (pl)
				continue;
		}

		bt->rx_skb = NULL;
		vx_fix_supported_commands(skb);
		hci_recv_frame(hdev, skb);
	}
}

static void vx_rx_work(struct work_struct *work)
{
	struct vx_bt *bt = container_of(work, struct vx_bt, rx_work);

	while (test_bit(VX_RUNNING, &bt->flags) &&
	       !mtk_wcn_stp_is_rxqueue_empty(BT_TASK_INDX)) {
		int n = mtk_wcn_stp_receive_data(bt->rxbuf, sizeof(bt->rxbuf),
						 BT_TASK_INDX);
		if (n <= 0)
			break;
		bt->hdev->stat.byte_rx += n;
		vx_rx_bytes(bt, bt->rxbuf, n);
	}
}

/* Called by the STP core when BT data lands in its rx queue, from the BTIF rx
 * thread (btif_rxd) that also serves WMT and the other channels, so only
 * schedule work here. */
static void vx_stp_event_cb(void)
{
	struct vx_bt *bt = READ_ONCE(vx_inst);

	if (!bt || !test_bit(VX_RUNNING, &bt->flags))
		return;
	pm_wakeup_event(bt->dev, VX_WAKE_HOLD_MS);
	queue_work(bt->wq, &bt->rx_work);
}

/* ------------------------------------------------------------------------
 * TX: hdev->send -> txq -> work -> mtk_wcn_stp_send_data()
 * ---------------------------------------------------------------------- */
static void vx_tx_stats(struct hci_dev *hdev, struct sk_buff *skb)
{
	switch (hci_skb_pkt_type(skb)) {
	case HCI_COMMAND_PKT:	hdev->stat.cmd_tx++; break;
	case HCI_ACLDATA_PKT:	hdev->stat.acl_tx++; break;
	case HCI_SCODATA_PKT:	hdev->stat.sco_tx++; break;
	}
	hdev->stat.byte_tx += skb->len;
}

static void vx_tx_work(struct work_struct *work)
{
	struct vx_bt *bt = container_of(work, struct vx_bt, tx_work);
	struct hci_dev *hdev = bt->hdev;
	struct sk_buff *skb;

	while ((skb = skb_dequeue(&bt->txq))) {
		int tries, ret = 0;

		if (!test_bit(VX_RUNNING, &bt->flags) ||
		    test_bit(VX_CHIP_RESET, &bt->flags)) {
			kfree_skb(skb);
			continue;
		}

		/* Prepend the H:4 packet type, as /dev/stpbt writers do. */
		if (skb_cow_head(skb, 1)) {
			hdev->stat.err_tx++;
			kfree_skb(skb);
			continue;
		}
		*(u8 *)skb_push(skb, 1) = hci_skb_pkt_type(skb);

		/* All or nothing: stp_core.c returns the full length, or 0
		 * when its tx ring or window is full. It also returns the
		 * full length for data it drops during a core dump. */
		for (tries = 0; tries < VX_TX_RETRIES; tries++) {
			ret = mtk_wcn_stp_send_data(skb->data, skb->len,
						    BT_TASK_INDX);
			if (ret == skb->len)
				break;
			msleep(VX_TX_RETRY_MS);
		}

		if (ret != skb->len) {
			bt_dev_err(hdev, "STP send failed (%d/%u)", ret, skb->len);
			hdev->stat.err_tx++;
		} else {
			skb_pull(skb, 1);
			vx_tx_stats(hdev, skb);
		}
		kfree_skb(skb);
	}
}

static int vx_send(struct hci_dev *hdev, struct sk_buff *skb)
{
	struct vx_bt *bt = hci_get_drvdata(hdev);

	skb_queue_tail(&bt->txq, skb);
	queue_work(bt->wq, &bt->tx_work);
	return 0;
}

/* ------------------------------------------------------------------------
 * WMT whole-chip reset notification
 * ---------------------------------------------------------------------- */
static void vx_wmt_msg_cb(int src, int dst, int type, void *buf,
			  unsigned int sz)
{
	struct vx_bt *bt = READ_ONCE(vx_inst);
	int msg;

	if (!bt || src != VX_WMTDRV_TYPE_WMT || dst != VX_WMTDRV_TYPE_BT ||
	    type != VX_WMTMSG_TYPE_RESET || !buf || sz < sizeof(int))
		return;

	msg = *(int *)buf;
	switch (msg) {
	case VX_WMTRSTMSG_RESET_START:
		bt_dev_warn(bt->hdev, "CONSYS whole-chip reset started");
		set_bit(VX_CHIP_RESET, &bt->flags);
		break;
	case VX_WMTRSTMSG_RESET_END:
	case VX_WMTRSTMSG_RESET_END_FAIL:
		bt_dev_warn(bt->hdev, "CONSYS whole-chip reset %s",
			    msg == VX_WMTRSTMSG_RESET_END ? "done" : "FAILED");
		clear_bit(VX_CHIP_RESET, &bt->flags);
		/* Injects an HCI Hardware Error event; the core then closes
		 * and reopens the device, which re-runs func_on + setup. */
		hci_reset_dev(bt->hdev);
		break;
	}
}

/* ------------------------------------------------------------------------
 * hci_dev ops
 * ---------------------------------------------------------------------- */
static int vx_open(struct hci_dev *hdev)
{
	struct vx_bt *bt = hci_get_drvdata(hdev);

	/* Powers the BGF subsystem through WMT (FUNC_CTRL BT on over STP).
	 * May sleep for a long time. */
	if (!mtk_wcn_wmt_func_on(VX_WMTDRV_TYPE_BT)) {
		bt_dev_err(hdev, "WMT BT func_on failed");
		return -EIO;
	}

	if (!mtk_wcn_stp_is_ready()) {
		bt_dev_err(hdev, "STP not ready after func_on");
		mtk_wcn_wmt_func_off(VX_WMTDRV_TYPE_BT);
		return -ENODEV;
	}

	/* bluez=0: BT data is queued in the STP BT rx queue and signalled via
	 * the event callback (the stp_chrdev_bt model), rather than pushed
	 * through the single global if_rx hook (the old hci_stp.c model). */
	mtk_wcn_stp_set_bluez(0);

	set_bit(VX_RUNNING, &bt->flags);
	mtk_wcn_stp_register_event_cb(BT_TASK_INDX, vx_stp_event_cb);
	mtk_wcn_wmt_msgcb_reg(VX_WMTDRV_TYPE_BT, vx_wmt_msg_cb);

	/* Drain anything that arrived before the callback was armed. */
	queue_work(bt->wq, &bt->rx_work);
	return 0;
}

static int vx_close(struct hci_dev *hdev)
{
	struct vx_bt *bt = hci_get_drvdata(hdev);

	clear_bit(VX_RUNNING, &bt->flags);
	mtk_wcn_stp_register_event_cb(BT_TASK_INDX, NULL);
	mtk_wcn_wmt_msgcb_unreg(VX_WMTDRV_TYPE_BT);

	cancel_work_sync(&bt->rx_work);
	cancel_work_sync(&bt->tx_work);
	skb_queue_purge(&bt->txq);
	kfree_skb(bt->rx_skb);
	bt->rx_skb = NULL;

	if (!mtk_wcn_wmt_func_off(VX_WMTDRV_TYPE_BT))
		bt_dev_warn(hdev, "WMT BT func_off failed");
	return 0;
}

static int vx_flush(struct hci_dev *hdev)
{
	struct vx_bt *bt = hci_get_drvdata(hdev);

	skb_queue_purge(&bt->txq);
	return 0;
}

/* Runs at every power on: closing turns the BT core off, and it forgets this. */
static int vx_setup(struct hci_dev *hdev)
{
	/* No btmtk_setup_firmware(): on CONSYS the BT core runs from ROM and
	 * its ROM patch is applied by WMT at chip power-on. */
	u8 *rec = vx_nvram_read(hdev);
	int i, err = 0;

	for (i = 0; i < ARRAY_SIZE(vx_init_cmds) && !err; i++) {
		const struct vx_init_cmd *c = &vx_init_cmds[i];
		struct sk_buff *skb;

		skb = __hci_cmd_sync(hdev, c->opcode, c->plen,
				     rec ? rec + c->nvram : c->param,
				     HCI_INIT_TIMEOUT);
		if (IS_ERR(skb)) {
			err = PTR_ERR(skb);
			bt_dev_err(hdev, "vendor setup %s (0x%04x) failed: %d",
				   c->what, c->opcode, err);
		} else {
			kfree_skb(skb);
		}
	}

	/* The record holds the address in print order. The HCI core sends
	 * public_addr with vx_set_bdaddr() after this; an address given with
	 * btmgmt public-addr or the device tree stays. */
	if (!err && rec && !bacmp(&hdev->public_addr, BDADDR_ANY)) {
		bdaddr_t addr;

		baswap(&addr, (bdaddr_t *)rec);
		if (bacmp(&addr, BDADDR_ANY))
			bacpy(&hdev->public_addr, &addr);
	}
	vfree(rec);
	return err;
}

static int vx_set_bdaddr(struct hci_dev *hdev, const bdaddr_t *bdaddr)
{
	struct sk_buff *skb;

	/* Same MediaTek vendor command as btmtk_set_bdaddr() (0xfc1a). */
	skb = __hci_cmd_sync(hdev, 0xfc1a, sizeof(*bdaddr), bdaddr,
			     HCI_INIT_TIMEOUT);
	if (IS_ERR(skb)) {
		bt_dev_err(hdev, "set BD address failed: %ld", PTR_ERR(skb));
		return PTR_ERR(skb);
	}
	kfree_skb(skb);
	return 0;
}

/* ------------------------------------------------------------------------
 * platform driver
 * ---------------------------------------------------------------------- */
static int vx_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct hci_dev *hdev;
	struct vx_bt *bt;
	int err;

	if (READ_ONCE(vx_inst))
		return -EBUSY;

	bt = devm_kzalloc(dev, sizeof(*bt), GFP_KERNEL);
	if (!bt)
		return -ENOMEM;

	bt->dev = dev;
	skb_queue_head_init(&bt->txq);
	INIT_WORK(&bt->rx_work, vx_rx_work);
	INIT_WORK(&bt->tx_work, vx_tx_work);

	bt->wq = alloc_ordered_workqueue("vortex_btstp", WQ_HIGHPRI);
	if (!bt->wq)
		return -ENOMEM;

	hdev = hci_alloc_dev();
	if (!hdev) {
		err = -ENOMEM;
		goto err_wq;
	}

	bt->hdev = hdev;
	hdev->bus = HCI_UART;		/* BTIF is a UART-like FIFO */
	hci_set_drvdata(hdev, bt);
	SET_HCIDEV_DEV(hdev, dev);

	hdev->open = vx_open;
	hdev->close = vx_close;
	hdev->flush = vx_flush;
	hdev->send = vx_send;
	hdev->setup = vx_setup;
	hdev->set_bdaddr = vx_set_bdaddr;

	/* Lets a DT "local-bd-address" (filled in by the bootloader or a
	 * DT overlay) be programmed via set_bdaddr. */
	hci_set_quirk(hdev, HCI_QUIRK_USE_BDADDR_PROPERTY);
	hci_set_quirk(hdev, HCI_QUIRK_NON_PERSISTENT_SETUP);

	device_init_wakeup(dev, true);
	platform_set_drvdata(pdev, bt);
	WRITE_ONCE(vx_inst, bt);

	err = hci_register_dev(hdev);
	if (err < 0) {
		dev_err(dev, "hci_register_dev failed: %d\n", err);
		goto err_free;
	}

	dev_info(dev, "registered %s on CONSYS STP channel %d\n",
		 hdev->name, BT_TASK_INDX);
	return 0;

err_free:
	WRITE_ONCE(vx_inst, NULL);
	device_init_wakeup(dev, false);
	hci_free_dev(hdev);
err_wq:
	destroy_workqueue(bt->wq);
	return err;
}

static void vx_remove_common(struct platform_device *pdev)
{
	struct vx_bt *bt = platform_get_drvdata(pdev);

	hci_unregister_dev(bt->hdev);	/* calls vx_close() if open */
	WRITE_ONCE(vx_inst, NULL);
	device_init_wakeup(&pdev->dev, false);
	hci_free_dev(bt->hdev);
	destroy_workqueue(bt->wq);
}

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 11, 0)
static void vx_remove(struct platform_device *pdev)
{
	vx_remove_common(pdev);
}
#else
static int vx_remove(struct platform_device *pdev)
{
	vx_remove_common(pdev);
	return 0;
}
#endif

/* Not an upstream binding.  See README for the suggested DT node. */
static const struct of_device_id vx_of_match[] = {
	{ .compatible = "mediatek,mt6739-consys-bt" },
	{ }
};
MODULE_DEVICE_TABLE(of, vx_of_match);

static struct platform_driver vx_driver = {
	.probe = vx_probe,
	.remove = vx_remove,
	.driver = {
		.name = DRV_NAME,
		.of_match_table = vx_of_match,
	},
};

static struct platform_device *vx_pdev;

static int __init vx_init(void)
{
	int err;

	err = platform_driver_register(&vx_driver);
	if (err)
		return err;

	if (standalone) {
		vx_pdev = platform_device_register_simple(DRV_NAME,
							  PLATFORM_DEVID_NONE,
							  NULL, 0);
		if (IS_ERR(vx_pdev)) {
			platform_driver_unregister(&vx_driver);
			return PTR_ERR(vx_pdev);
		}
	}
	return 0;
}

static void __exit vx_exit(void)
{
	if (vx_pdev)
		platform_device_unregister(vx_pdev);
	platform_driver_unregister(&vx_driver);
}

module_init(vx_init);
module_exit(vx_exit);

MODULE_DESCRIPTION("Vortex V3 (MT6739 CONSYS) Bluetooth HCI driver over MediaTek STP");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:" DRV_NAME);
