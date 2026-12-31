// SPDX-License-Identifier: GPL-2.0-only
/*
 * vortex-ccci: data path (ccmni) as WWAN network links.
 *
 * Link id N is the stock interface "ccmniN". Link 0 exists from probe (netdev wwan0), so ModemManager and
 * NetworkManager find a data port next to the AT port; more links are made with
 *     ip link add wwan0-1 parentdev wwan0 type wwan linkid 1
 * The modem says which link a bearer uses (AT+EPDN=<aid>,"ifst", transIntfId % 100).
 *
 * On Gen93 the packets travel over the CLDMA (vortex_ccci_cldma.c), not the CCIF rings. They are raw IP: to the
 * modem with the link number in the descriptor, from the modem behind a 4-byte lhif_header that carries it.
 * Sources: ccmni/ccmni.c, eccci/port/port_net.c, eccci/port/port_cfg.c (queues), eccci/inc/ccci_core.h.
 */
#include <linux/if_arp.h>
#include <linux/if_ether.h>
#include <linux/netdevice.h>
#include <linux/rcupdate.h>
#include <linux/rtnetlink.h>
#include <linux/skbuff.h>

#include "vortex_ccci.h"

/* struct lhif_header: u16 pdcp_count; u8 flow:4, f:3, rsvd:1; u8 netif:5, nw_type:3 */
#define LHIF_HEADER_LEN		4
#define LHIF_NETIF(b)		((b) & 0x1f)

struct vccci_netdev {
	struct vccci *md;
	u32 if_id;
};

static bool vccci_net_ready(struct vccci *md)
{
	return READ_ONCE(md->state) == VCCCI_READY;
}

/* A link has carrier while the modem runs. Whether it carries a bearer only the AT side knows. */
static void vccci_net_set_carrier(struct vccci *md, struct net_device *dev)
{
	if (vccci_net_ready(md))
		netif_carrier_on(dev);
	else
		netif_carrier_off(dev);
}

static int vccci_ndo_init(struct net_device *dev)
{
	struct vccci_netdev *priv = wwan_netdev_drvpriv(dev);
	struct vccci *md = priv->md;

	if (rtnl_dereference(md->links[priv->if_id]))
		return -EBUSY;
	rcu_assign_pointer(md->links[priv->if_id], dev);
	smp_mb();	/* vccci_net_state() finds the link, or this reads the new state */
	vccci_net_set_carrier(md, dev);
	return 0;
}

static void vccci_ndo_uninit(struct net_device *dev)
{
	struct vccci_netdev *priv = wwan_netdev_drvpriv(dev);

	/* the core waits for readers before it frees the device */
	RCU_INIT_POINTER(priv->md->links[priv->if_id], NULL);
}

static int vccci_ndo_open(struct net_device *dev)
{
	netif_start_queue(dev);
	return 0;
}

static int vccci_ndo_stop(struct net_device *dev)
{
	netif_stop_queue(dev);
	return 0;
}

static netdev_tx_t vccci_ndo_start_xmit(struct sk_buff *skb, struct net_device *dev)
{
	struct vccci_netdev *priv = wwan_netdev_drvpriv(dev);
	/*
	 * port_cfg.c: ccmni0, 1 and 7 send on queue 0, the others on queue 2. The stock driver moves pure TCP
	 * ACKs to queue 1; that one takes small packets only, so it is left alone here.
	 */
	unsigned int q = priv->if_id < 2 || priv->if_id == 7 ? 0 : 2;
	unsigned int len = skb->len;
	int ret;

	if (!vccci_net_ready(priv->md) || !len || len > VCCCI_NET_MTU ||
	    (skb->protocol != htons(ETH_P_IP) && skb->protocol != htons(ETH_P_IPV6)))
		goto drop;
	ret = vccci_cldma_tx(priv->md, q, priv->if_id, skb);
	if (ret == -EBUSY)
		return NETDEV_TX_BUSY;
	if (ret)
		goto drop;
	dev_sw_netstats_tx_add(dev, 1, len);
	return NETDEV_TX_OK;
drop:
	DEV_STATS_INC(dev, tx_dropped);
	dev_kfree_skb_any(skb);
	return NETDEV_TX_OK;
}

static const struct net_device_ops vccci_netdev_ops = {
	.ndo_init = vccci_ndo_init,
	.ndo_uninit = vccci_ndo_uninit,
	.ndo_open = vccci_ndo_open,
	.ndo_stop = vccci_ndo_stop,
	.ndo_start_xmit = vccci_ndo_start_xmit,
};

static void vccci_net_setup(struct net_device *dev)
{
	dev->netdev_ops = &vccci_netdev_ops;
	dev->type = ARPHRD_RAWIP;
	dev->hard_header_len = 0;
	dev->addr_len = 0;
	dev->flags = IFF_POINTOPOINT | IFF_NOARP;
	dev->mtu = VCCCI_NET_MTU;
	dev->min_mtu = 68;
	dev->max_mtu = VCCCI_NET_MTU;
	dev->tx_queue_len = 1000;
	dev->pcpu_stat_type = NETDEV_PCPU_STAT_TSTATS;
	dev->needs_free_netdev = true;
}

static int vccci_net_newlink(void *ctxt, struct net_device *dev, u32 if_id,
			     struct netlink_ext_ack *extack)
{
	struct vccci_netdev *priv = wwan_netdev_drvpriv(dev);

	if (if_id >= VCCCI_MAX_LINKS) {
		NL_SET_ERR_MSG(extack, "vortex-ccci supports link ids 0-7");
		return -EINVAL;
	}
	priv->md = ctxt;
	priv->if_id = if_id;
	return register_netdevice(dev);
}

static void vccci_net_dellink(void *ctxt, struct net_device *dev,
			      struct list_head *head)
{
	unregister_netdevice_queue(dev, head);
}

static const struct wwan_ops vccci_wwan_ops = {
	.priv_size = sizeof(struct vccci_netdev),
	.setup = vccci_net_setup,
	.newlink = vccci_net_newlink,
	.dellink = vccci_net_dellink,
};

int vccci_net_init(struct vccci *md)
{
	int ret;

	ret = wwan_register_ops(md->dev, &vccci_wwan_ops, md, 0);
	if (ret)
		return ret;
	md->wwan_ops_registered = true;
	return 0;
}

void vccci_net_exit(struct vccci *md)
{
	if (md->wwan_ops_registered)
		wwan_unregister_ops(md->dev);
	md->wwan_ops_registered = false;
}

/* The modem's state changed. */
void vccci_net_state(struct vccci *md)
{
	struct net_device *dev;
	unsigned int i;

	smp_mb();	/* pairs with vccci_ndo_init() */
	rcu_read_lock();
	for (i = 0; i < VCCCI_MAX_LINKS; i++) {
		dev = rcu_dereference(md->links[i]);
		if (dev)
			vccci_net_set_carrier(md, dev);
	}
	rcu_read_unlock();
}

/* A TX ring has room again. */
void vccci_net_wake(struct vccci *md)
{
	struct net_device *dev;
	unsigned int i;

	rcu_read_lock();
	for (i = 0; i < VCCCI_MAX_LINKS; i++) {
		dev = rcu_dereference(md->links[i]);
		if (dev && netif_running(dev) && netif_queue_stopped(dev))
			netif_wake_queue(dev);
	}
	rcu_read_unlock();
}

/* A packet from the CLDMA RX ring, starting with its lhif_header. Process context. */
void vccci_net_rx(struct vccci *md, const void *data, unsigned int len)
{
	const u8 *p = data;
	struct net_device *dev;
	struct sk_buff *skb;
	unsigned int link;
	__be16 proto;

	if (len <= LHIF_HEADER_LEN)
		return;
	link = LHIF_NETIF(p[3]);
	p += LHIF_HEADER_LEN;
	len -= LHIF_HEADER_LEN;
	if (link >= VCCCI_MAX_LINKS) {
		dev_info_ratelimited(md->dev, "packet on link %u, which this driver does not have\n", link);
		return;
	}

	rcu_read_lock();
	dev = rcu_dereference(md->links[link]);
	if (!dev || !netif_running(dev)) {
		dev_info_ratelimited(md->dev, "packet on link %u, which is %s\n", link, dev ? "down" : "not made");
		goto out;
	}
	switch (p[0] >> 4) {
	case 4:
		proto = htons(ETH_P_IP);
		break;
	case 6:
		proto = htons(ETH_P_IPV6);
		break;
	default:
		DEV_STATS_INC(dev, rx_errors);
		goto out;
	}
	skb = netdev_alloc_skb(dev, len);
	if (!skb) {
		DEV_STATS_INC(dev, rx_dropped);
		goto out;
	}
	skb_put_data(skb, p, len);
	skb->protocol = proto;
	skb_reset_mac_header(skb);
	skb_reset_network_header(skb);
	dev_sw_netstats_rx_add(dev, len);
	netif_rx(skb);
out:
	rcu_read_unlock();
}
