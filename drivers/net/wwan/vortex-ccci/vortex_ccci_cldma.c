// SPDX-License-Identifier: GPL-2.0-only
/*
 * vortex-ccci: CLDMA engine (Gen93, MT6739).
 *
 * On MD_GENERATION 6293 the CLDMA carries only the network queues (MD1_NET_HIF, eccci/inc/ccci_hif.h): 4 TX
 * queues and 1 RX queue, 16-byte GPD descriptors with 32-bit pointers plus 4 MSB bits, and an lhif_header in
 * front of every received packet. The stock driver resets and starts it at every modem boot
 * (ccci_md_hif_start stages 1 and 2 in modem_sys1.c) even before any ccmni link is up, and restarts it during
 * the exception handshake. This file does the same. RX buffers are coherent memory, always armed, and each
 * packet is copied into an skb. TX packets are mapped in place; the TX queues start with the first packet.
 *
 * Sources: eccci/hif/ccci_hif_cldma.c (cldma_reset, cldma_start, cldma_stop, md_cldma_clear,
 * cldma_rx_ring_init, cldma_irq_work_cb, cldma_gpd_rx_collect, cldma_gpd_handle_tx_request,
 * cldma_gpd_tx_collect, md_cd_send_skb), eccci/mt6739/cldma_reg.h, eccci/mt6739/md_sys1_platform.c
 * (md_cldma_hw_reset).
 */
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/netdevice.h>
#include <linux/regmap.h>

#include "vortex_ccci.h"

/* infracfg_ao */
#define INFRA_RST0_REG_AO	0x140
#define INFRA_RST1_REG_AO	0x144
#define CLDMA_AO_RST_MASK	BIT(6)
#define INFRA_RST0_REG_PD	0x150
#define INFRA_RST1_REG_PD	0x154
#define CLDMA_PD_RST_MASK	BIT(2)
#define INFRA_CLDMA_CTRL_REG	0xc00
#define CLDMA_IP_BUSY_MASK	BIT(1)

/* AO block (0x10014000) */
#define CLDMA_AP_UL_START_ADDR_BK(i)	(0x0004 + 4 * (i))
#define CLDMA_AP_UL_START_ADDR_BK_4MSB	0x0014
#define CLDMA_AP_SO_CFG			0x0400
#define CLDMA_AP_SO_START_ADDR_0	0x0404
#define CLDMA_AP_SO_CURRENT_ADDR_0	0x0408
#define CLDMA_AP_SO_START_ADDR_4MSB	0x040c
#define CLDMA_AP_SO_STATUS		0x0414
#define CLDMA_AP_DL_MTU_SIZE		0x0418
#define CLDMA_AP_L2RIMR0		0x0800
#define CLDMA_AP_L2RIMCR0		0x0804
#define CLDMA_AP_L2RIMSR0		0x0808

/* PDN block (0x1021b000) */
#define CLDMA_AP_UL_START_ADDR(i)	(0x0000 + 4 * (i))
#define CLDMA_AP_UL_START_ADDR_4MSB	0x0010
#define CLDMA_AP_UL_STATUS		0x0028
#define CLDMA_AP_UL_START_CMD		0x0030
#define CLDMA_AP_UL_RESUME_CMD		0x0034
#define CLDMA_AP_UL_STOP_CMD		0x0038
#define CLDMA_AP_SO_ERROR		0x0400
#define CLDMA_AP_SO_START_CMD		0x0404
#define CLDMA_AP_SO_RESUME_CMD		0x0408
#define CLDMA_AP_SO_STOP_CMD		0x040c
#define CLDMA_AP_L2TISAR0		0x0800
#define CLDMA_AP_L2TIMR0		0x0804
#define CLDMA_AP_L2TIMCR0		0x0808
#define CLDMA_AP_L2TIMSR0		0x080c
#define CLDMA_AP_L3TISAR0		0x0810
#define CLDMA_AP_L3TISAR1		0x0814
#define CLDMA_AP_L3TIMCR0		0x0820
#define CLDMA_AP_L3TIMCR1		0x0824
#define CLDMA_AP_L3TIMSR0		0x0828
#define CLDMA_AP_L3TIMSR1		0x082c
#define CLDMA_AP_L2RISAR0		0x0830
#define CLDMA_AP_L3RISAR0		0x0838
#define CLDMA_AP_L3RISAR1		0x083c
#define CLDMA_AP_L3RIMCR0		0x0848
#define CLDMA_AP_L3RIMCR1		0x084c
#define CLDMA_AP_L3RIMSR0		0x0850
#define CLDMA_AP_L3RIMSR1		0x0854
#define CLDMA_AP_CLDMA_IP_BUSY		0x0860

#define CLDMA_RX_INT_DONE		0x1
#define CLDMA_RX_INT_QUEUE_EMPTY	0x2
#define CLDMA_RX_INT_ERROR		0x4
#define CLDMA_RX_INTS	(CLDMA_RX_INT_DONE | CLDMA_RX_INT_QUEUE_EMPTY | CLDMA_RX_INT_ERROR)
/* one bit per TX queue in each group */
#define CLDMA_TX_INT_DONE		0x00f
#define CLDMA_TX_INT_QUEUE_EMPTY	0x0f0
#define CLDMA_TX_INT_ERROR		0xf00
#define CLDMA_BM_ALL_QUEUE		0x0f

#define CLDMA_MTU	3584	/* SKB_4K = CCCI_MTU + 128, mt6739/ccci_config.h */
#define CLDMA_RX_GPDS	64

#define GPD_HWO		BIT(0)
#define GPD_IOC		BIT(7)

struct cldma_tgpd {
	u8 gpd_flags;
	u8 non_used;
	u8 msb;		/* [3:0] data pointer bits 35:32, [7:4] next pointer bits 35:32 */
	u8 netif;
	__le32 next_gpd_ptr;
	__le32 data_buff_bd_ptr;
	__le16 data_buff_len;
	__le16 psn;
} __packed;

struct cldma_rgpd {
	u8 gpd_flags;
	u8 non_used;
	__le16 data_allow_len;
	__le32 next_gpd_ptr;
	__le32 data_buff_bd_ptr;
	__le16 data_buff_len;
	u8 msb;
	u8 non_used2;
} __packed;

static_assert(sizeof(struct cldma_tgpd) == 16);
static_assert(sizeof(struct cldma_rgpd) == 16);

/* 6293 interleaves the per-queue status bits one byte apart (cldma_reg_bit_gather) */
static u32 cldma_gather(u32 s)
{
	u32 g = 0, i;

	for (i = 0; s; i++, s >>= 8)
		g |= (s & 1) << i;
	return g;
}

static u32 cldma_scatter(u32 g)
{
	u32 s = 0, i;

	for (i = 0; i < 4; i++)
		s |= ((g >> i) & 1) << (8 * i);
	return s;
}

static void cldma_ao_misc_write(struct vccci *md, u32 reg, u32 val)
{
	/* cldma_write32_ao_misc(): the mask set/clear pair are plain registers on 6293, keep them complementary */
	u32 other = reg == CLDMA_AP_L2RIMSR0 ? CLDMA_AP_L2RIMCR0 : CLDMA_AP_L2RIMSR0;

	writel(readl(md->cldma_ao + other) & ~val, md->cldma_ao + other);
	writel(val, md->cldma_ao + reg);
}

static void cldma_set_msb(void __iomem *base, u32 reg, unsigned int idx, dma_addr_t a)
{
	u32 v = readl(base + reg);

	v &= ~(0xf << (idx * 4));
	v |= (upper_32_bits(a) & 0xf) << (idx * 4);
	writel(v, base + reg);
}

/* md_cldma_hw_reset(): reset both power domains of the engine, keep its IP-busy wakeup masked */
void vccci_cldma_hw_reset(struct vccci *md)
{
	regmap_write(md->infracfg, INFRA_RST0_REG_AO, CLDMA_AO_RST_MASK);
	regmap_write(md->infracfg, INFRA_RST1_REG_AO, CLDMA_AO_RST_MASK);
	regmap_write(md->infracfg, INFRA_RST0_REG_PD, CLDMA_PD_RST_MASK);
	regmap_write(md->infracfg, INFRA_RST1_REG_PD, CLDMA_PD_RST_MASK);
	regmap_set_bits(md->infracfg, INFRA_CLDMA_CTRL_REG, CLDMA_IP_BUSY_MASK);
}

/* The engine holds "busy" until it is written back. */
static void cldma_clear_busy(struct vccci *md)
{
	writel(readl(md->cldma_pdn + CLDMA_AP_CLDMA_IP_BUSY), md->cldma_pdn + CLDMA_AP_CLDMA_IP_BUSY);
}

/* Free the oldest packet of a TX ring. */
static void cldma_tx_release(struct vccci *md, unsigned int q)
{
	struct vccci_cldma *c = &md->cldma;
	struct vccci_tx_slot *s = &c->tx_slot[q][c->tx_cons[q] % VCCCI_TX_GPDS];

	dma_unmap_single(md->dev, s->dma, s->skb->len, DMA_TO_DEVICE);
	dev_consume_skb_any(s->skb);
	s->skb = NULL;
	c->tx_cons[q]++;
}

/* A queue that ran out of descriptors stops; new ones need a resume. */
static void cldma_tx_resume(struct vccci *md, unsigned int q)
{
	if (!(readl(md->cldma_pdn + CLDMA_AP_UL_STATUS) & BIT(q))) {
		writel(BIT(q), md->cldma_pdn + CLDMA_AP_UL_RESUME_CMD);
		readl(md->cldma_pdn + CLDMA_AP_UL_RESUME_CMD);
	}
}

/* Put every descriptor back to its power-on state: RX armed (HWO), TX owned by software. */
static void cldma_rings_reset(struct vccci_cldma *c)
{
	unsigned int i, q;

	for (i = 0; i < CLDMA_RX_GPDS; i++) {
		struct cldma_rgpd *g = &c->rgpd[i];
		dma_addr_t next = c->rgpd_dma + ((i + 1) % CLDMA_RX_GPDS) * sizeof(*g);
		dma_addr_t buf = c->rx_buf_dma + i * CLDMA_MTU;

		memset(g, 0, sizeof(*g));
		g->next_gpd_ptr = cpu_to_le32(lower_32_bits(next));
		g->data_buff_bd_ptr = cpu_to_le32(lower_32_bits(buf));
		g->msb = (upper_32_bits(buf) & 0xf) | ((upper_32_bits(next) & 0xf) << 4);
		g->data_allow_len = cpu_to_le16(CLDMA_MTU);
	}
	for (q = 0; q < VCCCI_CLDMA_TXQ; q++) {
		for (i = 0; i < VCCCI_TX_GPDS; i++) {
			struct cldma_tgpd *g = &c->tgpd[q][i];
			dma_addr_t next = c->tgpd_dma[q] + ((i + 1) % VCCCI_TX_GPDS) * sizeof(*g);

			memset(g, 0, sizeof(*g));
			g->gpd_flags = GPD_IOC;
			g->next_gpd_ptr = cpu_to_le32(lower_32_bits(next));
			g->msb = (upper_32_bits(next) & 0xf) << 4;
		}
		c->tx_prod[q] = 0;
		c->tx_cons[q] = 0;
	}
	c->tx_started = false;
	/* HWO last, after the rest of each RX descriptor is visible to the engine */
	dma_wmb();
	for (i = 0; i < CLDMA_RX_GPDS; i++)
		c->rgpd[i].gpd_flags = GPD_IOC | GPD_HWO;
	c->rx_next = 0;
	wmb();
}

/* cldma_reset() + cldma_start() for 6293 */
void vccci_cldma_start(struct vccci *md)
{
	struct vccci_cldma *c = &md->cldma;
	unsigned long flags;
	unsigned int q;

	vccci_cldma_stop(md);	/* a second start must not lose the packets of the first */
	cldma_rings_reset(c);

	writel(CLDMA_MTU, md->cldma_ao + CLDMA_AP_DL_MTU_SIZE);
	writel(readl(md->cldma_ao + CLDMA_AP_SO_CFG) | 0x1, md->cldma_ao + CLDMA_AP_SO_CFG);

	for (q = 0; q < VCCCI_CLDMA_TXQ; q++) {
		dma_addr_t a = c->tgpd_dma[q];

		writel(lower_32_bits(a), md->cldma_pdn + CLDMA_AP_UL_START_ADDR(q));
		cldma_set_msb(md->cldma_pdn, CLDMA_AP_UL_START_ADDR_4MSB, q, a);
		writel(lower_32_bits(a), md->cldma_ao + CLDMA_AP_UL_START_ADDR_BK(q));
		cldma_set_msb(md->cldma_ao, CLDMA_AP_UL_START_ADDR_BK_4MSB, q, a);
	}
	writel(lower_32_bits(c->rgpd_dma), md->cldma_ao + CLDMA_AP_SO_START_ADDR_0);
	cldma_set_msb(md->cldma_ao, CLDMA_AP_SO_START_ADDR_4MSB, 0, c->rgpd_dma);
	wmb();

	spin_lock_irqsave(&c->lock, flags);
	/* start RX; TX queues start when there is something to send */
	writel(CLDMA_BM_ALL_QUEUE, md->cldma_pdn + CLDMA_AP_SO_START_CMD);
	readl(md->cldma_pdn + CLDMA_AP_SO_START_CMD);

	writel(CLDMA_TX_INT_DONE | CLDMA_TX_INT_QUEUE_EMPTY | CLDMA_TX_INT_ERROR,
	       md->cldma_pdn + CLDMA_AP_L2TIMCR0);
	writel(~0u, md->cldma_pdn + CLDMA_AP_L3TIMCR0);
	writel(~0u, md->cldma_pdn + CLDMA_AP_L3TIMCR1);
	cldma_ao_misc_write(md, CLDMA_AP_L2RIMCR0, CLDMA_RX_INTS);
	writel(~0u, md->cldma_pdn + CLDMA_AP_L3RIMCR0);
	writel(~0u, md->cldma_pdn + CLDMA_AP_L3RIMCR1);
	c->started = true;
	spin_unlock_irqrestore(&c->lock, flags);
}

/*
 * cldma_stop() and md_cldma_hw_reset(): stop both directions, mask everything, reset the engine. 6293 does not
 * report the end of a stop, so the reset is what guarantees that the engine reads no packet that is freed here.
 * Sleeps.
 */
void vccci_cldma_stop(struct vccci *md)
{
	struct vccci_cldma *c = &md->cldma;
	unsigned long flags;
	unsigned int q;

	spin_lock_irqsave(&c->lock, flags);
	if (!c->started) {
		spin_unlock_irqrestore(&c->lock, flags);
		return;
	}
	c->started = false;
	writel(CLDMA_BM_ALL_QUEUE, md->cldma_pdn + CLDMA_AP_UL_STOP_CMD);
	writel(CLDMA_BM_ALL_QUEUE, md->cldma_pdn + CLDMA_AP_SO_STOP_CMD);
	cldma_ao_misc_write(md, CLDMA_AP_L2RIMSR0, CLDMA_RX_INTS);
	writel(~0u, md->cldma_pdn + CLDMA_AP_L2TIMSR0);
	writel(~0u, md->cldma_pdn + CLDMA_AP_L3RIMSR0);
	writel(~0u, md->cldma_pdn + CLDMA_AP_L3RIMSR1);
	writel(~0u, md->cldma_pdn + CLDMA_AP_L3TIMSR0);
	writel(~0u, md->cldma_pdn + CLDMA_AP_L3TIMSR1);
	/* clear what is pending */
	writel(~0u, md->cldma_pdn + CLDMA_AP_L2TISAR0);
	writel(~0u, md->cldma_pdn + CLDMA_AP_L2RISAR0);
	writel(~0u, md->cldma_pdn + CLDMA_AP_L3TISAR0);
	writel(~0u, md->cldma_pdn + CLDMA_AP_L3TISAR1);
	writel(~0u, md->cldma_pdn + CLDMA_AP_L3RISAR0);
	writel(~0u, md->cldma_pdn + CLDMA_AP_L3RISAR1);
	spin_unlock_irqrestore(&c->lock, flags);

	/* from here on nothing queues a work, unmasks an interrupt or adds a packet: all of them check "started" */
	synchronize_irq(md->irq_cldma);
	cancel_work_sync(&c->rx_work);
	cancel_work_sync(&c->tx_work);
	vccci_cldma_hw_reset(md);
	for (q = 0; q < VCCCI_CLDMA_TXQ; q++)
		while (c->tx_cons[q] != c->tx_prod[q])
			cldma_tx_release(md, q);
	vccci_net_wake(md);	/* a queue stopped on a full ring would stay stopped */
}

/* Hand one packet to the engine. 0: taken; -EBUSY: ring full, the link's queue is stopped; else not sendable. */
int vccci_cldma_tx(struct vccci *md, unsigned int q, u8 netif, struct sk_buff *skb)
{
	struct vccci_cldma *c = &md->cldma;
	struct net_device *dev = skb->dev;
	unsigned int len = skb->len;
	struct cldma_tgpd *g;
	unsigned long flags;
	unsigned int slot;
	dma_addr_t a;
	int ret = 0;

	a = dma_map_single(md->dev, skb->data, len, DMA_TO_DEVICE);
	if (dma_mapping_error(md->dev, a))
		return -ENOMEM;

	spin_lock_irqsave(&c->lock, flags);
	if (!c->started) {
		ret = -ENODEV;
		goto out;
	}
	if (c->tx_prod[q] - c->tx_cons[q] == VCCCI_TX_GPDS) {
		netif_stop_queue(dev);
		ret = -EBUSY;
		goto out;
	}
	slot = c->tx_prod[q]++ % VCCCI_TX_GPDS;
	c->tx_slot[q][slot].skb = skb;
	c->tx_slot[q][slot].dma = a;
	c->tx_pkts++;
	c->tx_bytes += len;

	g = &c->tgpd[q][slot];
	g->data_buff_bd_ptr = cpu_to_le32(lower_32_bits(a));
	g->msb = (g->msb & 0xf0) | (upper_32_bits(a) & 0xf);
	g->data_buff_len = cpu_to_le16(len);
	g->netif = netif;
	g->non_used = 1;	/* as the stock driver marks a filled descriptor */
	dma_wmb();
	WRITE_ONCE(g->gpd_flags, GPD_IOC | GPD_HWO);
	wmb();

	if (!c->tx_started) {
		writel(CLDMA_BM_ALL_QUEUE, md->cldma_pdn + CLDMA_AP_UL_START_CMD);
		readl(md->cldma_pdn + CLDMA_AP_UL_START_CMD);
		c->tx_started = true;
	}
	cldma_tx_resume(md, q);
	if (c->tx_prod[q] - c->tx_cons[q] == VCCCI_TX_GPDS)
		netif_stop_queue(dev);
out:
	spin_unlock_irqrestore(&c->lock, flags);
	if (ret)
		dma_unmap_single(md->dev, a, len, DMA_TO_DEVICE);
	return ret;
}

/* Release what the engine has sent. */
static void cldma_tx_work(struct work_struct *work)
{
	struct vccci *md = container_of(work, struct vccci, cldma.tx_work);
	struct vccci_cldma *c = &md->cldma;
	bool pending = false, wake = false;
	unsigned long flags;
	unsigned int q;

	spin_lock_irqsave(&c->lock, flags);
	if (!c->started)
		goto out;
	for (q = 0; q < VCCCI_CLDMA_TXQ; q++) {
		unsigned int first = c->tx_cons[q];

		while (c->tx_cons[q] != c->tx_prod[q]) {
			struct cldma_tgpd *g = &c->tgpd[q][c->tx_cons[q] % VCCCI_TX_GPDS];

			if (READ_ONCE(g->gpd_flags) & GPD_HWO)
				break;
			dma_rmb();
			cldma_tx_release(md, q);
		}
		if (c->tx_cons[q] != c->tx_prod[q]) {
			pending = true;
			cldma_tx_resume(md, q);
		}
		if (c->tx_cons[q] != first &&
		    c->tx_prod[q] - c->tx_cons[q] <= VCCCI_TX_GPDS * 3 / 4)
			wake = true;
	}
	/* nothing left to send: let the engine drop its busy state, which holds the SoC awake */
	if (!pending && !(readl(md->cldma_pdn + CLDMA_AP_UL_STATUS) & CLDMA_BM_ALL_QUEUE))
		cldma_clear_busy(md);
	writel(CLDMA_TX_INT_DONE | CLDMA_TX_INT_QUEUE_EMPTY, md->cldma_pdn + CLDMA_AP_L2TIMCR0);
out:
	spin_unlock_irqrestore(&c->lock, flags);
	if (wake)
		vccci_net_wake(md);
}

/* Collect finished RX descriptors, hand each packet on, re-arm the descriptor. */
static void cldma_rx_work(struct work_struct *work)
{
	struct vccci *md = container_of(work, struct vccci, cldma.rx_work);
	struct vccci_cldma *c = &md->cldma;
	unsigned int budget = CLDMA_RX_GPDS;
	unsigned long flags;

	while (budget--) {
		struct cldma_rgpd *g = &c->rgpd[c->rx_next];
		const u8 *data = c->rx_buf + c->rx_next * CLDMA_MTU;
		u16 len;

		if (READ_ONCE(g->gpd_flags) & GPD_HWO)
			break;
		dma_rmb();
		len = min_t(u16, le16_to_cpu(g->data_buff_len), CLDMA_MTU);
		c->rx_pkts++;
		c->rx_bytes += len;
		memcpy(c->last_head, data, min_t(u16, len, sizeof(c->last_head)));
		c->last_len = len;
		vccci_net_rx(md, data, len);

		g->data_buff_len = 0;
		dma_wmb();
		WRITE_ONCE(g->gpd_flags, GPD_IOC | GPD_HWO);
		c->rx_next = (c->rx_next + 1) % CLDMA_RX_GPDS;
	}
	wmb();
	spin_lock_irqsave(&c->lock, flags);
	if (c->started) {
		if (!(readl(md->cldma_ao + CLDMA_AP_SO_STATUS) & 0x1))
			writel(0x1, md->cldma_pdn + CLDMA_AP_SO_RESUME_CMD);
		cldma_ao_misc_write(md, CLDMA_AP_L2RIMCR0, CLDMA_RX_INTS);
	}
	spin_unlock_irqrestore(&c->lock, flags);
}

static irqreturn_t cldma_isr(int irq, void *data)
{
	struct vccci *md = data;
	struct vccci_cldma *c = &md->cldma;
	unsigned long flags;
	u32 tx, rx;

	atomic_inc(&c->irqs);
	spin_lock_irqsave(&c->lock, flags);
	if (!c->started)
		goto out;
	/*
	 * Acknowledge only what is not masked. A masked bit belongs to a work that is running: it must stay
	 * pending, or a packet that ends just after the work's last look at the ring would go unnoticed.
	 */
	c->last_tisar = readl(md->cldma_pdn + CLDMA_AP_L2TISAR0);
	c->last_risar = readl(md->cldma_pdn + CLDMA_AP_L2RISAR0);
	tx = c->last_tisar & ~readl(md->cldma_pdn + CLDMA_AP_L2TIMR0);
	rx = cldma_gather(c->last_risar) & ~readl(md->cldma_ao + CLDMA_AP_L2RIMR0);
	if (tx)
		writel(tx, md->cldma_pdn + CLDMA_AP_L2TISAR0);
	if (rx) {
		writel(cldma_scatter(rx), md->cldma_pdn + CLDMA_AP_L2RISAR0);
		cldma_clear_busy(md);
	}
	if (tx & CLDMA_TX_INT_ERROR) {
		/* reported once per start of the engine: left unmasked it could come back without end */
		writel(CLDMA_TX_INT_ERROR, md->cldma_pdn + CLDMA_AP_L2TIMSR0);
		c->tx_errors++;
		c->last_l3tisar[0] = readl(md->cldma_pdn + CLDMA_AP_L3TISAR0);
		c->last_l3tisar[1] = readl(md->cldma_pdn + CLDMA_AP_L3TISAR1);
		writel(c->last_l3tisar[0], md->cldma_pdn + CLDMA_AP_L3TISAR0);
		writel(c->last_l3tisar[1], md->cldma_pdn + CLDMA_AP_L3TISAR1);
		dev_err(md->dev, "CLDMA TX error %08x (L3 %08x %08x)\n", tx, c->last_l3tisar[0],
			c->last_l3tisar[1]);
	}
	if (tx & (CLDMA_TX_INT_DONE | CLDMA_TX_INT_QUEUE_EMPTY)) {
		/* masked until the work has released the packets */
		writel(CLDMA_TX_INT_DONE | CLDMA_TX_INT_QUEUE_EMPTY, md->cldma_pdn + CLDMA_AP_L2TIMSR0);
		queue_work(system_highpri_wq, &c->tx_work);
	}
	if (rx & CLDMA_RX_INT_ERROR) {
		c->rx_errors++;
		c->last_l3risar = readl(md->cldma_pdn + CLDMA_AP_L3RISAR0);
		writel(c->last_l3risar, md->cldma_pdn + CLDMA_AP_L3RISAR0);
	}
	if (rx & (CLDMA_RX_INT_DONE | CLDMA_RX_INT_QUEUE_EMPTY)) {
		/* masked until the work has drained the ring */
		cldma_ao_misc_write(md, CLDMA_AP_L2RIMSR0, CLDMA_RX_INTS);
		queue_work(system_highpri_wq, &c->rx_work);
	}
out:
	spin_unlock_irqrestore(&c->lock, flags);
	return IRQ_HANDLED;
}

int vccci_cldma_init(struct vccci *md)
{
	struct vccci_cldma *c = &md->cldma;
	unsigned int q;
	int ret;

	spin_lock_init(&c->lock);
	/* 32-bit pointers plus 4 MSB bits: the engine reaches 36 bits */
	ret = dma_set_mask_and_coherent(md->dev, DMA_BIT_MASK(36));
	if (ret)
		return ret;
	c->rgpd = dmam_alloc_coherent(md->dev, CLDMA_RX_GPDS * sizeof(*c->rgpd), &c->rgpd_dma, GFP_KERNEL);
	c->rx_buf = dmam_alloc_coherent(md->dev, CLDMA_RX_GPDS * CLDMA_MTU, &c->rx_buf_dma, GFP_KERNEL);
	if (!c->rgpd || !c->rx_buf)
		return -ENOMEM;
	for (q = 0; q < VCCCI_CLDMA_TXQ; q++) {
		c->tgpd[q] = dmam_alloc_coherent(md->dev, VCCCI_TX_GPDS * sizeof(*c->tgpd[q]),
						 &c->tgpd_dma[q], GFP_KERNEL);
		c->tx_slot[q] = devm_kcalloc(md->dev, VCCCI_TX_GPDS, sizeof(*c->tx_slot[q]), GFP_KERNEL);
		if (!c->tgpd[q] || !c->tx_slot[q])
			return -ENOMEM;
	}
	INIT_WORK(&c->rx_work, cldma_rx_work);
	INIT_WORK(&c->tx_work, cldma_tx_work);
	return devm_request_irq(md->dev, md->irq_cldma, cldma_isr, IRQF_NO_AUTOEN, "vortex-ccci-cldma", md);
}

/* debugfs */
void vccci_cldma_dump(struct vccci *md, struct seq_file *m, bool powered)
{
	struct vccci_cldma *c = &md->cldma;

	seq_printf(m, "cldma %s irqs %d rx pkts %u bytes %llu errors %u (L3 %08x) next %u\n",
		   c->started ? "started" : "stopped", atomic_read(&c->irqs), c->rx_pkts,
		   c->rx_bytes, c->rx_errors, c->last_l3risar, c->rx_next);
	seq_printf(m, "cldma tx pkts %u bytes %llu errors %u (L3 %08x %08x) in flight %u %u %u %u\n",
		   c->tx_pkts, c->tx_bytes, c->tx_errors, c->last_l3tisar[0], c->last_l3tisar[1],
		   c->tx_prod[0] - c->tx_cons[0], c->tx_prod[1] - c->tx_cons[1],
		   c->tx_prod[2] - c->tx_cons[2], c->tx_prod[3] - c->tx_cons[3]);
	seq_printf(m, "cldma last L2TISAR %08x L2RISAR %08x, last packet %u bytes: %*ph\n",
		   c->last_tisar, c->last_risar, c->last_len,
		   (int)min_t(u32, c->last_len, sizeof(c->last_head)), c->last_head);
	if (powered)
		seq_printf(m, "cldma SO_CFG %08x SO_STATUS %08x SO_START %08x SO_CUR %08x L2RIMR %08x SO_ERROR %08x UL_STATUS %08x\n",
			   readl(md->cldma_ao + CLDMA_AP_SO_CFG), readl(md->cldma_ao + CLDMA_AP_SO_STATUS),
			   readl(md->cldma_ao + CLDMA_AP_SO_START_ADDR_0),
			   readl(md->cldma_ao + CLDMA_AP_SO_CURRENT_ADDR_0),
			   readl(md->cldma_ao + CLDMA_AP_L2RIMR0), readl(md->cldma_pdn + CLDMA_AP_SO_ERROR),
			   readl(md->cldma_pdn + CLDMA_AP_UL_STATUS));
}
