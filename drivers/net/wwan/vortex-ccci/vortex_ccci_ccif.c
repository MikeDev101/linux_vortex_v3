// SPDX-License-Identifier: GPL-2.0-only
/*
 * vortex-ccci: CCIF mailbox and the shared-memory ring queues.
 *
 * On MT6739 with a Gen93 modem every "normal" CCCI port (control, system,
 * AT, filesystem, RPC, IMS) travels over eight ring buffers in the CCISM_MCU
 * share memory region. The AP writes a packet into a queue's TX ring and
 * raises CCIF channel H2D_RINGQ0 + q; the modem raises D2H_RINGQ0 + q after
 * writing into the RX ring. Network data (ccmni) goes over CLDMA instead,
 * see vortex_ccci_net.c.
 *
 * Mirrors eccci/hif/ccci_hif_ccif.c and eccci/hif/ccci_ringbuf.c.
 */
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/regmap.h>
#include <linux/skbuff.h>

#include "vortex_ccci.h"

/* Gen93 sizes, ccci_hif_ccif.c "#else" branch of MD_GENERATION >= 6295. */
static const u32 rx_queue_size[VCCCI_QUEUE_NUM] = {
	80 * 1024, 80 * 1024, 40 * 1024, 80 * 1024,
	20 * 1024, 20 * 1024, 64 * 1024, 0,
};

static const u32 tx_queue_size[VCCCI_QUEUE_NUM] = {
	128 * 1024, 40 * 1024, 8 * 1024, 40 * 1024,
	20 * 1024, 20 * 1024, 64 * 1024, 0,
};

#define INFRA_RST0	0x150
#define INFRA_RST1	0x154
#define INFRA_CCIF0_RST	BIT(8)

void __iomem *vccci_ccif_sram(struct vccci *md)
{
	return md->ap_ccif + APCCIF_CHDATA;
}

/* ccci_reset_ccif_hw(): clears busy/wch/irq, then both SRAM windows. */
void vccci_ccif_reset_hw(struct vccci *md)
{
	unsigned int i;

	regmap_write(md->infracfg, INFRA_RST0, INFRA_CCIF0_RST);
	regmap_write(md->infracfg, INFRA_RST1, INFRA_CCIF0_RST);

	for (i = 0; i < CCIF_SRAM_SIZE; i += 4) {
		writel(0, md->ap_ccif + APCCIF_CHDATA + i);
		writel(0, md->md_ccif + APCCIF_CHDATA + i);
	}
}

int vccci_ccif_kick(struct vccci *md, unsigned int channel)
{
	u32 busy = readl(md->ap_ccif + APCCIF_BUSY);

	if (busy & BIT(channel)) {
		/* The modem has not consumed the previous kick yet; it will
		 * see the new ring contents when it does. */
		return -EBUSY;
	}
	writel(BIT(channel), md->ap_ccif + APCCIF_BUSY);
	writel(channel, md->ap_ccif + APCCIF_TCHNUM);
	return 0;
}

/* ---------------------------------------------------------------------- */
/* ring buffer helpers: byte copies with wrap-around, like CCIF_RBF_READ/WRITE */

static void rb_copy_from(void *dst, const u8 __iomem *buf, u32 pos, u32 len,
			 u32 buflen)
{
	u32 first = min(len, buflen - pos);

	memcpy_fromio(dst, buf + pos, first);
	if (len > first)
		memcpy_fromio((u8 *)dst + first, buf, len - first);
}

static void rb_copy_to(u8 __iomem *buf, u32 pos, const void *src, u32 len,
		       u32 buflen)
{
	u32 first = min(len, buflen - pos);

	memcpy_toio(buf + pos, src, first);
	if (len > first)
		memcpy_toio(buf, (const u8 *)src + first, len - first);
}

static u32 rb_advance(u32 pos, u32 n, u32 len)
{
	pos += n;
	return pos >= len ? pos - len : pos;
}

static u32 rb_frame_len(u32 payload)
{
	return ALIGN(CCIF_PKG_HDR_LEN + payload + CCIF_PKG_FTR_LEN, 8);
}

/* ccci_create_ringbuf() */
static int vccci_ring_create(struct vccci_queue *q, void __iomem *base,
			     u32 rx_size, u32 tx_size)
{
	u32 total = VCCCI_RINGBUF_CTL_LEN + rx_size + tx_size;

	memset_io(base, 0, total);
	writel(CCCI_RBF_HEADER, base);
	writel(CCCI_RBF_HEADER, base + 4);
	writel(CCCI_RBF_FOOTER, base + total - 4);
	writel(CCCI_RBF_FOOTER, base + total - 8);

	q->base = base;
	q->rb = base + 8;
	q->rx_len = rx_size;
	q->tx_len = tx_size;
	q->rx_buf = (u8 __iomem *)q->rb + sizeof(struct vccci_ringbuf);
	q->tx_buf = q->rx_buf + rx_size;

	writel(rx_size, &q->rb->rx.length);
	writel(tx_size, &q->rb->tx.length);
	return 0;
}

int vccci_ccif_write_room(struct vccci *md, unsigned int qno, size_t len)
{
	struct vccci_queue *q = &md->q[qno];
	u32 rd, wr, room;

	if (!q->tx_len)
		return -ENODEV;
	rd = readl(&q->rb->tx.read);
	wr = readl(&q->rb->tx.write);
	if (rd == wr)
		room = q->tx_len - 1;
	else if (rd < wr)
		room = q->tx_len - wr + rd - 1;
	else
		room = rd - wr - 1;
	return rb_frame_len(len) < room ? (int)room : -ENOSPC;
}

/*
 * Copy one CCCI packet (@h followed by @len bytes of @data) into the TX ring
 * of queue @qno and kick the modem. The caller keeps ownership of its buffers.
 * Returns -ENOSPC when the ring is full; the caller applies back-pressure.
 */
int vccci_ccif_send(struct vccci *md, unsigned int qno, struct ccci_header *h,
		    const void *data, size_t len)
{
	struct vccci_queue *q;
	unsigned long flags;
	u32 hdr[2], ftr[2] = { CCIF_PKG_FOOTER, CCIF_PKG_FOOTER };
	u32 pkt = sizeof(*h) + len, wr;
	int ret;

	if (qno >= VCCCI_QUEUE_NUM)
		return -EINVAL;
	q = &md->q[qno];

	spin_lock_irqsave(&q->tx_lock, flags);
	ret = vccci_ccif_write_room(md, qno, pkt);
	if (ret < 0) {
		spin_unlock_irqrestore(&q->tx_lock, flags);
		return ret;
	}

	/* per-queue sequence number, ccci_md_inc_tx_seq_num() */
	h->seq_assert = cpu_to_le16((le16_to_cpu(h->seq_assert) & CCCI_HDR_ASSERT) |
				    (q->tx_seq++ & CCCI_HDR_SEQ_MASK));

	hdr[0] = CCIF_PKG_HEADER;
	hdr[1] = pkt;
	wr = readl(&q->rb->tx.write);
	rb_copy_to(q->tx_buf, wr, hdr, sizeof(hdr), q->tx_len);
	wr = rb_advance(wr, sizeof(hdr), q->tx_len);
	rb_copy_to(q->tx_buf, wr, h, sizeof(*h), q->tx_len);
	if (len)
		rb_copy_to(q->tx_buf, rb_advance(wr, sizeof(*h), q->tx_len),
			   data, len, q->tx_len);
	wr = rb_advance(wr, ALIGN(pkt, 8), q->tx_len);
	rb_copy_to(q->tx_buf, wr, ftr, sizeof(ftr), q->tx_len);
	wr = rb_advance(wr, sizeof(ftr), q->tx_len);

	/* the payload must be visible before the modem sees the new pointer */
	wmb();
	writel(wr, &q->rb->tx.write);
	vccci_ccif_kick(md, RINGQ_BASE + qno);
	spin_unlock_irqrestore(&q->tx_lock, flags);
	return 0;
}

/* ccci_ringbuf_readable() + ccci_ringbuf_read() + move_rpointer() */
static struct sk_buff *vccci_ring_pop(struct vccci_queue *q)
{
	struct device *dev = q->md->dev;
	u32 rd, wr, avail, hdr[2], ftr[2], frame, ftr_pos;
	struct sk_buff *skb;

	rd = readl(&q->rb->rx.read);
	wr = readl(&q->rb->rx.write);
	avail = wr >= rd ? wr - rd : wr + q->rx_len - rd;
	if (avail < CCIF_PKG_HDR_LEN + CCIF_PKG_FTR_LEN + sizeof(struct ccci_header))
		return NULL;

	/* pointer reads must complete before the data reads */
	rmb();
	rb_copy_from(hdr, q->rx_buf, rd, sizeof(hdr), q->rx_len);
	if (hdr[0] != CCIF_PKG_HEADER) {
		dev_err_ratelimited(dev, "Q%u bad ring header %08x\n", q->index, hdr[0]);
		return ERR_PTR(-EPROTO);
	}
	frame = rb_frame_len(hdr[1]);
	if (frame > avail)
		return NULL;	/* not complete yet */

	ftr_pos = rb_advance(rd, frame - CCIF_PKG_FTR_LEN, q->rx_len);
	rb_copy_from(ftr, q->rx_buf, ftr_pos, sizeof(ftr), q->rx_len);
	if (ftr[0] != CCIF_PKG_FOOTER || ftr[1] != CCIF_PKG_FOOTER) {
		dev_err_ratelimited(dev, "Q%u bad ring footer\n", q->index);
		return ERR_PTR(-EPROTO);
	}

	skb = alloc_skb(hdr[1], GFP_KERNEL);
	if (!skb)
		return ERR_PTR(-ENOMEM);
	rb_copy_from(skb_put(skb, hdr[1]), q->rx_buf,
		     rb_advance(rd, CCIF_PKG_HDR_LEN, q->rx_len), hdr[1], q->rx_len);

	mb();
	writel(rb_advance(rd, frame, q->rx_len), &q->rb->rx.read);
	return skb;
}

static void vccci_rx_work(struct work_struct *work)
{
	struct vccci_queue *q = container_of(work, struct vccci_queue, rx_work);
	struct sk_buff *skb;
	unsigned int budget = 64;

	while (budget--) {
		skb = vccci_ring_pop(q);
		if (IS_ERR_OR_NULL(skb))
			break;
		/* TODO: check rx sequence numbers like ccci_md_check_rx_seq_num()
		 * and force a modem assert (AP_MD_SEQ_ERROR) on a gap. */
		vccci_port_dispatch(q->md, q->index, skb);
	}
	if (!budget)
		queue_work(system_highpri_wq, &q->rx_work);
}

int vccci_ccif_init_queues(struct vccci *md)
{
	void __iomem *p = md->smem_nc + SMEM_OFF_CCISM_MCU;
	u32 used = 0, len;
	unsigned int i;

	for (i = 0; i < VCCCI_QUEUE_NUM; i++) {
		struct vccci_queue *q = &md->q[i];

		q->md = md;
		q->index = i;
		q->tx_seq = 0;
		q->rx_seq_valid = false;
		spin_lock_init(&q->tx_lock);
		INIT_WORK(&q->rx_work, vccci_rx_work);

		len = VCCCI_RINGBUF_CTL_LEN + rx_queue_size[i] + tx_queue_size[i];
		if (used + len > SMEM_LEN_CCISM_MCU) {
			dev_err(md->dev, "CCISM region too small for Q%u\n", i);
			return -ENOSPC;
		}
		vccci_ring_create(q, p + used, rx_queue_size[i], tx_queue_size[i]);
		used += len;
	}
	return 0;
}

/*
 * Exception rings (md_ccif_exp_ring_buf_init): the modem switches to these in CCISM_MCU_EXP when it crashes and
 * sends its exception record through them (queue 0, control channel).
 */
static const u32 rx_exp_size[VCCCI_QUEUE_NUM] = { 12 * 1024, 32 * 1024, 8 * 1024, 0, 0, 0, 8 * 1024, 0 };
static const u32 tx_exp_size[VCCCI_QUEUE_NUM] = { 12 * 1024, 32 * 1024, 8 * 1024, 0, 0, 0, 8 * 1024, 0 };

void vccci_ccif_init_exp_rings(struct vccci *md)
{
	void __iomem *p = md->smem_nc + SMEM_OFF_CCISM_MCU_EXP;
	u32 used = 0;
	unsigned int i;

	for (i = 0; i < VCCCI_QUEUE_NUM; i++) {
		vccci_ring_create(&md->exp_q[i], p + used, rx_exp_size[i], tx_exp_size[i]);
		used += VCCCI_RINGBUF_CTL_LEN + rx_exp_size[i] + tx_exp_size[i];
	}
}

/*
 * md_ccif_switch_ringbuf(RB_EXP) + md_ccif_reset_queue(): from now on every queue reads and writes the
 * exception rings, with fresh sequence numbers. The caller has stopped the RX works.
 */
void vccci_ccif_switch_to_exp(struct vccci *md)
{
	unsigned long flags;
	unsigned int i;

	for (i = 0; i < VCCCI_QUEUE_NUM; i++) {
		struct vccci_queue *q = &md->q[i], *e = &md->exp_q[i];

		spin_lock_irqsave(&q->tx_lock, flags);
		q->base = e->base;
		q->rb = e->rb;
		q->rx_buf = e->rx_buf;
		q->tx_buf = e->tx_buf;
		q->rx_len = e->rx_len;
		q->tx_len = e->tx_len;
		q->tx_seq = 0;
		q->rx_seq_valid = false;
		/* ccci_ringbuf_reset(), both directions: before CLEARQ_ACK the modem writes nothing here */
		writel(0, &q->rb->rx.read);
		writel(0, &q->rb->rx.write);
		writel(0, &q->rb->tx.read);
		writel(0, &q->rb->tx.write);
		spin_unlock_irqrestore(&q->tx_lock, flags);
	}
}

/* Hard IRQ for ap_ccif0 irq0 (SPI 148): ack first, then defer. */
irqreturn_t vccci_ccif_isr(int irq, void *data)
{
	struct vccci *md = data;
	u32 ch = readl(md->ap_ccif + APCCIF_RCHNUM);
	unsigned int i;

	writel(ch & 0xffff, md->ap_ccif + APCCIF_ACK);
	atomic_inc(&md->ccif0_irqs);
	md->ccif0_last_ch = ch;

	if (ch & BIT(D2H_SRAM)) {
		/* HS1: header + md_query in CCIF SRAM, handled by ctrl code */
		const unsigned int len = sizeof(struct ccci_header) +
					 sizeof(struct vccci_md_query);
		struct sk_buff *skb = alloc_skb(len, GFP_ATOMIC);

		static_assert((sizeof(struct ccci_header) + sizeof(struct vccci_md_query)) % 4 == 0);
		if (skb) {
			/* word reads only, like ccif_read32: see vccci_send_runtime_data */
			__ioread32_copy(skb_put(skb, len), vccci_ccif_sram(md), len / 4);
			vccci_ctrl_rx(md, skb);
		}
	}

	if (ch & (BIT(D2H_EXCEPTION_INIT) | BIT(D2H_EXCEPTION_INIT_DONE) |
		  BIT(D2H_EXCEPTION_CLEARQ_DONE) | BIT(D2H_EXCEPTION_ALLQ_RESET))) {
		/* On the MT6739 these arrive on irq1, where vccci_ee_work answers them; seen here only if that changes. */
		dev_err(md->dev, "modem exception channel 0x%x\n", ch);
		vccci_set_state(md, VCCCI_EXCEPTION);
	}

	/* channel 7 is also the modem's CCB interrupt, for the CCB log devices (ccci_hif_ccif.c md_ccif_irq_tasklet) */
	if (ch & BIT(AP_MD_CCB_WAKEUP))
		vccci_ccb_wakeup(md);
	for (i = 0; i < VCCCI_QUEUE_NUM; i++)
		if (ch & BIT(RINGQ_BASE + i))
			queue_work(system_highpri_wq, &md->q[i].rx_work);

	return IRQ_HANDLED;
}
