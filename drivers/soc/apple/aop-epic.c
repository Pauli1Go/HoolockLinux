// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * AFK ring buffers and EPIC messages on the application endpoints of the
 * Apple always-on processor (AOP), firmware AppleSPUFirmware.
 *
 * Every application endpoint 0x20.. that the firmware lists has to be
 * started, in order: each one waits in turn for its start, and one left out
 * keeps all later ones and the services from coming up. Per endpoint:
 *
 *   AOP 0x80 (version 8)        AP 0xa0
 *   AOP 0x89 (size)             AP 0xa1 | IOVA of a buffer of that size
 *   AOP 0x8c/0x8a/0x8b          ring in that buffer: optional history,
 *                               AP to AOP, AOP to AP (size/64 at 31:16,
 *                               offset/64 at 47:32)
 *   AP 0xa3                     AOP 0x86, then one 0xc0 report per service
 *
 * after which 0x85 (AOP) and 0xa2 (AP) ring the doorbell for new entries,
 * and 0xa4/0x87 stop the endpoint for system sleep, 0xa3/0x86 restart it.
 *
 * A ring is three blocks of the firmware's alignment (bufsz, read pointer,
 * write pointer) followed by the data. An entry is a 16 byte header {magic,
 * size, channel, type} and an EPIC packet, rounded up to the block size; an
 * entry that does not fit before the end goes to offset 0, with its header
 * also left at the old position.
 *
 * An EPIC packet is a 16 byte header (version 2, sequence) and sub-packets
 * of a 24 byte header (length, version 2, category, subtype, tag) and
 * payload. The AP sends commands as category 0x10 with a u32 0 before the
 * data; the reply is category 0x20 with subtype | 0x80, the same tag and a
 * u32 IOReturn before its data. The firmware sends reports as category 0,
 * the announcement of a service as subtype 0xc0 {char name[32]; u32 id;
 * u32 flags; u32 arg}. A service is (endpoint, channel of the entry that
 * announced it); the id is the channel only on endpoints with one service.
 */
#include <linux/bitfield.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/jiffies.h>
#include <linux/math.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/wait.h>

#include "aop.h"

#define AFK_OP			GENMASK_ULL(55, 48)
#define AFK_PAYLOAD		GENMASK_ULL(47, 0)
#define AFK_TAG			GENMASK_ULL(15, 0)
#define AFK_SIZE		GENMASK_ULL(31, 16)
#define AFK_OFF			GENMASK_ULL(47, 32)
#define AFK_UNIT		64

/* AOP to AP */
#define AFK_HELLO		0x80
#define AFK_RECV		0x85
#define AFK_START_ACK		0x86
#define AFK_STOP_ACK		0x87
#define AFK_GETBUF		0x89
#define AFK_RING_TX		0x8a	/* the ring the AP writes */
#define AFK_RING_RX		0x8b	/* the ring the AOP writes */
#define AFK_RING_HIST		0x8c
#define AFK_BUF_FREE		0x8f
/* AP to AOP */
#define AFK_HELLO_ACK		0xa0
#define AFK_GETBUF_ACK		0xa1
#define AFK_SEND		0xa2
#define AFK_START		0xa3
#define AFK_STOP		0xa4

#define AFK_VERSION		8
#define AFK_QE_MAGIC_AP		0x20504f49	/* " POI" */
#define AFK_QE_SIZE		16

#define EPIC_HDR_SIZE		0x10
#define EPIC_SUB_SIZE		0x18
#define EPIC_VERSION		2
#define EPIC_CAT_REPORT		0x00
#define EPIC_CAT_NOTIFY		0x10
#define EPIC_CAT_REPLY		0x20
#define EPIC_REPORT_ANNOUNCE	0xc0
#define EPIC_REPORT_LOG		0xd0
#define EPIC_INLINE_LEN		0xe4	/* as iOS sends it; not checked */
#define EPIC_MAX_DATA		0x1000

#define AOP_EP_UP_TIMEOUT_MS	25000	/* each endpoint may poll its start once a second */
#define AOP_SERVICE_SETTLE_MS	3000
#define AOP_CALL_TIMEOUT_MS	1000
#define AOP_STOP_TIMEOUT_MS	500

/* tag: slot in 3:0, generation above, so a late reply cannot hit a new call */
#define AOP_TAG_SLOT		GENMASK(3, 0)
#define AOP_TAG_GEN		GENMASK(15, 4)

static const char * const aop_ep_names[AOP_NUM_EPS] = {
	[0x00] = "misc", [0x01] = "accel", [0x02] = "gyro", [0x03] = "compass",
	[0x04] = "pressure", [0x05] = "aggregate1", [0x06] = "cma",
	[0x07] = "devmotion", [0x08] = "aggregate2", [0x09] = "aop-audio",
	[0x0a] = "profile", [0x0c] = "prox", [0x0d] = "als",
	[0x0e] = "aop-voicetrigger", [0x0f] = "devmotion6",
	[0x10] = "devmotion10", [0x11] = "ttw", [0x14] = "wireless_chrg",
	[0x15] = "als2", [0x18] = "devmotion3", [0x19] = "wombat",
	[0x1a] = "devmotion6_ao",
};

static const char * const aop_ep_states[] = {
	[AOP_EP_ABSENT] = "absent", [AOP_EP_STARTED] = "started",
	[AOP_EP_HELLO] = "hello", [AOP_EP_BUFFER] = "buffer",
	[AOP_EP_STARTING] = "starting", [AOP_EP_UP] = "up",
	[AOP_EP_STOPPING] = "stopping", [AOP_EP_STOPPED] = "stopped",
	[AOP_EP_FAILED] = "failed",
};

static const char *aop_ep_name(const struct aop_ep *ep)
{
	return aop_ep_names[ep->num - AOP_EP_FIRST] ?: "?";
}

static int aop_afk_send(struct aop_ep *ep, u8 op, u64 payload)
{
	struct apple_aop *aop = ep->aop;

	return apple_rtkit_send_message(aop->rtk, ep->num,
					FIELD_PREP(AFK_OP, op) |
					FIELD_PREP(AFK_PAYLOAD, payload),
					NULL, false);
}

static void aop_ep_set_state(struct aop_ep *ep, enum aop_ep_state state)
{
	ep->state = state;
	complete_all(&ep->state_done);
	wake_up_all(&ep->aop->up_wq);
}

static void aop_ep_fail(struct aop_ep *ep, const char *why, u64 msg)
{
	dev_err(ep->aop->dev, "endpoint %#x (%s): %s (message %#llx)\n",
		ep->num, aop_ep_name(ep), why, msg);
	ep->n_errors++;
	aop_ep_set_state(ep, AOP_EP_FAILED);
}

/* ---- rings ---- */

static u32 aop_ring_rd(struct aop_ep *ep, struct aop_ring *r, u32 off)
{
	return le32_to_cpu(READ_ONCE(*(__le32 *)(ep->buf + r->off + off)));
}

/* a read or write pointer; one at the very end means the start */
static u32 aop_ring_ptr(struct aop_ep *ep, struct aop_ring *r, int which)
{
	u32 v = aop_ring_rd(ep, r, which * r->blk);

	return v == r->bufsz ? 0 : v;
}

static void aop_ring_wr(struct aop_ep *ep, struct aop_ring *r, u32 off, u32 val)
{
	WRITE_ONCE(*(__le32 *)(ep->buf + r->off + off), cpu_to_le32(val));
}

static void *aop_ring_data(struct aop_ep *ep, struct aop_ring *r, u32 pos)
{
	return ep->buf + r->off + 3 * r->blk + pos;
}

static int aop_ring_setup(struct aop_ep *ep, struct aop_ring *r, u64 msg)
{
	u32 size = FIELD_GET(AFK_SIZE, msg) * AFK_UNIT;
	u32 off = FIELD_GET(AFK_OFF, msg) * AFK_UNIT;
	u32 bufsz;

	if (!size || off + size > ep->buf_size || size < 4 * AFK_UNIT)
		return -EINVAL;

	/* the firmware has written the header by now */
	dma_rmb();
	bufsz = le32_to_cpu(*(__le32 *)(ep->buf + off));
	if (bufsz >= size || (size - bufsz) % 3)
		return -EINVAL;

	r->off = off;
	r->size = size;
	r->bufsz = bufsz;
	r->blk = (size - bufsz) / 3;
	if (r->blk < AFK_QE_SIZE || r->blk & 3)
		return -EINVAL;
	r->valid = true;
	return 0;
}

/* Puts one EPIC packet (hdr, then data) in the AP to AOP ring. */
static int aop_ring_put(struct aop_ep *ep, u32 channel, const void *hdr,
			size_t hdr_len, const void *data, size_t data_len)
{
	struct aop_ring *r = &ep->tx;
	u32 size = hdr_len + data_len;
	u32 len = roundup(AFK_QE_SIZE + size, r->blk);
	__le32 qe[4] = {
		cpu_to_le32(AFK_QE_MAGIC_AP), cpu_to_le32(size),
		cpu_to_le32(channel), 0,
	};
	u32 rptr, wptr, pos, next;

	if (!r->valid)
		return -ENODEV;
	if (size > r->bufsz - AFK_QE_SIZE)
		return -E2BIG;

	rptr = aop_ring_ptr(ep, r, 1);
	wptr = aop_ring_ptr(ep, r, 2);
	if (rptr >= r->bufsz || wptr >= r->bufsz)
		return -EIO;

	/*
	 * Wrap exactly when the reader does (header and data past the end),
	 * and never let wptr catch up with rptr: that would read as empty.
	 */
	if (wptr + AFK_QE_SIZE + size <= r->bufsz) {
		pos = wptr;
		next = wptr + len >= r->bufsz ? 0 : wptr + len;
		if (wptr < rptr ? wptr + len >= rptr : next == rptr && next == 0 && rptr == 0)
			return -EBUSY;
	} else {
		if (wptr < rptr || len >= rptr)
			return -EBUSY;
		/* the header stays at the old place too */
		if (wptr + AFK_QE_SIZE <= r->bufsz)
			memcpy(aop_ring_data(ep, r, wptr), qe, sizeof(qe));
		pos = 0;
		next = len;
	}

	memcpy(aop_ring_data(ep, r, pos), qe, sizeof(qe));
	memcpy(aop_ring_data(ep, r, pos + AFK_QE_SIZE), hdr, hdr_len);
	if (data_len)
		memcpy(aop_ring_data(ep, r, pos + AFK_QE_SIZE + hdr_len), data, data_len);
	dma_wmb();
	aop_ring_wr(ep, r, 2 * r->blk, next);
	dma_wmb();

	return aop_afk_send(ep, AFK_SEND, next);
}

/* ---- services ---- */

static struct apple_aop_service *aop_find_service(struct apple_aop *aop,
						  const char *name)
{
	struct apple_aop_service *svc;

	list_for_each_entry(svc, &aop->services, node)
		if (!strcmp(svc->name, name))
			return svc;
	return NULL;
}

static struct apple_aop_service *aop_find_channel(struct apple_aop *aop,
						  struct aop_ep *ep, u32 channel)
{
	struct apple_aop_service *svc;

	list_for_each_entry(svc, &aop->services, node)
		if (svc->ep == ep && svc->channel == channel)
			return svc;
	return NULL;
}

static void aop_announce(struct aop_ep *ep, u32 channel, const u8 *p, size_t len)
{
	struct apple_aop *aop = ep->aop;
	struct apple_aop_service *svc, *other;
	char name[33];

	if (len < 0x2c) {
		dev_warn(aop->dev, "ep %#x: short announcement\n", ep->num);
		return;
	}
	strscpy(name, p, min_t(size_t, sizeof(name), 33));
	name[32] = '\0';

	mutex_lock(&aop->svc_lock);
	svc = aop_find_channel(aop, ep, channel);
	if (svc) {
		/* again after a restart of the endpoint */
		mutex_unlock(&aop->svc_lock);
		return;
	}
	other = aop_find_service(aop, name);
	svc = kzalloc(sizeof(*svc), GFP_KERNEL);
	if (!svc) {
		mutex_unlock(&aop->svc_lock);
		return;
	}
	svc->ep = ep;
	svc->channel = channel;
	svc->service_id = get_unaligned_le32(p + 0x20);
	svc->flags = get_unaligned_le32(p + 0x24);
	mutex_init(&svc->lock);
	strscpy(svc->name, name, sizeof(svc->name));
	/* lookups by name find the first one */
	list_add_tail(&svc->node, &aop->services);
	aop->n_services++;
	mutex_unlock(&aop->svc_lock);

	dev_dbg(aop->dev, "service %s on ep %#x (%s) channel %#x id %#x flags %#x%s\n",
		name, ep->num, aop_ep_name(ep), channel, svc->service_id,
		svc->flags, other ? " (name seen before)" : "");
	schedule_work(&aop->child_work);
}

static void aop_report(struct aop_ep *ep, u32 channel, u16 subtype,
		       const u8 *p, size_t len)
{
	struct apple_aop *aop = ep->aop;
	struct apple_aop_service *svc;

	ep->n_reports++;
	if (subtype == EPIC_REPORT_ANNOUNCE) {
		aop_announce(ep, channel, p, len);
		return;
	}
	if (subtype == EPIC_REPORT_LOG) {
		dev_dbg_ratelimited(aop->dev, "ep %#x log: %.*s\n", ep->num,
				    (int)min_t(size_t, len, 200), p);
		return;
	}

	mutex_lock(&aop->svc_lock);
	svc = aop_find_channel(aop, ep, channel);
	mutex_unlock(&aop->svc_lock);
	if (!svc) {
		dev_dbg_ratelimited(aop->dev, "ep %#x: report %#x for unknown channel %#x\n",
				    ep->num, subtype, channel);
		return;
	}

	/* services are never freed, so svc stays valid without svc_lock */
	mutex_lock(&svc->lock);
	svc->n_reports++;
	if (svc->fn)
		svc->fn(svc->priv, subtype, p, len);
	mutex_unlock(&svc->lock);
}

static void aop_reply(struct aop_ep *ep, u16 subtype, u16 tag, const u8 *p,
		      size_t len)
{
	unsigned int slot = FIELD_GET(AOP_TAG_SLOT, tag);
	struct aop_call *call;

	if (len < 4 || slot >= AOP_MAX_CALLS) {
		dev_warn_ratelimited(ep->aop->dev, "ep %#x: bad reply %#x tag %#x\n",
				     ep->num, subtype, tag);
		return;
	}

	mutex_lock(&ep->lock);
	call = &ep->calls[slot];
	if (!call->busy || call->tag != tag || (call->subtype | 0x80) != subtype) {
		mutex_unlock(&ep->lock);
		dev_dbg_ratelimited(ep->aop->dev, "ep %#x: late reply %#x tag %#x\n",
				    ep->num, subtype, tag);
		return;
	}
	call->retcode = get_unaligned_le32(p);
	call->reply_len = min(len - 4, call->reply_cap);
	if (call->reply_len)
		memcpy(call->reply, p + 4, call->reply_len);
	complete(&call->done);
	mutex_unlock(&ep->lock);
}

static void aop_epic_packet(struct aop_ep *ep, u32 channel, const u8 *p, u32 size)
{
	u32 off = EPIC_HDR_SIZE;

	if (size < EPIC_HDR_SIZE + EPIC_SUB_SIZE || p[0] != EPIC_VERSION) {
		dev_warn_ratelimited(ep->aop->dev, "ep %#x: bad EPIC packet (%u bytes, version %u)\n",
				     ep->num, size, p[0]);
		ep->n_errors++;
		return;
	}

	while (off + EPIC_SUB_SIZE <= size) {
		const u8 *sub = p + off;
		u32 len = get_unaligned_le32(sub);
		u8 cat = sub[5];
		u16 subtype = get_unaligned_le16(sub + 6);
		u16 tag = get_unaligned_le16(sub + 8);

		if (len > size - off - EPIC_SUB_SIZE) {
			ep->n_errors++;
			return;
		}
		switch (cat) {
		case EPIC_CAT_REPORT:
			aop_report(ep, channel, subtype, sub + EPIC_SUB_SIZE, len);
			break;
		case EPIC_CAT_REPLY:
			aop_reply(ep, subtype, tag, sub + EPIC_SUB_SIZE, len);
			break;
		default:
			dev_dbg_ratelimited(ep->aop->dev, "ep %#x: category %#x subtype %#x ignored\n",
					    ep->num, cat, subtype);
		}
		off += EPIC_SUB_SIZE + len;
	}
}

static void aop_ring_drain(struct aop_ep *ep)
{
	struct aop_ring *r = &ep->rx;
	u32 rptr, wptr, size, channel;
	u8 *pkt = NULL;
	const u8 *qe;

	if (!r->valid)
		return;

	rptr = aop_ring_ptr(ep, r, 1);
	wptr = aop_ring_ptr(ep, r, 2);
	dma_rmb();
	while (rptr != wptr) {
		if (rptr >= r->bufsz || wptr >= r->bufsz) {
			aop_ep_fail(ep, "ring pointer out of range", rptr);
			break;
		}
		if (rptr + AFK_QE_SIZE > r->bufsz)
			rptr = 0;
		qe = aop_ring_data(ep, r, rptr);
		size = get_unaligned_le32(qe + 4);
		if (!size || size > r->bufsz - AFK_QE_SIZE) {
			aop_ep_fail(ep, "bad ring entry", size);
			break;
		}
		if (size > r->bufsz - AFK_QE_SIZE - rptr) {
			rptr = 0;
			qe = aop_ring_data(ep, r, 0);
			size = get_unaligned_le32(qe + 4);
			if (!size || size > r->bufsz - AFK_QE_SIZE) {
				aop_ep_fail(ep, "bad ring entry", size);
				break;
			}
		}
		channel = get_unaligned_le32(qe + 8);

		/* copy out: the firmware may reuse the space once rptr moves */
		pkt = kmemdup(qe + AFK_QE_SIZE, size, GFP_KERNEL);
		rptr += roundup(AFK_QE_SIZE + size, r->blk);
		if (rptr >= r->bufsz)
			rptr = 0;
		dma_mb();
		aop_ring_wr(ep, r, r->blk, rptr);
		ep->n_msgs++;
		if (pkt)
			aop_epic_packet(ep, channel, pkt, size);
		kfree(pkt);

		wptr = aop_ring_ptr(ep, r, 2);
		dma_rmb();
	}
}

/* ---- endpoint messages ---- */

static void aop_ep_getbuf(struct aop_ep *ep, u64 msg)
{
	struct apple_aop *aop = ep->aop;
	size_t size = FIELD_GET(AFK_SIZE, msg) * AFK_UNIT;

	if (!ep->buf) {
		if (!size) {
			aop_ep_fail(ep, "zero size buffer request", msg);
			return;
		}
		ep->buf = dmam_alloc_coherent(aop->dev, size, &ep->iova, GFP_KERNEL);
		if (!ep->buf) {
			aop_ep_fail(ep, "no memory for its buffer", msg);
			return;
		}
		ep->buf_size = size;
	} else if (size != ep->buf_size) {
		aop_ep_fail(ep, "buffer request of another size", msg);
		return;
	}
	ep->state = AOP_EP_BUFFER;
	aop_afk_send(ep, AFK_GETBUF_ACK, ep->iova);
}

static void aop_ep_rings_done(struct aop_ep *ep)
{
	if (ep->state != AOP_EP_BUFFER || !ep->tx.valid || !ep->rx.valid)
		return;
	ep->state = AOP_EP_STARTING;
	aop_afk_send(ep, AFK_START, 0);
}

void aop_epic_recv(struct apple_aop *aop, u8 num, u64 msg)
{
	struct aop_ep *ep;
	u8 op = FIELD_GET(AFK_OP, msg);

	if (num < AOP_EP_FIRST || num > AOP_EP_LAST) {
		dev_warn(aop->dev, "message %#llx on endpoint %#x\n", msg, num);
		return;
	}
	ep = &aop->eps[num - AOP_EP_FIRST];

	switch (op) {
	case AFK_HELLO:
		if (FIELD_GET(AFK_PAYLOAD, msg) != AFK_VERSION)
			dev_warn(aop->dev, "ep %#x: AFK version %llu, expected %u\n",
				 num, FIELD_GET(AFK_PAYLOAD, msg), AFK_VERSION);
		ep->state = AOP_EP_HELLO;
		aop_afk_send(ep, AFK_HELLO_ACK, 0);
		break;
	case AFK_GETBUF:
		aop_ep_getbuf(ep, msg);
		break;
	case AFK_RING_HIST:
		break;	/* the firmware's own history, nothing for the AP */
	case AFK_RING_TX:
	case AFK_RING_RX:
		if (!ep->buf || aop_ring_setup(ep, op == AFK_RING_TX ? &ep->tx : &ep->rx, msg)) {
			aop_ep_fail(ep, "bad ring", msg);
			break;
		}
		aop_ep_rings_done(ep);
		break;
	case AFK_START_ACK:
		aop_ep_set_state(ep, AOP_EP_UP);
		aop_ring_drain(ep);
		break;
	case AFK_STOP_ACK:
		aop_ep_set_state(ep, AOP_EP_STOPPED);
		break;
	case AFK_RECV:
		aop_ring_drain(ep);
		break;
	case AFK_BUF_FREE:
		dev_dbg(aop->dev, "ep %#x: buffer free ignored\n", num);
		break;
	default:
		dev_warn(aop->dev, "ep %#x: unknown message %#llx\n", num, msg);
	}
}

void aop_epic_crashed(struct apple_aop *aop)
{
	int i;

	aop->crashed = true;
	for (i = 0; i < AOP_NUM_EPS; i++) {
		struct aop_ep *ep = &aop->eps[i];
		int j;

		mutex_lock(&ep->lock);
		for (j = 0; j < AOP_MAX_CALLS; j++)
			if (ep->calls[j].busy)
				complete(&ep->calls[j].done);
		mutex_unlock(&ep->lock);
	}
	wake_up_all(&aop->up_wq);
}

/* ---- commands ---- */

int apple_aop_call(struct apple_aop_service *svc, u16 subtype,
		   const void *data, size_t len, u32 *retcode,
		   void *reply, size_t *reply_len)
{
	struct aop_ep *ep = svc->ep;
	struct apple_aop *aop = ep->aop;
	u8 hdr[EPIC_HDR_SIZE + EPIC_SUB_SIZE + 4] = {};
	struct aop_call *call = NULL;
	unsigned long left;
	int slot, ret;
	u16 tag;

	if (len > EPIC_MAX_DATA)
		return -E2BIG;

	mutex_lock(&ep->lock);
	if (aop->crashed || ep->state != AOP_EP_UP) {
		ret = aop->crashed ? -ENODEV : -EAGAIN;
		goto unlock;
	}
	for (slot = 0; slot < AOP_MAX_CALLS; slot++) {
		if (!ep->calls[slot].busy) {
			call = &ep->calls[slot];
			break;
		}
	}
	if (!call) {
		ret = -EBUSY;
		goto unlock;
	}

	tag = FIELD_PREP(AOP_TAG_SLOT, slot) |
	      FIELD_PREP(AOP_TAG_GEN, (FIELD_GET(AOP_TAG_GEN, call->tag) + 1));
	call->tag = tag;
	call->busy = true;
	call->subtype = subtype;
	call->retcode = 0;
	call->reply = reply;
	call->reply_cap = reply_len ? *reply_len : 0;
	call->reply_len = 0;
	reinit_completion(&call->done);

	hdr[0] = EPIC_VERSION;
	put_unaligned_le16(ep->seq++, hdr + 1);
	put_unaligned_le32(4 + len, hdr + EPIC_HDR_SIZE);
	hdr[EPIC_HDR_SIZE + 4] = EPIC_VERSION;
	hdr[EPIC_HDR_SIZE + 5] = EPIC_CAT_NOTIFY;
	put_unaligned_le16(subtype, hdr + EPIC_HDR_SIZE + 6);
	put_unaligned_le16(tag, hdr + EPIC_HDR_SIZE + 8);
	put_unaligned_le32(EPIC_INLINE_LEN, hdr + EPIC_HDR_SIZE + 0x14);
	/* the u32 0 before the data stays 0 */

	ret = aop_ring_put(ep, svc->channel, hdr, sizeof(hdr), data, len);
	if (ret) {
		call->busy = false;
		goto unlock;
	}
	ep->n_cmds++;
	mutex_unlock(&ep->lock);

	left = wait_for_completion_timeout(&call->done,
					   msecs_to_jiffies(AOP_CALL_TIMEOUT_MS));

	mutex_lock(&ep->lock);
	call->busy = false;
	if (aop->crashed) {
		ret = -ENODEV;
	} else if (!left) {
		dev_warn_ratelimited(aop->dev, "%s: no reply to %#x\n", svc->name, subtype);
		ep->n_errors++;
		ret = -ETIMEDOUT;
	} else {
		ret = 0;
		if (retcode)
			*retcode = call->retcode;
		if (reply_len)
			*reply_len = call->reply_len;
	}
unlock:
	mutex_unlock(&ep->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_aop_call);

int apple_aop_set_prop(struct apple_aop_service *svc, u32 key,
		       const void *val, size_t len, u32 *retcode)
{
	u8 buf[4 + 0x100];
	u32 rc = 0;
	int ret;

	if (len > sizeof(buf) - 4)
		return -E2BIG;
	put_unaligned_le32(key, buf);
	memcpy(buf + 4, val, len);
	ret = apple_aop_call(svc, APPLE_AOP_SET_PROPERTY, buf, 4 + len, &rc, NULL, NULL);
	if (ret)
		return ret;
	if (retcode) {
		*retcode = rc;
		return 0;
	}
	if (rc) {
		dev_dbg(svc->ep->aop->dev, "%s: property %#x: %#x\n", svc->name, key, rc);
		return -EIO;
	}
	return 0;
}
EXPORT_SYMBOL_GPL(apple_aop_set_prop);

int apple_aop_set_prop_u32(struct apple_aop_service *svc, u32 key, u32 val)
{
	__le32 v = cpu_to_le32(val);

	return apple_aop_set_prop(svc, key, &v, sizeof(v), NULL);
}
EXPORT_SYMBOL_GPL(apple_aop_set_prop_u32);

int apple_aop_get_prop(struct apple_aop_service *svc, u32 key, void *buf,
		       size_t *len)
{
	__le32 k = cpu_to_le32(key);
	u32 rc = 0;
	int ret;

	ret = apple_aop_call(svc, APPLE_AOP_GET_PROPERTY, &k, sizeof(k), &rc, buf, len);
	if (ret)
		return ret;
	return rc ? -EIO : 0;
}
EXPORT_SYMBOL_GPL(apple_aop_get_prop);

int apple_aop_set_report_handler(struct apple_aop_service *svc,
				 apple_aop_report_fn fn, void *priv)
{
	mutex_lock(&svc->lock);
	svc->fn = fn;
	svc->priv = priv;
	mutex_unlock(&svc->lock);
	return 0;
}
EXPORT_SYMBOL_GPL(apple_aop_set_report_handler);

const char *apple_aop_service_name(const struct apple_aop_service *svc)
{
	return svc->name;
}
EXPORT_SYMBOL_GPL(apple_aop_service_name);

static const struct of_device_id aop_parent_match[] = {
	{ .compatible = "apple,t8027-aop" },
	{ .compatible = "apple,t8020-aop" },
	{}
};

struct apple_aop_service *apple_aop_get_service(struct device *dev,
						const char *name)
{
	struct device *parent = dev->parent;
	struct apple_aop_service *svc;
	struct apple_aop *aop;

	if (!parent || !of_match_node(aop_parent_match, parent->of_node))
		return ERR_PTR(-ENODEV);
	aop = dev_get_drvdata(parent);
	if (!aop || aop->dev != parent)
		return ERR_PTR(-EPROBE_DEFER);

	mutex_lock(&aop->svc_lock);
	svc = aop_find_service(aop, name);
	mutex_unlock(&aop->svc_lock);
	return svc ?: ERR_PTR(-ENOENT);
}
EXPORT_SYMBOL_GPL(apple_aop_get_service);

/* ---- report streams ---- */

static int aop_stream_off(struct apple_aop_stream *st)
{
	int ret = 0;

	if (st->on) {
		ret = apple_aop_set_prop_u32(st->svc, APPLE_AOP_PROP_REPORT_INTERVAL, 0);
		st->on = false;
	}
	return ret;
}

static void aop_stream_idle(struct work_struct *work)
{
	struct apple_aop_stream *st = container_of(to_delayed_work(work),
						   struct apple_aop_stream, idle_work);
	unsigned long idle = msecs_to_jiffies(st->idle_ms);

	mutex_lock(&st->lock);
	if (st->on && time_before(jiffies, st->last_use + idle))
		schedule_delayed_work(&st->idle_work, st->last_use + idle - jiffies);
	else
		aop_stream_off(st);
	mutex_unlock(&st->lock);
}

static void aop_stream_release(void *data)
{
	struct apple_aop_stream *st = data;

	cancel_delayed_work_sync(&st->idle_work);
	apple_aop_stream_stop(st);
}

int devm_apple_aop_stream_init(struct device *dev, struct apple_aop_stream *st)
{
	mutex_init(&st->lock);
	INIT_DELAYED_WORK(&st->idle_work, aop_stream_idle);
	init_completion(&st->first);
	if (!st->idle_ms)
		st->idle_ms = 2000;
	return devm_add_action_or_reset(dev, aop_stream_release, st);
}
EXPORT_SYMBOL_GPL(devm_apple_aop_stream_init);

int apple_aop_stream_use(struct apple_aop_stream *st)
{
	int ret = 0;

	mutex_lock(&st->lock);
	st->last_use = jiffies;
	if (!st->on) {
		reinit_completion(&st->first);
		if (st->prepare)
			ret = st->prepare(st);
		if (!ret && st->batch_us)
			ret = apple_aop_set_prop_u32(st->svc, APPLE_AOP_PROP_BATCH_INTERVAL,
						     st->batch_us);
		if (!ret)
			ret = apple_aop_set_prop_u32(st->svc, APPLE_AOP_PROP_REPORT_INTERVAL,
						     st->interval_us);
		if (ret) {
			mutex_unlock(&st->lock);
			return ret;
		}
		st->on = true;
		schedule_delayed_work(&st->idle_work, msecs_to_jiffies(st->idle_ms));
	}
	mutex_unlock(&st->lock);

	/* a first value, so no read comes back empty; at once after that */
	if (!wait_for_completion_timeout(&st->first,
					 msecs_to_jiffies(500 + 2 * st->interval_us / 1000)))
		return -ETIMEDOUT;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_aop_stream_use);

void apple_aop_stream_sample(struct apple_aop_stream *st)
{
	complete_all(&st->first);
}
EXPORT_SYMBOL_GPL(apple_aop_stream_sample);

int apple_aop_stream_stop(struct apple_aop_stream *st)
{
	int ret;

	mutex_lock(&st->lock);
	ret = aop_stream_off(st);
	mutex_unlock(&st->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_aop_stream_stop);

/* ---- children, debugfs ---- */

static bool aop_child_ready(struct apple_aop *aop, struct device_node *np)
{
	const char *name;
	struct property *prop;
	bool ok = true;

	mutex_lock(&aop->svc_lock);
	of_property_for_each_string(np, "apple,services", prop, name)
		if (!aop_find_service(aop, name))
			ok = false;
	mutex_unlock(&aop->svc_lock);
	return ok;
}

static void aop_child_work(struct work_struct *work)
{
	struct apple_aop *aop = container_of(work, struct apple_aop, child_work);
	struct device_node *np;

	for_each_available_child_of_node(aop->dev->of_node, np) {
		if (of_node_check_flag(np, OF_POPULATED) || !aop_child_ready(aop, np))
			continue;
		if (!of_platform_device_create(np, NULL, aop->dev))
			dev_err(aop->dev, "could not create %pOFn\n", np);
	}
}

static int aop_services_show(struct seq_file *s, void *unused)
{
	struct apple_aop *aop = s->private;
	struct apple_aop_service *svc;
	int i;

	seq_printf(s, "state: %s\n", aop->crashed ? "crashed" : "running");
	seq_puts(s, "\nendpoint name             state     buffer  msgs     reports  cmds     errors\n");
	for (i = 0; i < AOP_NUM_EPS; i++) {
		struct aop_ep *ep = &aop->eps[i];

		if (ep->state == AOP_EP_ABSENT)
			continue;
		seq_printf(s, "%#-8x %-17s %-9s %#-7zx %-8llu %-8llu %-8llu %llu\n",
			   ep->num, aop_ep_name(ep), aop_ep_states[ep->state],
			   ep->buf_size, ep->n_msgs, ep->n_reports, ep->n_cmds,
			   ep->n_errors);
	}

	seq_puts(s, "\nservice           endpoint channel    id         flags      reports\n");
	mutex_lock(&aop->svc_lock);
	list_for_each_entry(svc, &aop->services, node)
		seq_printf(s, "%-17s %#-8x %#-10x %#-10x %#-10x %llu\n", svc->name,
			   svc->ep->num, svc->channel, svc->service_id, svc->flags,
			   svc->n_reports);
	mutex_unlock(&aop->svc_lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(aop_services);

/* ---- setup ---- */

int aop_epic_init(struct apple_aop *aop)
{
	int i, j;

	mutex_init(&aop->svc_lock);
	INIT_LIST_HEAD(&aop->services);
	INIT_WORK(&aop->child_work, aop_child_work);
	init_waitqueue_head(&aop->up_wq);

	for (i = 0; i < AOP_NUM_EPS; i++) {
		struct aop_ep *ep = &aop->eps[i];

		ep->aop = aop;
		ep->num = AOP_EP_FIRST + i;
		mutex_init(&ep->lock);
		init_completion(&ep->state_done);
		for (j = 0; j < AOP_MAX_CALLS; j++)
			init_completion(&ep->calls[j].done);
	}
	return 0;
}

static bool aop_eps_settled(struct apple_aop *aop)
{
	int i;

	if (aop->crashed)
		return true;
	for (i = 0; i < AOP_NUM_EPS; i++) {
		enum aop_ep_state s = READ_ONCE(aop->eps[i].state);

		if (s != AOP_EP_ABSENT && s != AOP_EP_UP && s != AOP_EP_FAILED)
			return false;
	}
	return true;
}

static void aop_log_summary(struct apple_aop *aop)
{
	struct apple_aop_service *svc;
	unsigned int up = 0, i;
	char *names, *p;
	size_t left = 512;

	for (i = 0; i < AOP_NUM_EPS; i++) {
		struct aop_ep *ep = &aop->eps[i];

		if (ep->state == AOP_EP_UP)
			up++;
		else if (ep->state != AOP_EP_ABSENT)
			dev_err(aop->dev, "endpoint %#x (%s) did not come up: %s\n",
				ep->num, aop_ep_name(ep), aop_ep_states[ep->state]);
	}

	names = kzalloc(left, GFP_KERNEL);
	p = names;
	mutex_lock(&aop->svc_lock);
	list_for_each_entry(svc, &aop->services, node) {
		int n;

		if (!names)
			break;
		n = scnprintf(p, left, "%s%s", p == names ? "" : " ", svc->name);
		p += n;
		left -= n;
	}
	mutex_unlock(&aop->svc_lock);
	dev_info(aop->dev, "%u of %u endpoints up, %u services: %s\n", up,
		 aop->n_eps, aop->n_services, names ?: "?");
	kfree(names);
}

int aop_epic_start(struct apple_aop *aop)
{
	long left;
	int i, ret;

	/* all of them: one left out blocks every later one */
	for (i = 0; i < AOP_NUM_EPS; i++) {
		struct aop_ep *ep = &aop->eps[i];

		ep->state = AOP_EP_STARTED;
		ret = apple_rtkit_start_ep(aop->rtk, ep->num);
		if (ret) {
			ep->state = AOP_EP_ABSENT;	/* not in the firmware's map */
			continue;
		}
		aop->n_eps++;
	}

	aop->debugfs = debugfs_create_dir(dev_name(aop->dev), NULL);
	debugfs_create_file("services", 0444, aop->debugfs, aop, &aop_services_fops);

	left = wait_event_timeout(aop->up_wq, aop_eps_settled(aop),
				  msecs_to_jiffies(AOP_EP_UP_TIMEOUT_MS));
	if (aop->crashed) {
		dev_err(aop->dev, "AOP crashed while starting its endpoints\n");
		return 0;
	}
	if (!left)
		dev_err(aop->dev, "endpoints not up after %u ms\n", AOP_EP_UP_TIMEOUT_MS);

	/* the announcements follow the start; give the services time to show */
	msleep(AOP_SERVICE_SETTLE_MS / 10);
	for (i = 0; i < 9; i++) {
		unsigned int n = READ_ONCE(aop->n_services);

		msleep(AOP_SERVICE_SETTLE_MS / 10);
		if (n && n == READ_ONCE(aop->n_services))
			break;
	}
	aop_log_summary(aop);
	schedule_work(&aop->child_work);

	/*
	 * Never fail from here on: the AOP runs and uses the buffers, which
	 * must stay; the errors above are in the log.
	 */
	return 0;
}

static int aop_ep_cmd(struct aop_ep *ep, u8 op, enum aop_ep_state from,
		      enum aop_ep_state via, enum aop_ep_state to)
{
	int ret;

	mutex_lock(&ep->lock);
	if (ep->state != from) {
		mutex_unlock(&ep->lock);
		return 0;
	}
	reinit_completion(&ep->state_done);
	ep->state = via;
	ret = aop_afk_send(ep, op, 0);
	if (ret)
		ep->state = from;	/* try again next time */
	mutex_unlock(&ep->lock);
	if (ret)
		return ret;

	if (!wait_for_completion_timeout(&ep->state_done,
					 msecs_to_jiffies(AOP_STOP_TIMEOUT_MS)) ||
	    READ_ONCE(ep->state) != to) {
		dev_warn(ep->aop->dev, "ep %#x (%s): no answer to %#x\n", ep->num,
			 aop_ep_name(ep), op);
		return -ETIMEDOUT;
	}
	return 0;
}

int aop_epic_suspend(struct apple_aop *aop)
{
	int i, ret = 0;

	for (i = AOP_NUM_EPS - 1; i >= 0; i--) {
		int err = aop_ep_cmd(&aop->eps[i], AFK_STOP, AOP_EP_UP,
				     AOP_EP_STOPPING, AOP_EP_STOPPED);

		ret = ret ?: err;
	}
	return ret;
}

int aop_epic_resume(struct apple_aop *aop)
{
	int i;

	for (i = 0; i < AOP_NUM_EPS; i++) {
		struct aop_ep *ep = &aop->eps[i];

		/* also those that did not answer the stop */
		if (ep->state == AOP_EP_STOPPING)
			ep->state = AOP_EP_STOPPED;
		aop_ep_cmd(ep, AFK_START, AOP_EP_STOPPED, AOP_EP_STARTING, AOP_EP_UP);
	}
	return 0;
}
