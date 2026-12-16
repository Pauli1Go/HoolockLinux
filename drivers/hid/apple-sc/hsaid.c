// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple iPad Smart Connector (draft): HSAID link on the UART and the
 * keyboard's HID endpoints.
 *
 * Reconstructed from iPadOS 24B156 (AppleOrion: AppleHSAIDSerial and the
 * framer AppleHSAIDStateManager; IOAccessoryManager:
 * IOAccessoryHSAIDBusTransport, IOAccessoryHSAIDBulkData,
 * IOAccessoryIDBusHIDDevice). Addresses in comments are kernel VAs of that
 * kernelcache. There is no bus capture: every byte layout here is from
 * disassembly and has not been seen on the wire.
 *
 * Link layer (UART, 1 Mbaud 8N1, one wire, the host hears its own bytes):
 *   host long:  FF x (P+1), 1E, LEN(be16), SEQ, ACK, CMD, data, CRC
 *   host ACK:   FF x (P+1), 0E, ACK, CRC
 *   accessory:  19 ... (long), 09 ACK CRC (short)
 * LEN counts CMD and data; CRC-8 (0x8c reflected, init 0xff) runs from the
 * header to the last data byte. Stop and wait: SEQ starts at 0, ACK is the
 * SEQ of the last good long packet (0xff before the first).
 *
 * Protocol: identification 0x80/0x81, bulk data info 0xb0/0xb1 (function
 * list, endpoint = index), endpoint traffic 0xbd (host), 0xbe (response),
 * 0xbc (unsolicited), 0xba (error). HID endpoints (functions 2 and 8):
 * 0x0c get descriptor -> 0x0d {VID be16, PID be16, country, descriptor},
 * 0x11 input report, 0x22 several reports, 0x01/0x02 get report, 0x10 set
 * report. Authentication (0x90..0x9d) is not done; whether the keyboard
 * needs it before it sends HID data is open.
 */
#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/hid.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/seq_file.h>
#include <linux/serdev.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include "apple-sc.h"

#define HSAID_BAUD		1000000	/* configureUART f6c40c: event 0x33 = 2 * baud */
#define HSAID_TXBUF		0x800	/* Orion queueTx limit incl. SYNC (f78954) */
#define HSAID_MAX_RX		0x3f9	/* host receive limit, CMD + data (0xfffffff00980dce4) */
#define HSAID_MAX_EP		8
#define HSAID_HDR_HOST		0x0e
#define HSAID_HDR_ACC		0x09
#define HSAID_HDR_LONG		0x10
#define HSAID_HDR_FMT		GENMASK(5, 4)
#define HSAID_HDR_SEQRESET	BIT(6)

/* Commands (byte 5 of a long packet) */
#define HSAID_CMD_IDENT		0x80
#define HSAID_CMD_IDENT_RET	0x81
#define HSAID_CMD_BD_INFO	0xb0
#define HSAID_CMD_BD_INFO_RET	0xb1
#define HSAID_CMD_BD_ERROR	0xba
#define HSAID_CMD_BD_DATA	0xbc
#define HSAID_CMD_BD_XFER	0xbd
#define HSAID_CMD_BD_RESP	0xbe

/* Endpoint commands of IOAccessoryIDBusHIDDevice */
#define HSAID_EP_GET_REPORT	0x01
#define HSAID_EP_GET_REPORT_RET	0x02
#define HSAID_EP_GET_DESC	0x0c
#define HSAID_EP_GET_DESC_RET	0x0d
#define HSAID_EP_SET_REPORT	0x10
#define HSAID_EP_REPORT		0x11
#define HSAID_EP_REPORTS	0x22

#define HSAID_FN_HID		2	/* "Bulk Data HID" */
#define HSAID_FN_HID_INPUT	8	/* "Bulk Data HID Input" */

static unsigned int retx_ms = 30;
module_param(retx_ms, uint, 0644);
MODULE_PARM_DESC(retx_ms, "Retransmit after this many ms without ACK (iPadOS: 10)");

static unsigned int partial_ms = 20;
module_param(partial_ms, uint, 0644);
MODULE_PARM_DESC(partial_ms, "Drop a packet not complete this many ms after its SYNC (iPadOS: 1)");

static unsigned int buserr_ms = 10;
module_param(buserr_ms, uint, 0644);
MODULE_PARM_DESC(buserr_ms, "Wait this many ms after a link error (break) before resending");

static unsigned int max_errors = 50;
module_param(max_errors, uint, 0644);
MODULE_PARM_DESC(max_errors, "Give the link up after this many errors in a row (iPadOS: no limit)");

static bool echo = true;
module_param(echo, bool, 0644);
MODULE_PARM_DESC(echo, "Expect our own bytes back on the shared wire (iPadOS does)");

static unsigned int break_us = 10;
module_param(break_us, uint, 0644);
MODULE_PARM_DESC(break_us, "Length of a link break in us (the iPadOS unit is not certain)");

struct hsaid_cmd {
	struct list_head node;
	struct completion *acked;	/* completed when the accessory ACKs it */
	int *status;
	u16 len;			/* CMD + data */
	u8 buf[];			/* CMD, data */
};

struct apple_hsaid;

struct hsaid_ep {
	struct apple_hsaid *hsaid;
	u8 id;
	u16 function;
	u8 *desc;			/* 0x0d payload: VID, PID, country, descriptor */
	size_t desc_len;
	struct hid_device *hid;

	/* one outstanding get report */
	struct completion req_done;
	u8 req_cmd;
	int req_status;
	u8 *req_buf;
	size_t req_len;
};

enum hsaid_rx_state {
	RX_IDLE, RX_HDR, RX_LENHI, RX_LENLO, RX_BODY, RX_CRC, RX_RESYNC,
};

struct hsaid_stats {
	unsigned long tx_data, tx_ack, retx, rx_long, rx_short, rx_ping, rx_dup;
	unsigned long crc_err, echo_err, echo_timeout, partial, nonsync, bad_hdr;
	unsigned long bus_err, breaks;
};

struct apple_hsaid {
	struct serdev_device *serdev;
	struct device *dev;
	struct apple_orion *orion;
	struct workqueue_struct *wq;

	struct mutex lock;		/* everything below */
	struct work_struct state_work;
	bool want_up;
	unsigned int want_gen, gen;
	unsigned int want_preamble, want_max_tx;
	bool up;
	bool opened;
	bool suspended;			/* no link until resume */
	unsigned int preamble;
	unsigned int max_tx;

	/* ARQ (IOAccessoryHSAIDBusTransport, enable block 0xfffffff00987bc8c) */
	u8 tx_seq, rx_last, ack_sent;
	struct list_head txq;
	struct hsaid_cmd *pending;	/* sent, not ACKed */
	bool pending_resend;
	bool bus_err;
	unsigned int errors;
	struct delayed_work retx_work;
	struct delayed_work buserr_work;
	struct delayed_work partial_work;
	u32 tx_id;			/* counts transmissions */
	u32 rx_id;			/* counts received SYNCs */
	u32 retx_id;			/* tx_id the retransmit timer belongs to */
	u32 partial_id;			/* tx_id or rx_id of the partial timer */
	bool partial_echo;

	/* transmission in flight, waiting for its echo */
	u8 txbuf[HSAID_TXBUF];
	size_t txlen, echo_idx;
	bool echoing;
	bool echo_data;
	u8 echo_ack;
	bool own_break;

	/* RX framer (f78b20) */
	enum hsaid_rx_state rxst;
	u8 rx[HSAID_MAX_RX + 8];
	size_t rxi, rxtotal;
	u8 pkt[HSAID_MAX_RX + 8];	/* CMD + data for dispatch; receive_buf is serialized */

	/* protocol */
	struct delayed_work info_work;
	unsigned int info_tries;
	bool have_info;
	unsigned int n_ep;
	struct hsaid_ep ep[HSAID_MAX_EP];
	struct work_struct hid_work;
	struct mutex hid_lock;		/* ep[].hid for input reports */

	struct hsaid_stats st;
	struct dentry *debugfs;
};

/* ---------------------------------------------------------------------- */
/* Transmit                                                                */

static size_t hsaid_build_long(struct apple_hsaid *hsaid, u8 *o, const struct hsaid_cmd *c,
			       u8 seq, u8 ack)
{
	size_t h = hsaid->preamble + 1;

	/* TxPacket init 0xfffffff00985f808, setData 0xfffffff0097be408 */
	memset(o, 0xff, h);
	o[h] = HSAID_HDR_HOST | HSAID_HDR_LONG;
	put_unaligned_be16(c->len, &o[h + 1]);
	o[h + 3] = seq;
	o[h + 4] = ack;
	memcpy(&o[h + 5], c->buf, c->len);
	o[h + 5 + c->len] = apple_sc_crc8(&o[h], c->len + 5);
	return h + c->len + 6;
}

static size_t hsaid_build_ack(struct apple_hsaid *hsaid, u8 *o, u8 ack)
{
	size_t h = hsaid->preamble + 1;

	/* AckPacket 0xfffffff00985bcbc, setACK 0xfffffff0097b8d4c */
	memset(o, 0xff, h);
	o[h] = HSAID_HDR_HOST;
	o[h + 1] = ack;
	o[h + 2] = apple_sc_crc8(&o[h], 2);
	return h + 3;
}

static void hsaid_bus_error(struct apple_hsaid *hsaid, const char *why);
static void hsaid_tx_done(struct apple_hsaid *hsaid);

static void hsaid_send_break(struct apple_hsaid *hsaid)
{
	/* AppleHSAIDSerial::sendBreak f6d0f4 */
	hsaid->own_break = true;
	hsaid->st.breaks++;
	if (serdev_device_break_ctl(hsaid->serdev, -1) == 0) {
		udelay(break_us);
		serdev_device_break_ctl(hsaid->serdev, 0);
	}
}

static void hsaid_write(struct apple_hsaid *hsaid, size_t len, bool data, u8 ack)
{
	int ret;

	hsaid->tx_id++;
	hsaid->txlen = len;
	hsaid->echo_idx = 0;
	hsaid->echoing = true;
	hsaid->echo_data = data;
	hsaid->echo_ack = ack;

	ret = serdev_device_write_buf(hsaid->serdev, hsaid->txbuf, len);
	if (ret != (int)len) {
		dev_err_ratelimited(hsaid->dev, "UART write %zu: %d\n", len, ret);
		hsaid->echoing = false;
		hsaid_bus_error(hsaid, "write");
		return;
	}

	if (!echo) {
		hsaid_tx_done(hsaid);
		return;
	}
	/* Our bytes come back; give up if they do not (1 us per bit) */
	hsaid->partial_echo = true;
	hsaid->partial_id = hsaid->tx_id;
	mod_delayed_work(hsaid->wq, &hsaid->partial_work,
			 msecs_to_jiffies(partial_ms + len / 50));
}

static void hsaid_kick_tx(struct apple_hsaid *hsaid)
{
	struct hsaid_cmd *c;
	size_t len;

	if (!hsaid->up || hsaid->echoing || hsaid->bus_err)
		return;

	if (hsaid->pending && hsaid->pending_resend) {
		/* same SEQ, current ACK (generateACK 0xfffffff00980e498) */
		hsaid->pending_resend = false;
		hsaid->st.retx++;
		len = hsaid_build_long(hsaid, hsaid->txbuf, hsaid->pending,
				       hsaid->tx_seq, hsaid->rx_last);
		hsaid_write(hsaid, len, true, hsaid->rx_last);
		return;
	}

	if (!hsaid->pending && !list_empty(&hsaid->txq)) {
		/* transmitNextPacket 0xfffffff00980db5c: SEQ incremented first */
		c = list_first_entry(&hsaid->txq, struct hsaid_cmd, node);
		list_del(&c->node);
		hsaid->pending = c;
		hsaid->tx_seq++;
		hsaid->st.tx_data++;
		len = hsaid_build_long(hsaid, hsaid->txbuf, c, hsaid->tx_seq, hsaid->rx_last);
		hsaid_write(hsaid, len, true, hsaid->rx_last);
		return;
	}

	if (hsaid->ack_sent != hsaid->rx_last) {
		/* transmitACK 0xfffffff00980e1c4 */
		hsaid->st.tx_ack++;
		len = hsaid_build_ack(hsaid, hsaid->txbuf, hsaid->rx_last);
		hsaid_write(hsaid, len, false, hsaid->rx_last);
	}
}

/* echo complete (transmitComplete 0xfffffff00987c318) */
static void hsaid_tx_done(struct apple_hsaid *hsaid)
{
	hsaid->echoing = false;
	cancel_delayed_work(&hsaid->partial_work);
	hsaid->ack_sent = hsaid->echo_ack;
	if (hsaid->echo_data && hsaid->pending) {
		hsaid->retx_id = hsaid->tx_id;
		mod_delayed_work(hsaid->wq, &hsaid->retx_work, msecs_to_jiffies(retx_ms));
	}
	hsaid_kick_tx(hsaid);
}

static void hsaid_free_cmd(struct hsaid_cmd *c, int status)
{
	if (c->status)
		*c->status = status;
	if (c->acked)
		complete(c->acked);
	kfree(c);
}

static void hsaid_flush_tx(struct apple_hsaid *hsaid, int status)
{
	struct hsaid_cmd *c, *tmp;

	if (hsaid->pending)
		hsaid_free_cmd(hsaid->pending, status);
	hsaid->pending = NULL;
	list_for_each_entry_safe(c, tmp, &hsaid->txq, node) {
		list_del(&c->node);
		hsaid_free_cmd(c, status);
	}
}

/* Queue a command; lock held. */
static int hsaid_queue(struct apple_hsaid *hsaid, const u8 *buf, size_t len,
		       struct completion *acked, int *status)
{
	struct hsaid_cmd *c;

	if (!hsaid->up)
		return -ENOTCONN;
	/* outputCommand 0xfffffff00987c024: no fragmentation */
	if (!len || len > hsaid->max_tx || len + hsaid->preamble + 7 > HSAID_TXBUF)
		return -EMSGSIZE;

	c = kmalloc(struct_size(c, buf, len), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->acked = acked;
	c->status = status;
	c->len = len;
	memcpy(c->buf, buf, len);
	list_add_tail(&c->node, &hsaid->txq);
	hsaid_kick_tx(hsaid);
	return 0;
}

static void hsaid_received_ack(struct apple_hsaid *hsaid, u8 ack)
{
	/* receivedACK 0xfffffff00980e2b4 */
	if (!hsaid->pending || ack != hsaid->tx_seq)
		return;
	cancel_delayed_work(&hsaid->retx_work);
	hsaid_free_cmd(hsaid->pending, 0);
	hsaid->pending = NULL;
	hsaid->pending_resend = false;
}

static void hsaid_generate_ack(struct apple_hsaid *hsaid)
{
	/* a pending packet carries the new ACK, otherwise a short ACK */
	if (hsaid->pending)
		hsaid->pending_resend = true;
	hsaid_kick_tx(hsaid);
}

static void hsaid_exit_bus_error(struct apple_hsaid *hsaid)
{
	/* exitBusError 0xfffffff00980ea04 */
	if (!hsaid->want_up)
		return;
	cancel_delayed_work(&hsaid->buserr_work);
	hsaid->bus_err = false;
	if (hsaid->pending)
		hsaid->pending_resend = true;
	hsaid_kick_tx(hsaid);
}

static void hsaid_bus_error(struct apple_hsaid *hsaid, const char *why)
{
	/* setBusErrorState block 0xfffffff00987c46c */
	hsaid->st.bus_err++;
	dev_dbg(hsaid->dev, "link error: %s\n", why);
	if (++hsaid->errors >= max_errors) {
		dev_err(hsaid->dev, "%u link errors in a row (last: %s), giving up\n",
			hsaid->errors, why);
		hsaid->errors = 0;
		hsaid->want_up = false;
		hsaid->bus_err = true;
		apple_orion_link_failed(hsaid->orion);
		return;
	}
	if (hsaid->bus_err)
		return;		/* the timer runs from the first error on */
	cancel_delayed_work(&hsaid->retx_work);
	hsaid->bus_err = true;
	/* drop what is still queued for the wire, then break */
	serdev_device_write_flush(hsaid->serdev);
	hsaid->echoing = false;
	hsaid_send_break(hsaid);
	queue_delayed_work(hsaid->wq, &hsaid->buserr_work, msecs_to_jiffies(buserr_ms));
}

/* ---------------------------------------------------------------------- */
/* Receive                                                                 */

static void hsaid_rx_start(struct apple_hsaid *hsaid)
{
	hsaid->rxst = RX_HDR;
	hsaid->rx_id++;
	hsaid->partial_echo = false;
	hsaid->partial_id = hsaid->rx_id;
	mod_delayed_work(hsaid->wq, &hsaid->partial_work, msecs_to_jiffies(partial_ms));
}

/* Returns true if rx[0..rxi) holds a complete packet; lock held. */
static bool hsaid_rx_byte(struct apple_hsaid *hsaid, u8 b)
{
	if (hsaid->echoing) {
		/* state 6 (f79158): compare with what we sent, SYNC included */
		if (b != hsaid->txbuf[hsaid->echo_idx]) {
			hsaid->st.echo_err++;
			hsaid->echoing = false;
			cancel_delayed_work(&hsaid->partial_work);
			hsaid->rxst = RX_RESYNC;
			hsaid_bus_error(hsaid, "echo differs from what was sent");
			return false;
		}
		if (++hsaid->echo_idx == hsaid->txlen) {
			hsaid->rxst = RX_IDLE;
			hsaid_tx_done(hsaid);
		}
		return false;
	}

	switch (hsaid->rxst) {
	case RX_IDLE:
		if (b == 0xff) {
			hsaid_rx_start(hsaid);
		} else if (b == 0x00 && hsaid->own_break) {
			hsaid->own_break = false;	/* our break read back */
		} else {
			hsaid->st.nonsync++;
			hsaid->rxst = RX_RESYNC;
			hsaid_bus_error(hsaid, "non-SYNC byte while idle");
		}
		break;
	case RX_HDR:
		if (b == 0xff)
			break;
		if ((b & 0x0f) != HSAID_HDR_ACC) {
			hsaid->st.bad_hdr++;
			hsaid->rxst = RX_RESYNC;
			cancel_delayed_work(&hsaid->partial_work);
			hsaid_bus_error(hsaid, "invalid header");
			break;
		}
		hsaid->rx[0] = b;
		hsaid->rxi = 1;
		if (!(b & HSAID_HDR_FMT)) {
			hsaid->rxtotal = 3;
			hsaid->rxst = RX_BODY;
		} else {
			hsaid->rxst = RX_LENHI;
		}
		break;
	case RX_LENHI:
		hsaid->rx[hsaid->rxi++] = b;
		hsaid->rxst = RX_LENLO;
		break;
	case RX_LENLO:
		hsaid->rx[hsaid->rxi++] = b;
		hsaid->rxtotal = get_unaligned_be16(&hsaid->rx[1]) + 6;
		if (hsaid->rxtotal > sizeof(hsaid->rx)) {
			hsaid->rxst = RX_RESYNC;
			cancel_delayed_work(&hsaid->partial_work);
			hsaid_bus_error(hsaid, "packet too long");
			break;
		}
		hsaid->rxst = RX_BODY;
		break;
	case RX_BODY:
		hsaid->rx[hsaid->rxi++] = b;
		if (hsaid->rxi == hsaid->rxtotal - 1)
			hsaid->rxst = RX_CRC;
		break;
	case RX_CRC:
		cancel_delayed_work(&hsaid->partial_work);
		if (apple_sc_crc8(hsaid->rx, hsaid->rxi) != b) {
			hsaid->st.crc_err++;
			hsaid->rxst = RX_RESYNC;
			hsaid_bus_error(hsaid, "invalid CRC");
			break;
		}
		hsaid->rx[hsaid->rxi++] = b;
		hsaid->rxst = RX_IDLE;
		return true;
	case RX_RESYNC:
		if (b == 0xff)
			hsaid_rx_start(hsaid);
		else if (b == 0x00)
			hsaid->own_break = false;	/* our break read back */
		break;
	}
	return false;
}

/*
 * A complete packet in hsaid->rx; lock held. Returns the length of CMD and
 * data to dispatch (copied to out), or 0.
 */
static size_t hsaid_rx_packet(struct apple_hsaid *hsaid, u8 *out)
{
	u8 *r = hsaid->rx;
	size_t len;

	/* receiveData 0xfffffff00987c1d4 */
	hsaid->errors = 0;
	if (hsaid->bus_err)
		hsaid_exit_bus_error(hsaid);	/* not after giving up (want_up) */

	if (!(r[0] & HSAID_HDR_FMT)) {
		hsaid->st.rx_short++;
		hsaid_received_ack(hsaid, r[1]);
		hsaid_kick_tx(hsaid);
		return 0;
	}
	if ((r[0] & HSAID_HDR_FMT) != HSAID_HDR_LONG) {
		dev_dbg(hsaid->dev, "fragmented packets not supported\n");
		return 0;
	}

	/* receiveLongFormPacket 0xfffffff00980e6f8 */
	len = get_unaligned_be16(&r[1]);
	if (!(r[0] & HSAID_HDR_SEQRESET) && r[3] != (u8)(hsaid->rx_last + 1)) {
		hsaid->st.rx_dup++;
		hsaid->ack_sent = ~hsaid->rx_last;	/* force a fresh ACK */
		hsaid_generate_ack(hsaid);
		return 0;
	}
	hsaid->rx_last = r[3];
	hsaid->st.rx_long++;
	hsaid_received_ack(hsaid, r[4]);
	hsaid_generate_ack(hsaid);

	if (!len) {
		hsaid->st.rx_ping++;
		return 0;
	}
	memcpy(out, &r[5], len);
	return len;
}

static void hsaid_dispatch(struct apple_hsaid *hsaid, const u8 *p, size_t len,
			   unsigned int gen);

/* lock held: the packet of link generation gen still belongs to this link */
static bool hsaid_current(struct apple_hsaid *hsaid, unsigned int gen)
{
	return hsaid->up && hsaid->gen == gen;
}

static size_t hsaid_receive_buf(struct serdev_device *serdev, const u8 *data, size_t count)
{
	struct apple_hsaid *hsaid = serdev_device_get_drvdata(serdev);
	u8 *pkt = hsaid->pkt;
	unsigned int gen;
	size_t i = 0, n;

	while (i < count) {
		n = 0;
		mutex_lock(&hsaid->lock);
		if (!hsaid->up) {
			mutex_unlock(&hsaid->lock);
			break;
		}
		while (i < count && !n)
			if (hsaid_rx_byte(hsaid, data[i++]))
				n = hsaid_rx_packet(hsaid, pkt);
		gen = hsaid->gen;
		mutex_unlock(&hsaid->lock);

		if (n)
			hsaid_dispatch(hsaid, pkt, n, gen);
	}

	return count;
}

static void hsaid_retx_timeout(struct work_struct *work)
{
	struct apple_hsaid *hsaid = container_of(to_delayed_work(work),
						 struct apple_hsaid, retx_work);

	guard(mutex)(&hsaid->lock);
	/* stale if the packet was ACKed or something was sent meanwhile */
	if (hsaid->up && hsaid->pending && !hsaid->echoing && hsaid->retx_id == hsaid->tx_id)
		hsaid_bus_error(hsaid, "no ACK received");
}

static void hsaid_buserr_timeout(struct work_struct *work)
{
	struct apple_hsaid *hsaid = container_of(to_delayed_work(work),
						 struct apple_hsaid, buserr_work);

	guard(mutex)(&hsaid->lock);
	if (hsaid->up && hsaid->bus_err && hsaid->want_up)
		hsaid_exit_bus_error(hsaid);
}

static void hsaid_partial_timeout(struct work_struct *work)
{
	struct apple_hsaid *hsaid = container_of(to_delayed_work(work),
						 struct apple_hsaid, partial_work);

	guard(mutex)(&hsaid->lock);
	if (!hsaid->up)
		return;
	if (hsaid->partial_echo) {
		if (!hsaid->echoing || hsaid->partial_id != hsaid->tx_id)
			return;		/* stale */
		hsaid->st.echo_timeout++;
		hsaid->echoing = false;
		hsaid->rxst = RX_RESYNC;
		hsaid_bus_error(hsaid, "no echo of the sent bytes");
	} else if (hsaid->rxst != RX_IDLE && hsaid->rxst != RX_RESYNC &&
		   hsaid->partial_id == hsaid->rx_id) {
		hsaid->st.partial++;
		hsaid->rxst = RX_RESYNC;
		hsaid_bus_error(hsaid, "receive timeout");
	}
}

/* ---------------------------------------------------------------------- */
/* Protocol                                                                 */

static void hsaid_send_info(struct apple_hsaid *hsaid)
{
	static const u8 info[] = { HSAID_CMD_BD_INFO, 0x00 };

	/* _startIDBusInfoInternal 0xfffffff00984e56c, retried every 100 ms */
	hsaid->info_tries++;
	if (hsaid_queue(hsaid, info, sizeof(info), NULL, NULL) == 0)
		queue_delayed_work(hsaid->wq, &hsaid->info_work, msecs_to_jiffies(100));
}

static void hsaid_info_timeout(struct work_struct *work)
{
	struct apple_hsaid *hsaid = container_of(to_delayed_work(work),
						 struct apple_hsaid, info_work);

	guard(mutex)(&hsaid->lock);
	if (!hsaid->up || hsaid->have_info)
		return;
	if (hsaid->info_tries >= 10) {
		dev_warn(hsaid->dev, "no bulk data info (0xb1) after %u requests; authentication may be needed first\n",
			 hsaid->info_tries);
		return;
	}
	/* only one request in the queue at a time */
	if (hsaid->pending || !list_empty(&hsaid->txq))
		queue_delayed_work(hsaid->wq, &hsaid->info_work, msecs_to_jiffies(100));
	else
		hsaid_send_info(hsaid);
}

static const char * const hsaid_ident_names[] = {
	"manufacturer", "model", "name", "serial number", "firmware", "hardware",
};

static void hsaid_ident(struct apple_hsaid *hsaid, const u8 *p, size_t len)
{
	if (len < 1)
		return;
	if (p[0] >= ARRAY_SIZE(hsaid_ident_names)) {
		dev_dbg(hsaid->dev, "identification %u: %*pE\n", p[0], (int)len - 1, p + 1);
		return;
	}
	/* the serial number only at debug level */
	if (p[0] == 3)
		dev_dbg(hsaid->dev, "accessory %s: %*pE\n", hsaid_ident_names[p[0]],
			(int)len - 1, p + 1);
	else
		dev_info(hsaid->dev, "accessory %s: %*pE\n", hsaid_ident_names[p[0]],
			 (int)len - 1, p + 1);
}

static void hsaid_bd_info(struct apple_hsaid *hsaid, const u8 *p, size_t len,
			  unsigned int gen)
{
	unsigned int k;
	u8 req[3];

	/* 0xb1 handler 0xfffffff00984f160: version, be16 function per endpoint */
	guard(mutex)(&hsaid->lock);
	if (!hsaid_current(hsaid, gen) || hsaid->have_info || len < 1)
		return;
	hsaid->have_info = true;
	cancel_delayed_work(&hsaid->info_work);

	hsaid->n_ep = min_t(unsigned int, (len - 1) / 2, HSAID_MAX_EP);
	dev_info(hsaid->dev, "bulk data version %u, %zu endpoints\n", p[0], (len - 1) / 2);
	for (k = 0; k < hsaid->n_ep; k++) {
		struct hsaid_ep *ep = &hsaid->ep[k];

		ep->function = get_unaligned_be16(&p[1 + 2 * k]);
		dev_info(hsaid->dev, "endpoint %u: function %u\n", k, ep->function);
		if (ep->function != HSAID_FN_HID && ep->function != HSAID_FN_HID_INPUT)
			continue;
		/* IOAccessoryIDBusHIDDevice start 0xfffffff0097f313c */
		req[0] = HSAID_CMD_BD_XFER;
		req[1] = HSAID_EP_GET_DESC;
		req[2] = k;
		hsaid_queue(hsaid, req, sizeof(req), NULL, NULL);
	}
}

static void hsaid_ep_finish_req(struct hsaid_ep *ep, u8 cmd, const u8 *p, size_t n, int status)
{
	if (!ep->req_cmd || ep->req_cmd != cmd)
		return;
	ep->req_status = status;
	if (!status && ep->req_buf) {
		n = min(n, ep->req_len);
		memcpy(ep->req_buf, p, n);
		ep->req_len = n;
	}
	ep->req_cmd = 0;
	complete(&ep->req_done);
}

static void hsaid_ep_response(struct apple_hsaid *hsaid, struct hsaid_ep *ep, u8 cmd,
			      const u8 *p, size_t n, unsigned int gen)
{
	guard(mutex)(&hsaid->lock);
	if (!hsaid_current(hsaid, gen))
		return;

	switch (cmd) {
	case HSAID_EP_GET_DESC_RET:
		/* 0xfffffff0097f35f4: VID be16, PID be16, country, descriptor */
		if (n < 6 || ep->desc) {
			dev_warn(hsaid->dev, "endpoint %u: bad descriptor response (%zu bytes)\n",
				 ep->id, n);
			return;
		}
		ep->desc = kmemdup(p, n, GFP_KERNEL);
		if (!ep->desc)
			return;
		ep->desc_len = n;
		dev_info(hsaid->dev, "endpoint %u: HID %04x:%04x, country %u, descriptor %zu bytes\n",
			 ep->id, get_unaligned_be16(p), get_unaligned_be16(p + 2), p[4], n - 5);
		/* not on hsaid->wq: HID probing may block in raw_request */
		queue_work(system_freezable_wq, &hsaid->hid_work);
		break;
	case HSAID_EP_GET_REPORT_RET:
		hsaid_ep_finish_req(ep, HSAID_EP_GET_REPORT, p, n, 0);
		break;
	default:
		dev_dbg(hsaid->dev, "endpoint %u: response 0x%02x, %zu bytes\n", ep->id, cmd, n);
	}
}

static void hsaid_ep_error(struct apple_hsaid *hsaid, struct hsaid_ep *ep, u8 code,
			   unsigned int gen)
{
	guard(mutex)(&hsaid->lock);
	if (!hsaid_current(hsaid, gen))
		return;

	/* 0xfffffff00984f904: 1 not found, 2 unsupported, 3 no device, 4 bad argument */
	dev_warn(hsaid->dev, "endpoint %u: error 0x%02x\n", ep->id, code);
	if (ep->req_cmd)
		hsaid_ep_finish_req(ep, ep->req_cmd, NULL, 0, -EIO);
}

static void hsaid_input(struct apple_hsaid *hsaid, struct hsaid_ep *ep, const u8 *p, size_t n)
{
	guard(mutex)(&hsaid->hid_lock);

	if (ep->hid && n)
		hid_input_report(ep->hid, HID_INPUT_REPORT, (u8 *)p, n, 1);
}

static void hsaid_ep_data(struct apple_hsaid *hsaid, struct hsaid_ep *ep, u8 cmd,
			  const u8 *p, size_t n)
{
	size_t l;

	switch (cmd) {
	case HSAID_EP_REPORT:
		/* one report, unchanged (0xfffffff0097f3b4c) */
		hsaid_input(hsaid, ep, p, n);
		break;
	case HSAID_EP_REPORTS:
		/* entries of [length][length - 1 bytes], length >= 3 */
		while (n) {
			l = p[0];
			if (l < 3 || l > n)
				break;
			hsaid_input(hsaid, ep, p + 1, l - 1);
			p += l;
			n -= l;
		}
		break;
	default:
		dev_dbg(hsaid->dev, "endpoint %u: data 0x%02x, %zu bytes\n", ep->id, cmd, n);
	}
}

static void hsaid_dispatch(struct apple_hsaid *hsaid, const u8 *p, size_t len,
			   unsigned int gen)
{
	u8 cmd = p[0];
	struct hsaid_ep *ep;

	p++;
	len--;

	switch (cmd) {
	case HSAID_CMD_IDENT_RET:
		hsaid_ident(hsaid, p, len);
		return;
	case HSAID_CMD_BD_INFO_RET:
		hsaid_bd_info(hsaid, p, len, gen);
		return;
	case HSAID_CMD_BD_RESP:
	case HSAID_CMD_BD_DATA:
	case HSAID_CMD_BD_ERROR:
		/* [0] endpoint command or error code, [1] endpoint */
		if (len < 2 || p[1] >= HSAID_MAX_EP) {
			dev_dbg(hsaid->dev, "bulk data 0x%02x: bad packet (%zu bytes)\n", cmd, len);
			return;
		}
		ep = &hsaid->ep[p[1]];
		if (cmd == HSAID_CMD_BD_RESP)
			hsaid_ep_response(hsaid, ep, p[0], p + 2, len - 2, gen);
		else if (cmd == HSAID_CMD_BD_DATA)
			hsaid_ep_data(hsaid, ep, p[0], p + 2, len - 2);
		else
			hsaid_ep_error(hsaid, ep, p[0], gen);
		return;
	case 0x91: case 0x93: case 0x97: case 0x99: case 0x9b: case 0x9d:
		dev_dbg(hsaid->dev, "authentication response 0x%02x ignored\n", cmd);
		return;
	default:
		dev_dbg(hsaid->dev, "unknown command 0x%02x, %zu bytes\n", cmd, len);
	}
}

/* ---------------------------------------------------------------------- */
/* HID                                                                      */

static int hsaid_hid_start(struct hid_device *hid)
{
	return 0;
}

static void hsaid_hid_stop(struct hid_device *hid)
{
}

static int hsaid_hid_open(struct hid_device *hid)
{
	return 0;
}

static void hsaid_hid_close(struct hid_device *hid)
{
}

static int hsaid_hid_parse(struct hid_device *hid)
{
	struct hsaid_ep *ep = hid->driver_data;

	return hid_parse_report(hid, ep->desc + 5, ep->desc_len - 5);
}

/* Send an endpoint command and wait for the link ACK; returns 0 or an error. */
static int hsaid_ep_send(struct hsaid_ep *ep, const u8 *buf, size_t len)
{
	struct apple_hsaid *hsaid = ep->hsaid;
	DECLARE_COMPLETION_ONSTACK(acked);
	int status = -EINPROGRESS, ret;

	mutex_lock(&hsaid->lock);
	ret = hsaid_queue(hsaid, buf, len, &acked, &status);
	mutex_unlock(&hsaid->lock);
	if (ret)
		return ret;

	if (!wait_for_completion_timeout(&acked, msecs_to_jiffies(1000))) {
		/* the command stays queued; it completes into nothing */
		mutex_lock(&hsaid->lock);
		if (hsaid->pending && hsaid->pending->acked == &acked) {
			hsaid->pending->acked = NULL;
			hsaid->pending->status = NULL;
		} else {
			struct hsaid_cmd *c;

			list_for_each_entry(c, &hsaid->txq, node)
				if (c->acked == &acked) {
					c->acked = NULL;
					c->status = NULL;
				}
		}
		mutex_unlock(&hsaid->lock);
		/* it may have completed meanwhile */
		if (completion_done(&acked))
			return status;
		return -ETIMEDOUT;
	}
	return status;
}

static int hsaid_hid_raw_request(struct hid_device *hid, unsigned char reportnum,
				 __u8 *buf, size_t len, unsigned char rtype, int reqtype)
{
	struct hsaid_ep *ep = hid->driver_data;
	struct apple_hsaid *hsaid = ep->hsaid;
	u8 *req;
	size_t n, off;
	int ret;

	if (!len)
		return -EINVAL;

	req = kmalloc(len + 5, GFP_KERNEL);
	if (!req)
		return -ENOMEM;
	req[0] = HSAID_CMD_BD_XFER;
	req[2] = ep->id;
	req[3] = rtype + 1;	/* IOHIDReportType + 1: input 1, output 2, feature 3 */
	req[4] = reportnum;

	switch (reqtype) {
	case HID_REQ_GET_REPORT:
		/* 0xfffffff0097f4ca4 */
		req[1] = HSAID_EP_GET_REPORT;
		/* the answer brings the report ID only for numbered reports (derived) */
		off = reportnum ? 0 : 1;
		buf[0] = reportnum;
		mutex_lock(&hsaid->lock);
		if (ep->req_cmd) {
			mutex_unlock(&hsaid->lock);
			ret = -EBUSY;
			break;
		}
		reinit_completion(&ep->req_done);
		ep->req_cmd = HSAID_EP_GET_REPORT;
		ep->req_buf = buf + off;
		ep->req_len = len - off;
		mutex_unlock(&hsaid->lock);

		ret = hsaid_ep_send(ep, req, 5);
		if (!ret && !wait_for_completion_timeout(&ep->req_done, msecs_to_jiffies(1000)))
			ret = -ETIMEDOUT;

		mutex_lock(&hsaid->lock);
		if (ep->req_cmd) {
			ep->req_cmd = 0;
			if (!ret)
				ret = -ETIMEDOUT;
		} else if (!ret) {
			ret = ep->req_status;
		}
		n = ep->req_len;
		ep->req_buf = NULL;
		mutex_unlock(&hsaid->lock);
		if (!ret)
			ret = n + off;
		break;
	case HID_REQ_SET_REPORT:
		/* 0xfffffff0097f5168: type, ID, report bytes (with the ID if numbered) */
		req[1] = HSAID_EP_SET_REPORT;
		off = reportnum ? 0 : 1;
		n = len - off;
		memcpy(req + 5, buf + off, n);
		ret = hsaid_ep_send(ep, req, n + 5);
		if (!ret)
			ret = len;
		break;
	default:
		ret = -EIO;
	}

	kfree(req);
	return ret;
}

static int hsaid_hid_output_report(struct hid_device *hid, __u8 *buf, size_t len)
{
	return hsaid_hid_raw_request(hid, buf[0], buf, len, HID_OUTPUT_REPORT,
				     HID_REQ_SET_REPORT);
}

static const struct hid_ll_driver hsaid_hid_ll_driver = {
	.start = hsaid_hid_start,
	.stop = hsaid_hid_stop,
	.open = hsaid_hid_open,
	.close = hsaid_hid_close,
	.parse = hsaid_hid_parse,
	.raw_request = hsaid_hid_raw_request,
	.output_report = hsaid_hid_output_report,
};

static void hsaid_hid_work(struct work_struct *work)
{
	struct apple_hsaid *hsaid = container_of(work, struct apple_hsaid, hid_work);
	struct hid_device *hid;
	struct hsaid_ep *ep;
	unsigned int k;
	int ret;

	for (k = 0; k < HSAID_MAX_EP; k++) {
		ep = &hsaid->ep[k];

		mutex_lock(&hsaid->lock);
		if (!hsaid->up || !ep->desc || ep->hid) {
			mutex_unlock(&hsaid->lock);
			continue;
		}
		mutex_unlock(&hsaid->lock);

		hid = hid_allocate_device();
		if (IS_ERR(hid))
			return;
		hid->ll_driver = &hsaid_hid_ll_driver;
		hid->driver_data = ep;
		hid->dev.parent = hsaid->dev;
		hid->bus = BUS_HOST;
		hid->vendor = get_unaligned_be16(ep->desc);
		hid->product = get_unaligned_be16(ep->desc + 2);
		hid->country = ep->desc[4];
		snprintf(hid->name, sizeof(hid->name), "Apple Smart Connector %04X:%04X",
			 hid->vendor, hid->product);
		snprintf(hid->phys, sizeof(hid->phys), "%s/ep%u", dev_name(hsaid->dev), k);

		ret = hid_add_device(hid);
		if (ret) {
			dev_err(hsaid->dev, "endpoint %u: HID device failed: %d\n", k, ret);
			hid_destroy_device(hid);
			continue;
		}
		mutex_lock(&hsaid->hid_lock);
		ep->hid = hid;
		mutex_unlock(&hsaid->hid_lock);
	}
}

/* ---------------------------------------------------------------------- */
/* Link up/down                                                             */

static int hsaid_open(struct apple_hsaid *hsaid)
{
	unsigned int baud;
	int ret;

	ret = serdev_device_open(hsaid->serdev);
	if (ret)
		return ret;
	baud = serdev_device_set_baudrate(hsaid->serdev, HSAID_BAUD);
	serdev_device_set_flow_control(hsaid->serdev, false);
	ret = serdev_device_set_parity(hsaid->serdev, SERDEV_PARITY_NONE);
	if (ret)
		dev_warn(hsaid->dev, "parity: %d\n", ret);
	dev_info(hsaid->dev, "UART at %u baud\n", baud);
	if (baud < HSAID_BAUD * 49 / 50 || baud > HSAID_BAUD * 51 / 50)
		dev_warn(hsaid->dev, "baud rate off by more than 2 %%, check the UART clock\n");
	return 0;
}

static void hsaid_bring_up(struct apple_hsaid *hsaid)
{
	static const u8 ident[] = { HSAID_CMD_IDENT, 0 };
	u8 req[2];
	unsigned int i;

	hsaid->preamble = min(hsaid->want_preamble, 16U);
	hsaid->max_tx = hsaid->want_max_tx ? min(hsaid->want_max_tx, HSAID_TXBUF - 24U) : 0x40;
	hsaid->tx_seq = 0xff;
	hsaid->rx_last = 0xff;
	hsaid->ack_sent = 0xff;
	hsaid->pending = NULL;
	hsaid->pending_resend = false;
	hsaid->bus_err = false;
	hsaid->errors = 0;
	hsaid->echoing = false;
	hsaid->own_break = false;
	hsaid->rxst = RX_IDLE;
	hsaid->have_info = false;
	hsaid->info_tries = 0;
	hsaid->n_ep = 0;
	for (i = 0; i < HSAID_MAX_EP; i++) {
		hsaid->ep[i].function = 0;
		hsaid->ep[i].req_cmd = 0;
	}
	hsaid->up = true;

	dev_info(hsaid->dev, "link up (preamble %u, max. command %u)\n",
		 hsaid->preamble, hsaid->max_tx);

	/* _startIdentification 0xfffffff009874000: six requests back to back */
	for (i = 0; i < ARRAY_SIZE(hsaid_ident_names); i++) {
		memcpy(req, ident, sizeof(req));
		req[1] = i;
		hsaid_queue(hsaid, req, sizeof(req), NULL, NULL);
	}
	hsaid_send_info(hsaid);
}

/* lock held on entry and exit; drops it around calls that may sleep on it */
static void hsaid_bring_down(struct apple_hsaid *hsaid)
{
	struct hid_device *hids[HSAID_MAX_EP];
	unsigned int i;

	hsaid->up = false;
	cancel_delayed_work(&hsaid->retx_work);
	cancel_delayed_work(&hsaid->buserr_work);
	cancel_delayed_work(&hsaid->partial_work);
	cancel_delayed_work(&hsaid->info_work);
	hsaid_flush_tx(hsaid, -ENOTCONN);
	for (i = 0; i < HSAID_MAX_EP; i++)
		if (hsaid->ep[i].req_cmd)
			hsaid_ep_finish_req(&hsaid->ep[i], hsaid->ep[i].req_cmd,
					    NULL, 0, -ENOTCONN);

	mutex_unlock(&hsaid->lock);
	cancel_work_sync(&hsaid->hid_work);

	mutex_lock(&hsaid->hid_lock);
	for (i = 0; i < HSAID_MAX_EP; i++) {
		hids[i] = hsaid->ep[i].hid;
		hsaid->ep[i].hid = NULL;
	}
	mutex_unlock(&hsaid->hid_lock);

	for (i = 0; i < HSAID_MAX_EP; i++)
		if (hids[i])
			hid_destroy_device(hids[i]);
	if (hsaid->opened)
		serdev_device_close(hsaid->serdev);
	mutex_lock(&hsaid->lock);

	hsaid->opened = false;
	for (i = 0; i < HSAID_MAX_EP; i++) {
		kfree(hsaid->ep[i].desc);
		hsaid->ep[i].desc = NULL;
	}
	dev_info(hsaid->dev, "link down\n");
}

static void hsaid_state_work(struct work_struct *work)
{
	struct apple_hsaid *hsaid = container_of(work, struct apple_hsaid, state_work);
	int ret;

	guard(mutex)(&hsaid->lock);

	if (hsaid->suspended)
		return;		/* hsaid_resume() queues us again */

	if (hsaid->up && (!hsaid->want_up || hsaid->gen != hsaid->want_gen))
		hsaid_bring_down(hsaid);

	if (hsaid->want_up && !hsaid->up) {
		hsaid->gen = hsaid->want_gen;
		if (!hsaid->opened) {
			mutex_unlock(&hsaid->lock);
			ret = hsaid_open(hsaid);
			mutex_lock(&hsaid->lock);
			if (ret) {
				dev_err(hsaid->dev, "UART open failed: %d\n", ret);
				apple_orion_link_failed(hsaid->orion);
				return;
			}
			hsaid->opened = true;
		}
		/* link_down may have come while the lock was dropped */
		if (hsaid->want_up && hsaid->gen == hsaid->want_gen)
			hsaid_bring_up(hsaid);
		else
			queue_work(hsaid->wq, &hsaid->state_work);
	}
}

static void hsaid_link_up(void *ctx, unsigned int preamble, unsigned int max_tx)
{
	struct apple_hsaid *hsaid = ctx;

	guard(mutex)(&hsaid->lock);
	hsaid->want_up = true;
	hsaid->want_gen++;
	hsaid->want_preamble = preamble;
	hsaid->want_max_tx = max_tx;
	if (!hsaid->suspended)
		queue_work(hsaid->wq, &hsaid->state_work);
}

static void hsaid_link_down(void *ctx)
{
	struct apple_hsaid *hsaid = ctx;

	guard(mutex)(&hsaid->lock);
	hsaid->want_up = false;
	if (!hsaid->suspended)
		queue_work(hsaid->wq, &hsaid->state_work);
}

static const struct apple_hsaid_link_ops hsaid_link_ops = {
	.link_up = hsaid_link_up,
	.link_down = hsaid_link_down,
};

/* ---------------------------------------------------------------------- */

static int hsaid_stats_show(struct seq_file *s, void *unused)
{
	struct apple_hsaid *hsaid = s->private;
	struct hsaid_stats *st = &hsaid->st;

	guard(mutex)(&hsaid->lock);
	seq_printf(s, "up %d preamble %u max_tx %u seq %u rx_last %u ack_sent %u pending %d bus_err %d\n",
		   hsaid->up, hsaid->preamble, hsaid->max_tx, hsaid->tx_seq, hsaid->rx_last,
		   hsaid->ack_sent, !!hsaid->pending, hsaid->bus_err);
	seq_printf(s, "tx_data %lu tx_ack %lu retx %lu rx_long %lu rx_short %lu rx_ping %lu rx_dup %lu\n",
		   st->tx_data, st->tx_ack, st->retx, st->rx_long, st->rx_short,
		   st->rx_ping, st->rx_dup);
	seq_printf(s, "crc_err %lu echo_err %lu echo_timeout %lu partial %lu nonsync %lu bad_hdr %lu bus_err %lu breaks %lu\n",
		   st->crc_err, st->echo_err, st->echo_timeout, st->partial, st->nonsync,
		   st->bad_hdr, st->bus_err, st->breaks);
	seq_printf(s, "bulk data info %d (%u requests), endpoints %u\n",
		   hsaid->have_info, hsaid->info_tries, hsaid->n_ep);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(hsaid_stats);

static const struct serdev_device_ops hsaid_serdev_ops = {
	.receive_buf = hsaid_receive_buf,
	.write_wakeup = serdev_device_write_wakeup,
};

static int hsaid_probe(struct serdev_device *serdev)
{
	struct device *dev = &serdev->dev;
	struct device_node *np;
	struct apple_hsaid *hsaid;
	unsigned int i;
	int ret;

	if (apple_sc_stage < APPLE_SC_STAGE_LINK)
		dev_info(dev, "stage %d: the link stays down (stage=3 enables it)\n",
			 apple_sc_stage);

	hsaid = devm_kzalloc(dev, sizeof(*hsaid), GFP_KERNEL);
	if (!hsaid)
		return -ENOMEM;

	np = of_parse_phandle(dev->of_node, "apple,orion", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "no apple,orion\n");
	hsaid->orion = apple_orion_get(np);
	of_node_put(np);
	if (IS_ERR(hsaid->orion))
		return dev_err_probe(dev, PTR_ERR(hsaid->orion), "Orion not ready\n");

	hsaid->serdev = serdev;
	hsaid->dev = dev;
	mutex_init(&hsaid->lock);
	mutex_init(&hsaid->hid_lock);
	INIT_LIST_HEAD(&hsaid->txq);
	INIT_WORK(&hsaid->state_work, hsaid_state_work);
	INIT_WORK(&hsaid->hid_work, hsaid_hid_work);
	INIT_DELAYED_WORK(&hsaid->retx_work, hsaid_retx_timeout);
	INIT_DELAYED_WORK(&hsaid->buserr_work, hsaid_buserr_timeout);
	INIT_DELAYED_WORK(&hsaid->partial_work, hsaid_partial_timeout);
	INIT_DELAYED_WORK(&hsaid->info_work, hsaid_info_timeout);
	for (i = 0; i < HSAID_MAX_EP; i++) {
		hsaid->ep[i].hsaid = hsaid;
		hsaid->ep[i].id = i;
		init_completion(&hsaid->ep[i].req_done);
	}

	hsaid->wq = alloc_ordered_workqueue("apple-hsaid", WQ_FREEZABLE);
	if (!hsaid->wq) {
		ret = -ENOMEM;
		goto err_put;
	}

	serdev_device_set_drvdata(serdev, hsaid);
	serdev_device_set_client_ops(serdev, &hsaid_serdev_ops);

	hsaid->debugfs = debugfs_create_dir(dev_name(dev), NULL);
	debugfs_create_file("stats", 0400, hsaid->debugfs, hsaid, &hsaid_stats_fops);

	/* unbinding the Orion unbinds us first */
	if (!device_link_add(dev, apple_orion_device(hsaid->orion), DL_FLAG_AUTOREMOVE_CONSUMER)) {
		dev_err(dev, "no device link to the Orion\n");
		ret = -EINVAL;
		goto err_wq;
	}

	ret = apple_orion_attach_link(hsaid->orion, &hsaid_link_ops, hsaid);
	if (ret)
		goto err_wq;
	return 0;

err_wq:
	debugfs_remove_recursive(hsaid->debugfs);
	destroy_workqueue(hsaid->wq);
err_put:
	apple_orion_put(hsaid->orion);
	return ret;
}

static void hsaid_remove(struct serdev_device *serdev)
{
	struct apple_hsaid *hsaid = serdev_device_get_drvdata(serdev);

	/* no more link_up/link_down calls, no more state changes */
	apple_orion_detach_link(hsaid->orion);
	disable_work_sync(&hsaid->state_work);

	mutex_lock(&hsaid->lock);
	hsaid->want_up = false;
	if (hsaid->up)
		hsaid_bring_down(hsaid);
	mutex_unlock(&hsaid->lock);

	cancel_delayed_work_sync(&hsaid->retx_work);
	cancel_delayed_work_sync(&hsaid->buserr_work);
	cancel_delayed_work_sync(&hsaid->partial_work);
	cancel_delayed_work_sync(&hsaid->info_work);
	cancel_work_sync(&hsaid->hid_work);
	if (hsaid->opened)
		serdev_device_close(serdev);
	destroy_workqueue(hsaid->wq);
	debugfs_remove_recursive(hsaid->debugfs);
	apple_orion_put(hsaid->orion);
}

/*
 * Take the link down synchronously before the UART and the Orion suspend
 * (the device link orders us before the Orion); no link until resume.
 * The freezable workqueues are idle here.
 */
static int hsaid_suspend(struct device *dev)
{
	struct apple_hsaid *hsaid = dev_get_drvdata(dev);

	mutex_lock(&hsaid->lock);
	hsaid->suspended = true;
	if (hsaid->up)
		hsaid_bring_down(hsaid);
	if (hsaid->opened) {
		mutex_unlock(&hsaid->lock);
		serdev_device_close(hsaid->serdev);
		mutex_lock(&hsaid->lock);
		hsaid->opened = false;
	}
	mutex_unlock(&hsaid->lock);
	return 0;
}

static int hsaid_resume(struct device *dev)
{
	struct apple_hsaid *hsaid = dev_get_drvdata(dev);

	mutex_lock(&hsaid->lock);
	hsaid->suspended = false;
	queue_work(hsaid->wq, &hsaid->state_work);
	mutex_unlock(&hsaid->lock);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(hsaid_pm_ops, hsaid_suspend, hsaid_resume);

static const struct of_device_id hsaid_of_match[] = {
	{ .compatible = "apple,hsaid" },
	{ }
};
MODULE_DEVICE_TABLE(of, hsaid_of_match);

struct serdev_device_driver apple_hsaid_driver = {
	.driver = {
		.name = "apple-hsaid",
		.of_match_table = hsaid_of_match,
		.pm = pm_sleep_ptr(&hsaid_pm_ops),
	},
	.probe = hsaid_probe,
	.remove = hsaid_remove,
};
