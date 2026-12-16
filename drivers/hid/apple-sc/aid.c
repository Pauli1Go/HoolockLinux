// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple iPad Smart Connector (draft): accessories on the ID bus ("AID",
 * IOAccessoryManager transport 7) through the Orion ID bus controller.
 *
 * This is the path a Logitech Combo Touch uses (digital ID without the
 * HSAID bit), tested on J417. Layers, bottom up:
 *
 *  - ID bus commands: identification strings (80/76/78/7A/82), bulk data
 *    info (B0/B2) with the list of endpoints (id, function).
 *  - Bulk data: BD (command to an endpoint) answered by BE, continued with
 *    BF; BB polls for data from the accessory, answered by BC. Sequence
 *    numbers start at 1 for each direction.
 *  - Endpoints by function: 2 HID, 3 I2C tunnel to the MFi authentication
 *    coprocessor, 4 iAP2, 1 external accessory, 5 power delivery.
 *
 * What the accessory needs before it sends keys (found on the hardware):
 *  1. The "keyboard power" feature bit (usage 0x07/0x66) set by the host.
 *  2. Certificate and challenge signature read from its MFi coprocessor.
 *     The host does not have to verify them. The accessory then starts
 *     iAP2 on its own.
 *  3. The iAP2 link (detect, SYN, SYN+ACK) and AuthenticationSucceeded.
 *     StartIdentification must come after that, or the accessory resets.
 *
 * A BB poll that the accessory has no data for stays unanswered, so the
 * session thread polls with a short timeout.
 */
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/hid.h>
#include <linux/input.h>
#include <linux/kthread.h>
#include <linux/leds.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/random.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/wait.h>

#include "apple-sc.h"

#define AID_RX			0x3f	/* RX length of every bulk data transfer */
#define AID_RX_DATA		(AID_RX - 5)
#define AID_MAX_PAYLOAD		58	/* BD: 6 bytes of header in a 64 byte transfer */
#define AID_MAX_EP		8

#define AID_CMD_STRING		0x80
#define AID_CMD_INFO		0xb0
#define AID_CMD_EP_INFO		0xb2
#define AID_CMD_ERROR		0xba
#define AID_CMD_READ		0xbb
#define AID_CMD_READ_DATA	0xbc
#define AID_CMD_XFER		0xbd
#define AID_CMD_XFER_DATA	0xbe
#define AID_CMD_XFER_MORE	0xbf

#define AID_F_MORE		BIT(7)	/* more fragments of this answer */
#define AID_F_PENDING		BIT(6)	/* the accessory has more to say */
#define AID_F_LEN		GENMASK(5, 0)

#define AID_FN_EA		1
#define AID_FN_HID		2
#define AID_FN_AUTH		3
#define AID_FN_IAP		4
#define AID_FN_PD		5

/* HID endpoint commands (the same as on the HSAID link) */
#define AID_HID_GET_REPORT	0x01
#define AID_HID_REPORT_DATA	0x02
#define AID_HID_GET_DESC	0x0c
#define AID_HID_DESC		0x0d
#define AID_HID_SET_REPORT	0x10
#define AID_HID_INPUT		0x11
#define AID_HID_INPUTS		0x22

/* I2C tunnel endpoint (AppleEmbeddedMikeyBus / AppleCS46L21IDBD) */
#define AID_AUTH_OTP		0x69
#define AID_AUTH_I2C_DATA	0x70
#define AID_AUTH_I2C		0x71
#define AID_I2C_OK		BIT(2)
#define AID_AUTHCP_ADDR		0x10

/* MFi authentication coprocessor 2.0 registers */
#define AUTHCP_VERSION		0x00
#define AUTHCP_ERROR		0x05
#define AUTHCP_CONTROL		0x10	/* write 1: sign the challenge; read: status */
#define AUTHCP_SIG_LEN		0x11
#define AUTHCP_SIG		0x12
#define AUTHCP_CHAL_LEN		0x20
#define AUTHCP_CHAL		0x21
#define AUTHCP_CERT_LEN		0x30
#define AUTHCP_CERT		0x31	/* pages of 128 bytes */
#define AUTHCP_INFO		0x4e

/* iAP endpoint and iAP2 */
#define AID_IAP_SEND		0x01
#define AID_IAP_RECV		0x02
#define IAP2_SYN		BIT(7)
#define IAP2_ACK		BIT(6)
#define IAP2_MSG_AUTH_OK	0xaa05
#define IAP2_MSG_START_IDENT	0x1d00
#define IAP2_MSG_IDENT		0x1d01
#define IAP2_MSG_IDENT_OK	0x1d02

#define HID_USAGE_KBD_POWER	(HID_UP_KEYBOARD | 0x66)
#define AID_INBUF		256	/* longer input reports are dropped */
/* Apple keyboard backlight (page 0xff70), feature reports; iPadOS: CoreBrightness */
#define HID_USAGE_KBL_LEVEL	0xff700001	/* millinits */
#define HID_USAGE_KBL_FADE	0xff700002	/* ms, for a level change */
#define HID_USAGE_KBL_ENABLE	0xff700003
#define HID_USAGE_KBL_EN_FADE	0xff700004	/* ms, for on/off */

enum {
	AID_RUN,	/* an accessory is there and powered */
	AID_RESTART,	/* start the session over */
	AID_WAKE,	/* IDBUS_WAKE seen */
};

static unsigned int aid_poll_ms = 60;
module_param(aid_poll_ms, uint, 0644);
MODULE_PARM_DESC(aid_poll_ms, "AID: how long to wait for an answer to a poll");

static unsigned int aid_idle_gap_ms = 30;
module_param(aid_idle_gap_ms, uint, 0644);
MODULE_PARM_DESC(aid_idle_gap_ms, "AID: pause between polls after a second without data");

/* Sleep without counting towards the load average */
static void aid_sleep(unsigned int ms)
{
	schedule_timeout_idle(msecs_to_jiffies(ms) + 1);
}

struct aid_frame {
	u8 cmd;
	u8 ep;
	u8 len;
	u8 data[AID_RX_DATA];
};

struct aid_flip {
	u8 id;
	u16 offset, size;	/* bits, after the report ID */
	u32 max;
};

struct aid_feature {
	struct hid_report *rep;
	struct hid_field *field;
	unsigned int idx;
};

struct aid_pkt {
	u8 len;
	u8 data[40];
};

struct apple_aid {
	struct apple_orion *orion;
	struct device *dev;
	struct task_struct *thread;
	wait_queue_head_t wq;
	unsigned long flags;
	struct mutex session_lock;	/* held by the thread while a session exists */

	struct mutex io_lock;		/* bulk data exchanges, sequence numbers, stash */
	bool up;			/* bulk data session established */
	u8 cseq, rseq;
	bool pending;
	struct aid_frame stash[16];	/* frames read while a command was in the way */
	unsigned int stash_n;

	unsigned int n_ep;
	u16 ep_fn[AID_MAX_EP];
	int ep_hid, ep_auth, ep_iap, ep_ea, ep_pd;

	u8 *desc;			/* vendor, product, country, report descriptor */
	size_t desc_len;
	struct hid_device *hid;
	unsigned int kbd_power_id;	/* report ID of the keyboard power report, 0: none */
	u8 kbd_set[8];			/* SetReport payload that switches the keyboard on */
	bool combo_touch;		/* Logitech Combo Touch: descriptor and report fixes */
	u8 inbuf[AID_INBUF];		/* one input report, zero padded; session thread */
	unsigned int kbd_set_len, kbd_retries;
	struct aid_flip flip[8];	/* touchpad Y fields, origin at the bottom */

	/* keyboard backlight */
	struct mutex kbl_lock;		/* the fields below; the HID objects live while kbl_ready */
	struct dentry *dbg_file;
	struct led_classdev led;
	bool led_registered, kbl_ready;
	unsigned int kbl_value;		/* 0..100 */
	int kbl_on;			/* what the accessory was told last, -1: nothing yet */
	struct aid_feature kbl_level, kbl_fade, kbl_enable, kbl_en_fade;
	unsigned int n_flip;
	int kbd_enabled;

	/* iAP2, session thread only */
	u8 iap_rx[512];
	size_t iap_rx_len;
	u8 iap_msg[512];
	size_t iap_msg_len;
	struct aid_pkt iap_out[8];
	unsigned int iap_out_n;
	u8 iap_seq, iap_their, iap_sid;
	bool iap_up, iap_started;

	unsigned int fails, resets;	/* since the accessory was connected */
	/* statistics */
	unsigned int n_polls, n_frames, n_reports, n_wakes, n_errors, n_resets, n_sessions;
};

static bool aid_active(struct apple_aid *aid)
{
	return test_bit(AID_RUN, &aid->flags) && !test_bit(AID_RESTART, &aid->flags) &&
	       !kthread_should_stop();
}

/* ---------------------------------------------------------------------- */
/* ID bus commands                                                          */

static int aid_cmd(struct apple_aid *aid, const u8 *tx, unsigned int txlen, u8 *rx,
		   unsigned int rxlen, unsigned int tries)
{
	int ret = -EIO;

	while (tries--) {
		ret = apple_orion_idbus_xfer(aid->orion, tx, txlen, rx, rxlen, 100);
		if (!ret)
			return 0;
		if (!aid_active(aid))
			return -ESHUTDOWN;
		apple_orion_idbus_break(aid->orion);
		aid_sleep(10);
	}
	return ret;
}

static int aid_string(struct apple_aid *aid, u8 idx, char *out, size_t size)
{
	u8 tx[6] = { AID_CMD_STRING, idx, 0, 0, 0, 0x1f }, more = 0xff, rx[32];
	unsigned int i;
	size_t n = 0;
	int ret;

	ret = aid_cmd(aid, tx, sizeof(tx), rx, sizeof(rx), 5);
	for (i = 0; i < 8 && !ret && rx[0] == AID_CMD_STRING + 1; i++) {
		size_t k = strnlen((char *)&rx[1], 31);

		k = min(k, size - 1 - n);
		memcpy(out + n, &rx[1], k);
		n += k;
		if (!rx[31] || !k || n >= size - 1 || !aid_active(aid))
			break;
		ret = aid_cmd(aid, &more, 1, rx, sizeof(rx), 5);
	}
	out[n] = 0;
	return ret;
}

static int aid_identify(struct apple_aid *aid)
{
	static const struct { u8 cmd, rxlen; } extra[] = {
		{ 0x76, 11 }, { 0x78, 21 }, { 0x7a, 21 }, { 0x82, 7 },
	};
	char maker[40], model[40], name[40];
	u8 rx[32];
	unsigned int i;
	int ret;

	/* the order iPadOS uses; the answers to 76..82 are not needed here */
	ret = aid_string(aid, 0, maker, sizeof(maker));
	if (ret)
		return ret;
	aid_cmd(aid, &extra[0].cmd, 1, rx, extra[0].rxlen, 3);
	aid_string(aid, 1, model, sizeof(model));
	aid_cmd(aid, &extra[1].cmd, 1, rx, extra[1].rxlen, 3);
	aid_string(aid, 2, name, sizeof(name));
	for (i = 2; i < ARRAY_SIZE(extra); i++)
		aid_cmd(aid, &extra[i].cmd, 1, rx, extra[i].rxlen, 3);

	dev_info(aid->dev, "ID bus accessory \"%s\" (%s, %s)\n", name, maker, model);
	return 0;
}

static int aid_endpoints(struct apple_aid *aid)
{
	u8 tx[2] = { AID_CMD_INFO }, rx[4];
	unsigned int i;
	int ret;

	ret = aid_cmd(aid, tx, 1, rx, 3, 20);
	if (ret)
		return ret;
	if (rx[0] != AID_CMD_INFO + 1)
		return -EPROTO;

	aid->n_ep = min_t(unsigned int, rx[2], AID_MAX_EP);
	aid->ep_hid = aid->ep_auth = aid->ep_iap = aid->ep_ea = aid->ep_pd = -1;
	for (i = 0; i < aid->n_ep; i++) {
		tx[0] = AID_CMD_EP_INFO;
		tx[1] = i;
		ret = aid_cmd(aid, tx, 2, rx, 4, 5);
		if (ret)
			return ret;
		if (rx[0] != AID_CMD_EP_INFO + 1)
			return -EPROTO;
		aid->ep_fn[i] = get_unaligned_be16(&rx[2]);
		switch (aid->ep_fn[i]) {
		case AID_FN_HID:
			if (aid->ep_hid < 0)
				aid->ep_hid = i;
			break;
		case AID_FN_AUTH:
			aid->ep_auth = i;
			break;
		case AID_FN_IAP:
			aid->ep_iap = i;
			break;
		case AID_FN_EA:
			aid->ep_ea = i;
			break;
		case AID_FN_PD:
			aid->ep_pd = i;
			break;
		}
	}
	dev_info(aid->dev, "bulk data: %u endpoints, functions %*ph\n", aid->n_ep,
		 (int)(2 * aid->n_ep), aid->ep_fn);
	return 0;
}

/* ---------------------------------------------------------------------- */
/* Bulk data                                                                */

/* One BB poll; io_lock held. -ETIMEDOUT: nothing to read. */
static int aid_read(struct apple_aid *aid, struct aid_frame *fr, unsigned int timeout_ms)
{
	u8 tx[3] = { AID_CMD_READ, aid->rseq, AID_RX_DATA }, rx[AID_RX];
	int ret;

	aid->n_polls++;
	ret = apple_orion_idbus_xfer(aid->orion, tx, sizeof(tx), rx, AID_RX, timeout_ms);
	if (ret)
		return ret;
	if (rx[0] == AID_CMD_ERROR && !rx[3])
		return -ECONNRESET;
	if (rx[0] != AID_CMD_READ_DATA || rx[1] != aid->rseq)
		return -EPROTO;

	aid->rseq++;
	aid->pending = rx[2] & AID_F_PENDING;
	fr->cmd = rx[3];
	fr->ep = rx[4];
	fr->len = min_t(unsigned int, rx[2] & AID_F_LEN, AID_RX_DATA);
	memcpy(fr->data, &rx[5], fr->len);
	aid->n_frames++;
	return 0;
}

/*
 * One command to an endpoint and its (reassembled) answer; io_lock held.
 * Returns the number of answer bytes or an error; -ECONNRESET if the
 * accessory dropped the bulk data session.
 */
static int aid_command(struct apple_aid *aid, u8 epcmd, u8 ep, const u8 *payload, size_t plen,
		       u8 *rcmd, u8 *out, size_t size)
{
	u8 tx[6 + AID_MAX_PAYLOAD], rx[AID_RX];
	unsigned int txlen, frag, tries, k;
	size_t n = 0;
	int ret;

	if (plen > AID_MAX_PAYLOAD)
		return -EMSGSIZE;
	if (!aid->up)
		return -ENODEV;

	tx[0] = AID_CMD_XFER;
	tx[1] = aid->cseq;
	tx[2] = plen;
	tx[3] = AID_RX_DATA;
	tx[4] = epcmd;
	tx[5] = ep;
	if (plen)
		memcpy(&tx[6], payload, plen);
	txlen = 6 + plen;

	for (frag = 0; frag < 64; frag++) {
		for (tries = 0; tries < 8; tries++) {
			ret = apple_orion_idbus_xfer(aid->orion, tx, txlen, rx, AID_RX,
						     (AID_RX + txlen) / 2 + 100);
			if (!ret)
				break;
			if (!test_bit(AID_RUN, &aid->flags))
				return -ESHUTDOWN;
			apple_orion_idbus_break(aid->orion);
			if (ret == -ECANCELED) {
				/* the accessory wants to be read first */
				for (k = 0; k < 4 && aid->stash_n < ARRAY_SIZE(aid->stash); k++) {
					if (aid_read(aid, &aid->stash[aid->stash_n], 131))
						break;
					aid->stash_n++;
					if (!aid->pending)
						break;
				}
				wake_up(&aid->wq);
			}
			aid_sleep(10);
		}
		if (ret) {
			aid->n_errors++;
			return ret;
		}
		if (rx[0] == AID_CMD_ERROR)
			return rx[3] ? -EPROTO : -ECONNRESET;
		if (rx[0] != AID_CMD_XFER_DATA || rx[1] != aid->cseq)
			return -EPROTO;

		aid->cseq++;
		aid->pending = rx[2] & AID_F_PENDING;
		if (rcmd)
			*rcmd = rx[3];
		k = min_t(unsigned int, rx[2] & AID_F_LEN, AID_RX_DATA);
		if (out && n < size)
			memcpy(out + n, &rx[5], min_t(size_t, k, size - n));
		n += k;
		if (!(rx[2] & AID_F_MORE))
			return min(n, size);

		tx[0] = AID_CMD_XFER_MORE;
		tx[1] = aid->cseq;
		tx[2] = AID_RX_DATA;
		txlen = 3;
	}
	return -EPROTO;
}

static int aid_command_locked(struct apple_aid *aid, u8 epcmd, int ep, const u8 *payload,
			      size_t plen, u8 *rcmd, u8 *out, size_t size)
{
	int ret;

	if (ep < 0)
		return -ENODEV;
	mutex_lock(&aid->io_lock);
	ret = aid_command(aid, epcmd, ep, payload, plen, rcmd, out, size);
	mutex_unlock(&aid->io_lock);
	if (ret == -ECONNRESET) {
		set_bit(AID_RESTART, &aid->flags);
		wake_up(&aid->wq);
	}
	return ret;
}

/* ---------------------------------------------------------------------- */
/* MFi authentication coprocessor behind the I2C tunnel                     */

static int aid_i2c_write(struct apple_aid *aid, u8 reg, const u8 *data, size_t n)
{
	u8 pl[3 + 24], st[4], rcmd = 0;
	unsigned int i;
	int ret;

	if (n > 24)
		return -EINVAL;
	pl[0] = AID_AUTHCP_ADDR;
	pl[1] = 0;
	pl[2] = reg;
	if (n)
		memcpy(&pl[3], data, n);

	for (i = 0; i < 40 && aid_active(aid); i++) {
		ret = aid_command_locked(aid, AID_AUTH_I2C, aid->ep_auth, pl, 3 + n, &rcmd,
					 st, sizeof(st));
		if (ret < 0)
			return ret;
		if (rcmd == AID_AUTH_I2C_DATA && ret >= 1 && (st[0] & AID_I2C_OK))
			return 0;
		usleep_range(2000, 3000);
	}
	return -EIO;
}

static int aid_i2c_read(struct apple_aid *aid, u8 reg, u8 *buf, size_t n)
{
	u8 pl[2] = { AID_AUTHCP_ADDR, n }, rcmd = 0;
	unsigned int i;
	u8 *tmp;
	int ret;

	ret = aid_i2c_write(aid, reg, NULL, 0);
	if (ret)
		return ret;
	aid_sleep(10);

	tmp = kmalloc(n + 1, GFP_KERNEL);
	if (!tmp)
		return -ENOMEM;
	ret = -EIO;
	for (i = 0; i < 40 && aid_active(aid); i++) {
		ret = aid_command_locked(aid, AID_AUTH_I2C, aid->ep_auth, pl, 2, &rcmd, tmp, n + 1);
		if (ret < 0)
			break;
		if (rcmd == AID_AUTH_I2C_DATA && ret >= 1 && (tmp[0] & AID_I2C_OK)) {
			ret--;
			memcpy(buf, tmp + 1, ret);
			break;
		}
		ret = -EIO;
		usleep_range(2000, 3000);
	}
	kfree(tmp);
	return ret;
}

/*
 * Read the certificate and let the coprocessor sign a random challenge.
 * Nothing is verified: the accessory only has to see the reads before it
 * starts iAP2.
 */
static int aid_authenticate(struct apple_aid *aid)
{
	unsigned int cert_len, sig_len, off;
	u8 b[32], chal[20], *page;
	int ret;

	if (aid->ep_auth < 0)
		return 0;

	ret = aid_command_locked(aid, AID_AUTH_OTP, aid->ep_auth, NULL, 0, NULL, b, sizeof(b));
	if (ret < 0)
		return ret;
	ret = aid_i2c_read(aid, AUTHCP_VERSION, b, 8);
	if (ret < 0)
		return ret;
	dev_info(aid->dev, "MFi coprocessor: version %*ph\n", ret, b);
	ret = aid_i2c_read(aid, AUTHCP_INFO, b, 31);
	if (ret < 0)
		return ret;

	ret = aid_i2c_read(aid, AUTHCP_CERT_LEN, b, 2);
	if (ret < 2)
		return ret < 0 ? ret : -EIO;
	cert_len = get_unaligned_be16(b);
	if (cert_len > 1280)	/* ten pages, registers 0x31..0x3a */
		return -EPROTO;

	page = kmalloc(128, GFP_KERNEL);
	if (!page)
		return -ENOMEM;
	for (off = 0; off < cert_len; off += 128) {
		ret = aid_i2c_read(aid, AUTHCP_CERT + off / 128, page,
				   min(128u, cert_len - off));
		if (ret < 0)
			goto out;
	}

	put_unaligned_be16(sizeof(chal), b);
	get_random_bytes(chal, sizeof(chal));
	b[2] = 1;
	ret = aid_i2c_write(aid, AUTHCP_CHAL_LEN, b, 2);
	if (!ret)
		ret = aid_i2c_write(aid, AUTHCP_CHAL, chal, sizeof(chal));
	if (!ret)
		ret = aid_i2c_write(aid, AUTHCP_CONTROL, &b[2], 1);
	if (ret)
		goto out;
	aid_sleep(250);

	ret = aid_i2c_read(aid, AUTHCP_CONTROL, b, 1);
	if (ret < 1) {
		ret = ret < 0 ? ret : -EIO;
		goto out;
	}
	ret = aid_i2c_read(aid, AUTHCP_SIG_LEN, &b[2], 2);
	if (ret < 2) {
		ret = ret < 0 ? ret : -EIO;
		goto out;
	}
	sig_len = get_unaligned_be16(&b[2]);
	if (!sig_len || sig_len > 128) {
		dev_warn(aid->dev, "MFi coprocessor: no signature (status 0x%02x, length %u)\n",
			 b[0], sig_len);
		ret = -EPROTO;
		goto out;
	}
	ret = aid_i2c_read(aid, AUTHCP_SIG, page, sig_len);
	if (ret < 0)
		goto out;
	ret = aid_i2c_read(aid, AUTHCP_ERROR, &b[1], 1);
	if (ret < 0)
		goto out;

	dev_info(aid->dev,
		 "MFi coprocessor: certificate %u bytes, signature %u bytes, status 0x%02x, error %u\n",
		 cert_len, sig_len, b[0], b[1]);
	ret = 0;
out:
	kfree(page);
	return ret;
}

/* ---------------------------------------------------------------------- */
/* iAP2: just enough of the device side that the accessory goes on          */

static u8 iap_sum(const u8 *p, size_t n)
{
	u8 s = 0;

	while (n--)
		s += *p++;
	return -s;
}

static void iap_queue(struct apple_aid *aid, const u8 *p, size_t n)
{
	struct aid_pkt *pkt;

	if (aid->iap_out_n >= ARRAY_SIZE(aid->iap_out) || n > sizeof(pkt->data)) {
		dev_warn(aid->dev, "iAP2: dropped an outgoing packet\n");
		return;
	}
	pkt = &aid->iap_out[aid->iap_out_n++];
	pkt->len = n;
	memcpy(pkt->data, p, n);
}

static void iap_packet(struct apple_aid *aid, u8 ctl, const u8 *payload, size_t n, u8 sid,
		       bool new_seq)
{
	u8 p[40];
	size_t len = 9 + (n ? n + 1 : 0);

	if (len > sizeof(p))
		return;
	if (new_seq)
		aid->iap_seq++;
	p[0] = 0xff;
	p[1] = 0x5a;
	put_unaligned_be16(len, &p[2]);
	p[4] = ctl;
	p[5] = aid->iap_seq;
	p[6] = aid->iap_their;
	p[7] = sid;
	p[8] = iap_sum(p, 8);
	if (n) {
		memcpy(&p[9], payload, n);
		p[9 + n] = iap_sum(payload, n);
	}
	iap_queue(aid, p, len);
}

static void iap_message(struct apple_aid *aid, u16 id)
{
	u8 m[6] = { 0x40, 0x40, 0, 6 };

	put_unaligned_be16(id, &m[4]);
	iap_packet(aid, IAP2_ACK, m, sizeof(m), aid->iap_sid, true);
}

static void iap_ident(struct apple_aid *aid, const u8 *m, size_t len)
{
	size_t o = 6;

	/* parameters: length (with the 4 byte header), ID, data; 0 = name */
	while (o + 4 <= len) {
		size_t l = get_unaligned_be16(m + o);

		if (l < 4 || o + l > len)
			break;
		if (!get_unaligned_be16(m + o + 2)) {
			dev_info(aid->dev, "iAP2: identified as \"%.*s\"\n", (int)(l - 4),
				 m + o + 4);
			break;
		}
		o += l;
	}
}

static void iap_messages(struct apple_aid *aid)
{
	u8 *m = aid->iap_msg;

	while (aid->iap_msg_len >= 6) {
		size_t len = get_unaligned_be16(m + 2);
		u16 id = get_unaligned_be16(m + 4);

		if (m[0] != 0x40 || m[1] != 0x40 || len < 6 || len > sizeof(aid->iap_msg)) {
			aid->iap_msg_len = 0;
			return;
		}
		if (aid->iap_msg_len < len)
			return;

		dev_dbg(aid->dev, "iAP2: message 0x%04x, %zu bytes\n", id, len);
		if (id == IAP2_MSG_IDENT) {
			iap_ident(aid, m, len);
			iap_message(aid, IAP2_MSG_IDENT_OK);
		}
		/* StartPowerUpdates (0xae00) and the rest: iPadOS answers nothing either */
		aid->iap_msg_len -= len;
		memmove(m, m + len, aid->iap_msg_len);
	}
}

static void iap_rx_packet(struct apple_aid *aid, const u8 *p, size_t len)
{
	u8 ctl = p[4], seq = p[5], sid = p[7];
	const u8 *pl = p + 9;
	size_t n = len > 10 ? len - 10 : 0;
	unsigned int i;

	if (iap_sum(p, 8) != p[8] || (n && iap_sum(pl, n) != pl[n])) {
		dev_warn(aid->dev, "iAP2: checksum error\n");
		return;
	}

	if (ctl & IAP2_SYN) {
		u8 syn[40];

		if (n < 10 || n > sizeof(syn) - 10)
			return;
		aid->iap_their = seq;
		/* session entries: ID, type (0 = control), version */
		for (i = 10; i + 3 <= n; i += 3)
			if (!pl[i + 1])
				aid->iap_sid = pl[i];
		/*
		 * Answer with the same parameters and our receive limits:
		 * outstanding packets as iPadOS states them, the packet
		 * length that fits the receive buffer (iPadOS: 0xffff).
		 */
		memcpy(syn, pl, n);
		syn[1] = 0x7f;
		put_unaligned_be16(sizeof(aid->iap_rx), &syn[2]);
		iap_packet(aid, IAP2_SYN | IAP2_ACK, syn, n, 0, true);
		aid->iap_up = true;
		aid->iap_started = false;
		aid->iap_msg_len = 0;
		return;
	}

	if (!n) {
		/* the ACK of our SYN+ACK: the link is up */
		if (aid->iap_up && !aid->iap_started) {
			aid->iap_started = true;
			/*
			 * The authentication ran through the I2C tunnel. This
			 * order matters: identification before this message
			 * makes the accessory reset.
			 */
			iap_message(aid, IAP2_MSG_AUTH_OK);
			iap_message(aid, IAP2_MSG_START_IDENT);
		}
		return;
	}

	if (seq == aid->iap_their) {
		/* a retransmission: acknowledge it again */
		iap_packet(aid, IAP2_ACK, NULL, 0, 0, false);
		return;
	}
	aid->iap_their = seq;
	iap_packet(aid, IAP2_ACK, NULL, 0, 0, false);

	if (sid != aid->iap_sid)
		return;
	if (aid->iap_msg_len + n > sizeof(aid->iap_msg)) {
		aid->iap_msg_len = 0;
		return;
	}
	memcpy(aid->iap_msg + aid->iap_msg_len, pl, n);
	aid->iap_msg_len += n;
	iap_messages(aid);
}

static void iap_feed(struct apple_aid *aid, const u8 *data, size_t n)
{
	static const u8 detect[6] = { 0xff, 0x55, 0x02, 0x00, 0xee, 0x10 };
	u8 *b = aid->iap_rx;
	size_t len, drop;

	if (aid->iap_rx_len + n > sizeof(aid->iap_rx))
		aid->iap_rx_len = 0;
	memcpy(b + aid->iap_rx_len, data, n);
	aid->iap_rx_len += n;

	while (aid->iap_rx_len >= 2) {
		drop = 1;
		if (b[0] == 0xff && b[1] == 0x55) {
			if (aid->iap_rx_len < sizeof(detect))
				return;
			if (!memcmp(b, detect, sizeof(detect))) {
				dev_info(aid->dev, "iAP2: detect from the accessory\n");
				aid->iap_up = false;
				aid->iap_seq = 0x2a;
				iap_queue(aid, detect, sizeof(detect));
				drop = sizeof(detect);
			}
		} else if (b[0] == 0xff && b[1] == 0x5a) {
			if (aid->iap_rx_len < 9)
				return;
			len = get_unaligned_be16(b + 2);
			if (len >= 9 && len <= sizeof(aid->iap_rx)) {
				if (aid->iap_rx_len < len)
					return;
				iap_rx_packet(aid, b, len);
				drop = len;
			} else {
				dev_warn_ratelimited(aid->dev, "iAP2: packet length %zu dropped\n",
						     len);
			}
		}
		aid->iap_rx_len -= drop;
		memmove(b, b + drop, aid->iap_rx_len);
	}
}

/* Send what the iAP2 code queued; session thread */
static int iap_flush(struct apple_aid *aid)
{
	unsigned int i;
	int ret = 0;

	for (i = 0; i < aid->iap_out_n && ret != -ECONNRESET && ret != -ESHUTDOWN; i++) {
		ret = aid_command_locked(aid, AID_IAP_SEND, aid->ep_iap, aid->iap_out[i].data,
					 aid->iap_out[i].len, NULL, NULL, 0);
		if (ret < 0)
			dev_warn_ratelimited(aid->dev, "iAP2: send failed: %d\n", ret);
	}
	aid->iap_out_n = 0;
	return ret < 0 ? ret : 0;
}

/* ---------------------------------------------------------------------- */
/* HID                                                                      */

static int aid_hid_parse(struct hid_device *hid)
{
	struct apple_aid *aid = hid->driver_data;

	return hid_parse_report(hid, aid->desc + 5, aid->desc_len - 5);
}

static int aid_hid_raw_request(struct hid_device *hid, unsigned char reportnum, __u8 *buf,
			       size_t len, unsigned char rtype, int reqtype)
{
	struct apple_aid *aid = hid->driver_data;
	u8 pl[AID_MAX_PAYLOAD], rcmd = 0;
	size_t off = reportnum ? 0 : 1;
	int ret;

	if (!len)
		return -EINVAL;
	pl[0] = rtype + 1;	/* IOHIDReportType + 1: input 1, output 2, feature 3 */
	pl[1] = reportnum;

	switch (reqtype) {
	case HID_REQ_GET_REPORT:
		/*
		 * The Combo Touch never answers a GetReport for its input
		 * reports and its other feature reports, and then hangs until
		 * it announces itself again. Only the keyboard power report
		 * is known to be readable.
		 */
		if (rtype != HID_FEATURE_REPORT || !aid->kbd_power_id ||
		    reportnum != aid->kbd_power_id)
			return -EOPNOTSUPP;
		ret = aid_command_locked(aid, AID_HID_GET_REPORT, aid->ep_hid, pl, 2, &rcmd,
					 buf + off, len - off);
		if (ret < 0)
			return ret;
		if (rcmd != AID_HID_REPORT_DATA)
			return -EIO;
		return ret + off;
	case HID_REQ_SET_REPORT:
		/* type, ID, report bytes (with the ID if the report is numbered) */
		if (len - off > sizeof(pl) - 2)
			return -EMSGSIZE;
		memcpy(&pl[2], buf + off, len - off);
		ret = aid_command_locked(aid, AID_HID_SET_REPORT, aid->ep_hid, pl,
					 2 + len - off, &rcmd, NULL, 0);
		return ret < 0 ? ret : len;
	default:
		return -EIO;
	}
}

static int aid_hid_output_report(struct hid_device *hid, __u8 *buf, size_t len)
{
	return aid_hid_raw_request(hid, buf[0], buf, len, HID_OUTPUT_REPORT, HID_REQ_SET_REPORT);
}

/*
 * The accessory sends keys only after the host set the keyboard power
 * feature (iPadOS: KeyboardEnabled). Its input counterpart in the same
 * report says whether the keyboard is on; that one is not a key and must
 * not reach the input layer as KEY_POWER.
 */
static void aid_keyboard_power(struct apple_aid *aid, struct hid_device *hid)
{
	struct hid_report *rep;
	unsigned int i, j;
	u8 *buf;
	int ret;

	list_for_each_entry(rep, &hid->report_enum[HID_FEATURE_REPORT].report_list, list) {
		for (i = 0; i < rep->maxfield; i++) {
			struct hid_field *f = rep->field[i];

			if ((f->flags & HID_MAIN_ITEM_CONSTANT) ||
			    !(f->flags & HID_MAIN_ITEM_VARIABLE))
				continue;
			for (j = 0; j < f->maxusage && j < f->report_count; j++) {
				if (f->usage[j].hid != HID_USAGE_KBD_POWER)
					continue;
				buf = hid_alloc_report_buf(rep, GFP_KERNEL);
				if (!buf)
					return;
				f->value[j] = 1;
				hid_output_report(rep, buf);
				if (hid_report_len(rep) > sizeof(aid->kbd_set) - 2) {
					dev_warn(aid->dev, "keyboard power report too long\n");
					kfree(buf);
					return;
				}
				aid->kbd_set[0] = HID_FEATURE_REPORT + 1;
				aid->kbd_set[1] = rep->id;
				aid->kbd_set_len = hid_report_len(rep);
				memcpy(&aid->kbd_set[2], buf, aid->kbd_set_len);
				aid->kbd_set_len += 2;
				kfree(buf);
				aid->kbd_power_id = rep->id;
				aid->kbd_retries = 0;
				ret = aid_command_locked(aid, AID_HID_SET_REPORT, aid->ep_hid,
							 aid->kbd_set, aid->kbd_set_len, NULL,
							 NULL, 0);
				dev_info(aid->dev, "keyboard power feature set (%*ph): %d\n",
					 (int)aid->kbd_set_len, aid->kbd_set, ret < 0 ? ret : 0);
				return;
			}
		}
	}
}

static bool aid_find_feature(struct hid_device *hid, u32 usage, struct aid_feature *ft)
{
	struct hid_report *rep;
	unsigned int i, j;

	list_for_each_entry(rep, &hid->report_enum[HID_FEATURE_REPORT].report_list, list)
		for (i = 0; i < rep->maxfield; i++) {
			struct hid_field *f = rep->field[i];

			if (!(f->flags & HID_MAIN_ITEM_VARIABLE))
				continue;
			for (j = 0; j < f->maxusage && j < f->report_count; j++)
				if (f->usage[j].hid == usage) {
					ft->rep = rep;
					ft->field = f;
					ft->idx = j;
					return true;
				}
		}
	ft->rep = NULL;
	return false;
}

static int aid_send_feature(struct apple_aid *aid, struct hid_report *rep)
{
	u8 *buf = hid_alloc_report_buf(rep, GFP_KERNEL);
	int ret;

	if (!buf)
		return -ENOMEM;
	hid_output_report(rep, buf);
	ret = aid_hid_raw_request(rep->device, rep->id, buf, hid_report_len(rep),
				  HID_FEATURE_REPORT, HID_REQ_SET_REPORT);
	kfree(buf);
	return ret < 0 ? ret : 0;
}

static void aid_feature_set(struct aid_feature *ft, s32 v)
{
	if (ft->rep)
		ft->field->value[ft->idx] = clamp(v, ft->field->logical_minimum,
						  ft->field->logical_maximum);
}

/*
 * Keyboard backlight as iPadOS drives it: level (with a fade time) first,
 * then "enable" if the light was off; off is "enable" = 0. The accessory
 * runs the fade itself. Nothing is read back. kbl_lock held.
 */
static int aid_kbl_apply(struct apple_aid *aid)
{
	struct hid_field *lf = aid->kbl_level.field;
	unsigned int b = aid->kbl_value;
	int ret = 0;

	if (!aid->kbl_ready)
		return 0;
	if (b) {
		aid_feature_set(&aid->kbl_level, lf->logical_minimum +
				(s32)div_s64((s64)(b - 1) * (lf->logical_maximum -
							     lf->logical_minimum), 99));
		aid_feature_set(&aid->kbl_fade, 500);
		ret = aid_send_feature(aid, aid->kbl_level.rep);
		if (!ret && aid->kbl_on != 1) {
			aid_feature_set(&aid->kbl_en_fade, 500);
			aid_feature_set(&aid->kbl_enable, 1);
			ret = aid_send_feature(aid, aid->kbl_enable.rep);
		}
	} else if (aid->kbl_on != 0) {
		aid_feature_set(&aid->kbl_en_fade, 350);
		aid_feature_set(&aid->kbl_enable, 0);
		ret = aid_send_feature(aid, aid->kbl_enable.rep);
	}
	if (!ret)
		aid->kbl_on = !!b;
	return ret;
}

static int aid_led_set(struct led_classdev *led, enum led_brightness b)
{
	struct apple_aid *aid = container_of(led, struct apple_aid, led);
	int ret;

	mutex_lock(&aid->kbl_lock);
	aid->kbl_value = min_t(unsigned int, b, 100);
	ret = aid_kbl_apply(aid);
	mutex_unlock(&aid->kbl_lock);
	return ret;
}

/*
 * A HID driver bound: find the backlight features and light up. The report
 * and field objects belong to the HID core and go away when the driver
 * unbinds, see aid_hid_stop().
 */
static void aid_kbl_bind(struct apple_aid *aid, struct hid_device *hid)
{
	int ret;

	mutex_lock(&aid->kbl_lock);
	aid_find_feature(hid, HID_USAGE_KBL_FADE, &aid->kbl_fade);
	aid_find_feature(hid, HID_USAGE_KBL_EN_FADE, &aid->kbl_en_fade);
	aid->kbl_ready = aid_find_feature(hid, HID_USAGE_KBL_LEVEL, &aid->kbl_level) &&
			 aid_find_feature(hid, HID_USAGE_KBL_ENABLE, &aid->kbl_enable);
	/* the fade times ride along in the same two reports */
	if (aid->kbl_fade.rep != aid->kbl_level.rep)
		aid->kbl_fade.rep = NULL;
	if (aid->kbl_en_fade.rep != aid->kbl_enable.rep)
		aid->kbl_en_fade.rep = NULL;
	aid->kbl_on = -1;
	ret = aid_kbl_apply(aid);
	mutex_unlock(&aid->kbl_lock);
	if (ret)
		dev_warn(aid->dev, "keyboard backlight: %d\n", ret);
}

static void aid_kbl_unbind(struct apple_aid *aid)
{
	mutex_lock(&aid->kbl_lock);
	aid->kbl_ready = false;
	mutex_unlock(&aid->kbl_lock);
}

/* Offer the LED once; it stays while the driver is bound, also without a keyboard */
static void aid_kbl_led(struct apple_aid *aid)
{
	bool ready;
	int ret;

	mutex_lock(&aid->kbl_lock);
	ready = aid->kbl_ready;
	mutex_unlock(&aid->kbl_lock);
	if (!ready || aid->led_registered)
		return;

	aid->led.name = "smartconnector::kbd_backlight";
	aid->led.max_brightness = 100;
	aid->led.brightness = aid->kbl_value;
	aid->led.brightness_set_blocking = aid_led_set;
	ret = led_classdev_register(aid->dev, &aid->led);
	if (ret)
		dev_warn(aid->dev, "keyboard backlight LED: %d\n", ret);
	else
		aid->led_registered = true;
}

/* The touchpad counts Y from the bottom edge; note where the Y fields are. */
static void aid_find_y(struct apple_aid *aid, struct hid_device *hid)
{
	struct hid_report *rep;
	unsigned int i, j;

	aid->n_flip = 0;
	list_for_each_entry(rep, &hid->report_enum[HID_INPUT_REPORT].report_list, list) {
		for (i = 0; i < rep->maxfield; i++) {
			struct hid_field *f = rep->field[i];

			if (f->application != HID_DG_TOUCHPAD || f->report_size > 16 ||
			    f->logical_maximum <= 0 || f->logical_minimum || !rep->id)
				continue;
			for (j = 0; j < f->maxusage && j < f->report_count; j++) {
				struct aid_flip *fl = &aid->flip[aid->n_flip];

				if (f->usage[j].hid != HID_GD_Y ||
				    aid->n_flip >= ARRAY_SIZE(aid->flip))
					continue;
				fl->id = rep->id;
				fl->offset = f->report_offset + j * f->report_size;
				fl->size = f->report_size;
				fl->max = f->logical_maximum;
				aid->n_flip++;
			}
		}
	}
}

static void aid_flip_y(struct apple_aid *aid, u8 *p, size_t n)
{
	unsigned int i, k;

	for (i = 0; i < aid->n_flip; i++) {
		const struct aid_flip *fl = &aid->flip[i];
		u32 v = 0;

		if (fl->id != p[0] || 8 * (n - 1) < fl->offset + fl->size)
			continue;
		for (k = 0; k < fl->size; k++)
			if (p[1 + (fl->offset + k) / 8] & BIT((fl->offset + k) % 8))
				v |= BIT(k);
		v = v > fl->max ? 0 : fl->max - v;
		for (k = 0; k < fl->size; k++) {
			u8 *b = &p[1 + (fl->offset + k) / 8], m = BIT((fl->offset + k) % 8);

			*b = (v & BIT(k)) ? *b | m : *b & ~m;
		}
	}
}

static int aid_hid_start(struct hid_device *hid)
{
	struct apple_aid *aid = hid->driver_data;

	if (aid->combo_touch)
		aid_find_y(aid, hid);
	aid_keyboard_power(aid, hid);
	aid_kbl_bind(aid, hid);
	return 0;
}

static void aid_hid_stop(struct hid_device *hid)
{
	struct apple_aid *aid = hid->driver_data;

	aid_kbl_unbind(aid);
}

static int aid_hid_open(struct hid_device *hid)
{
	return 0;
}

static void aid_hid_close(struct hid_device *hid)
{
}

static const struct hid_ll_driver aid_hid_ll_driver = {
	.start = aid_hid_start,
	.stop = aid_hid_stop,
	.open = aid_hid_open,
	.close = aid_hid_close,
	.parse = aid_hid_parse,
	.raw_request = aid_hid_raw_request,
	.output_report = aid_hid_output_report,
};

/*
 * The touchpad of the Combo Touch numbers its contacts with the digitizer
 * usage "transducer index" (0x38). hid-multitouch looks for "contact
 * identifier" (0x51), and the HID core only hands a device to it when it
 * sees that usage. Rewrite the usage in place; true if there was one.
 */
static bool aid_fix_touchpad(u8 *d, size_t len)
{
	unsigned int page = 0;
	bool found = false;
	size_t o = 0;

	while (o < len) {
		unsigned int size = d[o] & 3, tag = d[o] & 0xfc;

		if (d[o] == 0xfe) {		/* long item */
			if (o + 2 >= len)
				break;
			o += 3 + d[o + 1];
			continue;
		}
		if (size == 3)
			size = 4;
		if (o + 1 + size > len)
			break;
		if (tag == 0x04 && size)	/* Usage Page */
			page = size == 1 ? d[o + 1] : get_unaligned_le16(&d[o + 1]);
		else if (tag == 0x08 && size == 1 && page == 0x0d && d[o + 1] == 0x38) {
			d[o + 1] = 0x51;
			found = true;
		}
		o += 1 + size;
	}
	return found;
}

/*
 * The touchpad is a clickpad with one switch, but declares two buttons.
 * With one button hid-multitouch marks it as a button pad, and user space
 * then offers a secondary click by two fingers or by area. Turn the second
 * button bit into padding (same descriptor length).
 */
static void aid_fix_buttons(u8 *d, size_t len)
{
	static const u8 two[] = { 0x05, 0x09, 0x19, 0x01, 0x29, 0x02, 0x95, 0x02, 0x75, 0x01,
				  0x81, 0x02, 0x95, 0x06, 0x81, 0x01 };
	static const u8 one[] = { 0x05, 0x09, 0x19, 0x01, 0x29, 0x01, 0x95, 0x01, 0x75, 0x01,
				  0x81, 0x02, 0x95, 0x07, 0x81, 0x01 };
	size_t o;

	for (o = 0; o + sizeof(two) <= len; o++)
		if (!memcmp(d + o, two, sizeof(two))) {
			memcpy(d + o, one, sizeof(one));
			return;
		}
}

/*
 * Logitech Combo Touch (046d:d111), consumer keys that mean something else
 * than they say: the key at the top left, where a keyboard has Escape, sends
 * "Menu" (0x40), and the lock key at the top right sends "Power" (0x30),
 * which iPadOS takes as "lock the screen". Replace the short usage item by
 * another usage item; returns the new length.
 */
static size_t aid_fix_usage(u8 *d, size_t len, size_t size, u8 usage, const u8 *item,
			    size_t ilen)
{
	unsigned int page = 0;
	size_t o = 0;

	while (o < len) {
		unsigned int isize = d[o] & 3, tag = d[o] & 0xfc;

		if (d[o] == 0xfe) {
			if (o + 2 >= len)
				break;
			o += 3 + d[o + 1];
			continue;
		}
		if (isize == 3)
			isize = 4;
		if (o + 1 + isize > len)
			break;
		if (tag == 0x04 && isize)
			page = isize == 1 ? d[o + 1] : get_unaligned_le16(&d[o + 1]);
		else if (tag == 0x08 && isize == 1 && page == 0x0c && d[o + 1] == usage) {
			if (len + ilen - 2 > size)
				break;
			memmove(d + o + ilen, d + o + 2, len - o - 2);
			memcpy(d + o, item, ilen);
			return len + ilen - 2;
		}
		o += 1 + isize;
	}
	return len;
}

static int aid_hid_add(struct apple_aid *aid)
{
	struct hid_device *hid;
	u8 rcmd = 0, *desc;
	/* Usage (Keyboard: Escape) and Usage (Consumer: AL Terminal Lock/Screensaver) */
	static const u8 escape[] = { 0x0b, 0x29, 0x00, 0x07, 0x00 };
	static const u8 lock[] = { 0x0a, 0x9e, 0x01 };
	bool touchpad = false;
	size_t n;
	int ret;

	if (aid->ep_hid < 0)
		return 0;

	desc = kmalloc(HID_MAX_DESCRIPTOR_SIZE + 8, GFP_KERNEL);
	if (!desc)
		return -ENOMEM;
	ret = aid_command_locked(aid, AID_HID_GET_DESC, aid->ep_hid, NULL, 0, &rcmd, desc,
				 HID_MAX_DESCRIPTOR_SIZE);
	/* a descriptor that fills the buffer was probably cut off */
	if (ret >= 0 && (rcmd != AID_HID_DESC || ret <= 5 || ret >= HID_MAX_DESCRIPTOR_SIZE))
		ret = -EPROTO;
	if (ret < 0) {
		kfree(desc);
		return ret;
	}
	aid->desc = desc;
	aid->desc_len = ret;
	aid->combo_touch = get_unaligned_be16(desc) == 0x046d &&
			   get_unaligned_be16(desc + 2) == 0xd111;
	if (aid->combo_touch) {
		n = ret - 5;
		touchpad = aid_fix_touchpad(desc + 5, n);
		if (touchpad)
			aid_fix_buttons(desc + 5, n);
		n = aid_fix_usage(desc + 5, n, HID_MAX_DESCRIPTOR_SIZE + 3, 0x40, escape,
				  sizeof(escape));
		n = aid_fix_usage(desc + 5, n, HID_MAX_DESCRIPTOR_SIZE + 3, 0x30, lock,
				  sizeof(lock));
		aid->desc_len = 5 + n;
	}

	hid = hid_allocate_device();
	if (IS_ERR(hid))
		return PTR_ERR(hid);
	hid->ll_driver = &aid_hid_ll_driver;
	hid->driver_data = aid;
	hid->dev.parent = aid->dev;
	hid->bus = BUS_HOST;
	hid->vendor = get_unaligned_be16(desc);
	hid->product = get_unaligned_be16(desc + 2);
	hid->country = desc[4];
	if (touchpad)
		hid->group = HID_GROUP_MULTITOUCH;
	snprintf(hid->name, sizeof(hid->name), "Apple Smart Connector %04X:%04X",
		 hid->vendor, hid->product);
	snprintf(hid->phys, sizeof(hid->phys), "%s/ep%d", dev_name(aid->dev), aid->ep_hid);

	aid->kbd_power_id = 0;
	aid->kbd_enabled = -1;
	aid->n_flip = 0;
	ret = hid_add_device(hid);
	if (ret) {
		dev_err(aid->dev, "HID device failed: %d\n", ret);
		hid_destroy_device(hid);
		return ret;
	}
	aid->hid = hid;
	aid_kbl_led(aid);
	dev_info(aid->dev, "HID %04x:%04x, report descriptor %zu bytes\n", hid->vendor,
		 hid->product, aid->desc_len - 5);
	return 0;
}

static void aid_input(struct apple_aid *aid, const u8 *p, size_t n)
{
	if (!n || n > sizeof(aid->inbuf) || !aid->hid)
		return;
	aid->n_reports++;
	if (aid->kbd_power_id && p[0] == aid->kbd_power_id) {
		int on = n > 1 && (p[1] & 1);

		if (on != aid->kbd_enabled)
			dev_info_ratelimited(aid->dev, "keyboard %s (%*ph)\n",
					     on ? "enabled" : "disabled", (int)n, p);
		if (on && aid->kbd_enabled != 1) {
			/* the backlight setting from before the keyboard was on is lost */
			mutex_lock(&aid->kbl_lock);
			aid->kbl_on = -1;
			aid_kbl_apply(aid);
			mutex_unlock(&aid->kbl_lock);
		}
		aid->kbd_enabled = on;
		/* the accessory forgot or never took the feature: set it again */
		if (!on && aid->kbd_set_len && aid->kbd_retries++ < 3)
			aid_command_locked(aid, AID_HID_SET_REPORT, aid->ep_hid, aid->kbd_set,
					   aid->kbd_set_len, NULL, NULL, 0);
		return;
	}
	/* the HID core may look at a whole report, also if the accessory sent less */
	memcpy(aid->inbuf, p, n);
	memset(aid->inbuf + n, 0, sizeof(aid->inbuf) - n);
	if (aid->n_flip)
		aid_flip_y(aid, aid->inbuf, n);
	hid_safe_input_report(aid->hid, HID_INPUT_REPORT, aid->inbuf, sizeof(aid->inbuf), n, 1);
}

/* ---------------------------------------------------------------------- */
/* Session                                                                  */

static void aid_dispatch(struct apple_aid *aid, const struct aid_frame *fr)
{
	size_t o = 0;

	if (fr->ep == aid->ep_hid) {
		switch (fr->cmd) {
		case AID_HID_INPUT:
			aid_input(aid, fr->data, fr->len);
			break;
		case AID_HID_INPUTS:
			/* several reports, each behind a length byte that counts itself */
			while (o < fr->len) {
				size_t l = fr->data[o];

				if (l < 2 || o + l > fr->len)
					break;
				aid_input(aid, &fr->data[o + 1], l - 1);
				o += l;
			}
			break;
		}
	} else if (fr->ep == aid->ep_iap) {
		if (fr->cmd == AID_IAP_RECV)
			iap_feed(aid, fr->data, fr->len);
	} else {
		dev_dbg(aid->dev, "endpoint %u: 0x%02x %*ph\n", fr->ep, fr->cmd, fr->len,
			fr->data);
	}
}

static bool aid_pop_stash(struct apple_aid *aid, struct aid_frame *fr)
{
	bool ret = false;

	mutex_lock(&aid->io_lock);
	if (aid->stash_n) {
		*fr = aid->stash[0];
		aid->stash_n--;
		memmove(&aid->stash[0], &aid->stash[1], aid->stash_n * sizeof(aid->stash[0]));
		ret = true;
	}
	mutex_unlock(&aid->io_lock);
	return ret;
}

static int aid_session(struct apple_aid *aid)
{
	unsigned long last_data = jiffies;
	unsigned int errors = 0, cancels = 0;
	struct aid_frame fr;
	int ret;

	aid->n_sessions++;
	ret = aid_identify(aid);
	if (ret)
		return ret;
	ret = aid_endpoints(aid);
	if (ret)
		return ret;

	mutex_lock(&aid->io_lock);
	aid->cseq = aid->rseq = 1;
	aid->pending = false;
	aid->stash_n = 0;
	aid->up = true;
	mutex_unlock(&aid->io_lock);
	aid->iap_rx_len = aid->iap_msg_len = aid->iap_out_n = 0;
	aid->iap_up = aid->iap_started = false;

	/* the order of iPadOS: HID first, the authentication runs behind it */
	ret = aid_hid_add(aid);
	if (ret)
		return ret;
	if (aid->ep_ea >= 0)
		aid_command_locked(aid, 0x0d, aid->ep_ea, NULL, 0, NULL, NULL, 0);
	if (aid->ep_pd >= 0) {
		aid_command_locked(aid, 0x80, aid->ep_pd, NULL, 0, NULL, NULL, 0);
		aid_command_locked(aid, 0x07, aid->ep_pd, NULL, 0, NULL, NULL, 0);
	}
	ret = aid_authenticate(aid);
	if (ret) {
		dev_warn(aid->dev, "MFi coprocessor: %d\n", ret);
		return ret;
	}

	while (aid_active(aid)) {
		while (aid_pop_stash(aid, &fr)) {
			aid_dispatch(aid, &fr);
			last_data = jiffies;
		}
		if (aid->iap_out_n && !aid->pending) {
			ret = iap_flush(aid);
			if (ret == -ECONNRESET || ret == -ESHUTDOWN)
				return ret;
			continue;
		}

		if (!aid->pending && time_after(jiffies, last_data + HZ))
			wait_event_idle_timeout(aid->wq,
						test_bit(AID_WAKE, &aid->flags) || aid->stash_n ||
						!aid_active(aid),
						msecs_to_jiffies(clamp(aid_idle_gap_ms, 1u, 1000u)));
		clear_bit(AID_WAKE, &aid->flags);

		mutex_lock(&aid->io_lock);
		ret = aid_read(aid, &fr, aid->pending ? 131 : clamp(aid_poll_ms, 20u, 500u));
		if (ret == -ETIMEDOUT)
			aid->pending = false;
		mutex_unlock(&aid->io_lock);

		if (!ret) {
			errors = cancels = 0;
			aid->fails = aid->resets = 0;
			last_data = jiffies;
			aid_dispatch(aid, &fr);
		} else if (ret == -ECONNRESET) {
			return ret;
		} else if (ret != -ETIMEDOUT) {
			/* a wake-up from the accessory ends the poll: read again at once */
			apple_orion_idbus_break(aid->orion);
			/* ... but not for ever if the wake signal is stuck */
			if (ret == -ECANCELED ? ++cancels > 500 : ++errors > 50)
				return -EIO;
		}
	}
	return 0;
}

static void aid_teardown(struct apple_aid *aid)
{
	struct hid_device *hid = aid->hid;

	mutex_lock(&aid->io_lock);
	aid->up = false;
	mutex_unlock(&aid->io_lock);

	aid_kbl_unbind(aid);

	aid->hid = NULL;
	if (hid)
		hid_destroy_device(hid);
	kfree(aid->desc);
	aid->desc = NULL;
}

static int aid_thread(void *data)
{
	struct apple_aid *aid = data;
	int ret;

	while (!kthread_should_stop()) {
		wait_event_interruptible(aid->wq, kthread_should_stop() ||
					 test_bit(AID_RUN, &aid->flags));
		if (kthread_should_stop())
			break;

		mutex_lock(&aid->session_lock);
		/* apple_aid_stop() may have come in between: it waits for this lock */
		if (!test_bit(AID_RUN, &aid->flags)) {
			mutex_unlock(&aid->session_lock);
			continue;
		}
		clear_bit(AID_RESTART, &aid->flags);
		ret = aid_session(aid);
		aid_teardown(aid);
		mutex_unlock(&aid->session_lock);

		if (!test_bit(AID_RUN, &aid->flags))
			continue;
		if (ret == -ECONNRESET || test_bit(AID_RESTART, &aid->flags)) {
			aid->n_resets++;
			dev_info_ratelimited(aid->dev, "accessory restarted the session\n");
			if (++aid->resets < 50) {
				aid_sleep(50);
				continue;
			}
		}
		if (ret && ++aid->fails >= 5) {
			dev_err(aid->dev, "giving up on the ID bus accessory: %d\n", ret);
			clear_bit(AID_RUN, &aid->flags);
			continue;
		}
		if (ret)
			aid_sleep(500);
	}
	return 0;
}

void apple_aid_start(struct apple_aid *aid)
{
	if (!aid || test_and_set_bit(AID_RUN, &aid->flags))
		return;
	aid->fails = aid->resets = 0;
	wake_up(&aid->wq);
}

void apple_aid_stop(struct apple_aid *aid)
{
	if (!aid)
		return;
	clear_bit(AID_RUN, &aid->flags);
	wake_up(&aid->wq);
	/* wait until the session is gone */
	mutex_lock(&aid->session_lock);
	mutex_unlock(&aid->session_lock);
}

/* IRQ thread */
void apple_aid_wake(struct apple_aid *aid)
{
	if (!aid)
		return;
	aid->n_wakes++;
	set_bit(AID_WAKE, &aid->flags);
	wake_up(&aid->wq);
}

static int aid_stats_show(struct seq_file *s, void *unused)
{
	struct apple_aid *aid = s->private;

	seq_printf(s, "run %d up %d sessions %u resets %u fails %u\n",
		   test_bit(AID_RUN, &aid->flags), aid->up, aid->n_sessions, aid->n_resets,
		   aid->fails);
	seq_printf(s, "endpoints hid %d auth %d iap %d ea %d pd %d\n", aid->ep_hid, aid->ep_auth,
		   aid->ep_iap, aid->ep_ea, aid->ep_pd);
	seq_printf(s, "iap2 up %d started %d\nkeyboard power report %u enabled %d\n", aid->iap_up,
		   aid->iap_started, aid->kbd_power_id, aid->kbd_enabled);
	seq_printf(s, "polls %u frames %u reports %u wakes %u errors %u\n", aid->n_polls,
		   aid->n_frames, aid->n_reports, aid->n_wakes, aid->n_errors);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(aid_stats);

struct apple_aid *apple_aid_create(struct apple_orion *orion, struct device *dev,
				   struct dentry *debugfs)
{
	struct apple_aid *aid;

	aid = kzalloc(sizeof(*aid), GFP_KERNEL);
	if (!aid)
		return ERR_PTR(-ENOMEM);
	aid->orion = orion;
	aid->dev = dev;
	aid->ep_hid = aid->ep_auth = aid->ep_iap = aid->ep_ea = aid->ep_pd = -1;
	aid->kbd_enabled = -1;
	init_waitqueue_head(&aid->wq);
	mutex_init(&aid->session_lock);
	mutex_init(&aid->io_lock);
	mutex_init(&aid->kbl_lock);
	aid->kbl_value = 50;

	aid->thread = kthread_run(aid_thread, aid, "apple-aid");
	if (IS_ERR(aid->thread)) {
		int ret = PTR_ERR(aid->thread);

		kfree(aid);
		return ERR_PTR(ret);
	}
	aid->dbg_file = debugfs_create_file("aid", 0400, debugfs, aid, &aid_stats_fops);
	return aid;
}

void apple_aid_destroy(struct apple_aid *aid)
{
	if (IS_ERR_OR_NULL(aid))
		return;
	debugfs_remove(aid->dbg_file);
	clear_bit(AID_RUN, &aid->flags);
	kthread_stop(aid->thread);
	if (aid->led_registered)
		led_classdev_unregister(&aid->led);
	kfree(aid);
}
