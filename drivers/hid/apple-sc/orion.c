// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple iPad Smart Connector (draft): Orion ID bus controller
 * ("orion,bellatrix" in the ADT of J417, I2C 0x13 on i2c2, IRQ on AOP
 * GPIO 22, boost enable on AP GPIO 94).
 *
 * The register sequences follow AppleOrionBellatrix/AppleOrionIC in iPadOS
 * 24B156 (kext com.apple.driver.AppleOrion); the addresses in the comments
 * are its kernel VAs. Detection, accessory power and the ID bus transfers
 * run on hardware; the high speed (UART) mode is untested. Register bit
 * meanings marked "derived" come from how iPadOS uses them, not from a
 * datasheet or a bus capture.
 */
#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/sched.h>
#include <linux/seq_file.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#include "apple-sc.h"

#define ORION_CONFIG		0x00 /* bit 0 provider suspend, bit 2 HS mode, bit 5 DNC */
#define ORION_CONFIG_SUSPEND	BIT(0)
#define ORION_CONFIG_HS		BIT(2)
#define ORION_CONFIG_DNC		BIT(5)	/* set: the IC stops asking for the ID every second */
#define ORION_REG06		0x06	/* rev. 0xa0: bits 5:4 = 2 on connect (f7a4c0) */
#define ORION_POWER		0x01 /* bit 0 input power, bit 6 provider off, 5:4 status */
#define ORION_POWER_INPUT	BIT(0)
#define ORION_POWER_STATUS	GENMASK(5, 4)
#define ORION_POWER_PROV_OFF	BIT(6)
#define ORION_PWROUT		0x02 /* 2:0 accessory current level */
#define ORION_PWROUT_LEVEL	GENMASK(2, 0)
#define ORION_TWEAK		0x03
#define ORION_IDBUS_CTRL	0x05 /* 0x04 break, 0x08 bus reset */
#define ORION_STATUS0		0x0c /* bit 2 no connection (active low CON_DET), bit 7 ID valid */
#define ORION_STATUS0_NOCON	BIT(2)
#define ORION_STATUS0_IDVALID	BIT(7)
#define ORION_EVENT		0x0d
#define ORION_EV_ACC_PWR	BIT(0)
#define ORION_EV_IDBUS_WAKE	BIT(1)
#define ORION_EV_CONNECT	BIT(2)
#define ORION_EV_DIGITAL_ID	BIT(3)
#define ORION_EV_RX_DONE	BIT(4)
#define ORION_EV_CRC_ERR	BIT(5)
#define ORION_EV_ID_TIMEOUT	BIT(6)
#define ORION_EV_IO_FAULT	BIT(7)
#define ORION_EV_W0C		GENMASK(6, 4) /* written back as 0 to clear (derived) */
#define ORION_FAULTA		0x10
#define ORION_FAULTB		0x11
#define ORION_FAULTB_EVBUS	BIT(3)
#define ORION_FAULTB_PCDNAF	BIT(4)
#define ORION_STATUS1		0x16 /* bit 1 external VBUS */
#define ORION_STATUS2		0x17 /* bit 0 accessory is a consumer, bit 1 a provider */
#define ORION_STATUS2_CONSUMER	BIT(0)
#define ORION_STATUS2_PROVIDER	BIT(1)
#define ORION_FIFO		0x20 /* ID bus RX FIFO; TX bytes end below 0x60 */
#define ORION_XFER_RXLEN	0x60 /* 2 * (rxlen - 1); 0x01 stops the ID bus */
#define ORION_XFER_TXLEN	0x61 /* (txlen - 1) << 1 | go */
#define ORION_SYSID		0x71
#define ORION_CHIPID		0x73 /* reads 0x74 */
#define ORION_IDRESP		0x74 /* 0x75, six ID bytes, CRC */
#define ORION_REVISION		0xd1

#define ORION_CHIPID_VAL	0x74
#define ORION_IDRESP_TYPE	0x75
#define ORION_XFER_MAX_TX	0x40
#define ORION_XFER_MAX_RX	0x3f

/* Work flags */
enum {
	ORION_W_CONNECT,
	ORION_W_DIGITAL_ID,
	ORION_W_IDBUS_WAKE,
	ORION_W_ID_TIMEOUT,
	ORION_W_LINK_FAILED,
};

enum orion_role {
	ORION_ROLE_NONE = 0,
	ORION_ROLE_PROVIDER = 1,	/* accessory powers the iPad */
	ORION_ROLE_CONSUMER = 2,	/* iPad powers the accessory (keyboard) */
};

static bool power_high;
module_param(power_high, bool, 0644);
MODULE_PARM_DESC(power_high, "Accessory current level 3 (1 A, iPadOS mode 4) instead of 0 (mode 2, as for HSAID bulk data)");

static int link_limit;
module_param(link_limit, int, 0644);
MODULE_PARM_DESC(link_limit, "Current limit code in the link state command (0: <= 499 mA, 1: <= 999 mA, 2: more)");

static unsigned int id_timeout_ms = 500;
module_param(id_timeout_ms, uint, 0644);
MODULE_PARM_DESC(id_timeout_ms, "Wait this long for the digital ID after a connect before powering the accessory anyway");

static unsigned int settle_ms = 50;
module_param(settle_ms, uint, 0644);
MODULE_PARM_DESC(settle_ms, "Wait this long after switching the accessory power on before the link state command");

static bool hsaid;
module_param(hsaid, bool, 0644);
MODULE_PARM_DESC(hsaid, "Use the HSAID UART link for accessories that offer it (untested: no such accessory at hand). Default: AID on the ID bus");

static unsigned int link_retries = 3;
module_param(link_retries, uint, 0644);
MODULE_PARM_DESC(link_retries, "Link state attempts per connect");

struct apple_orion {
	struct device *dev;
	struct i2c_client *client;
	struct regmap *regmap;
	struct gpio_desc *boost;
	int irq;
	bool irq_on;

	struct mutex lock;		/* connection state, link ops */
	struct work_struct work;
	struct delayed_work id_timeout;
	struct delayed_work retry;
	unsigned long work_flags;
	unsigned int io_errors;

	u8 shadow_power;		/* Reg 0x01, starts as 0x03 (f6ed80) */
	u8 revision;
	enum orion_role role;
	bool powered;
	unsigned long powered_at;	/* jiffies */
	bool hs;
	bool link_noted;		/* "giving up"/"no driver" logged once per connect */
	bool have_id;
	unsigned int link_tries;
	u8 id[6];

	struct mutex xfer_lock;		/* ID bus transfer, shared with the IRQ thread */
	struct completion xfer_done;
	unsigned int xfer_rxlen;	/* not 0 while a transfer is open */
	int xfer_status;
	u8 xfer_rx[ORION_XFER_MAX_RX + 1];

	const struct apple_hsaid_link_ops *link_ops;
	void *link_ctx;
	bool link_up;

	struct apple_aid *aid;
	bool aid_on;			/* the AID transport runs for this connect */
	bool dnc;			/* ORION_CONFIG_DNC set for this connect */
	struct mutex bus_lock;		/* one ID bus transfer at a time */

	struct mutex dbg_lock;		/* debugfs xfer */
	char dbg_res[256];
	unsigned int dbg_len;
	unsigned int wakes;		/* IDBUS_WAKE events */
	u8 evlog[32];			/* last event register values */
	unsigned int evn;
	struct dentry *debugfs;
};

static const struct regmap_config orion_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
	.cache_type = REGCACHE_NONE,
};

static int orion_read(struct apple_orion *orion, unsigned int reg, u8 *val)
{
	unsigned int v;
	int ret;

	ret = regmap_read(orion->regmap, reg, &v);
	if (ret) {
		dev_err_ratelimited(orion->dev, "read 0x%02x failed: %d\n", reg, ret);
		return ret;
	}
	*val = v;
	return 0;
}

static int orion_write(struct apple_orion *orion, unsigned int reg, u8 val)
{
	int ret = regmap_write(orion->regmap, reg, val);

	if (ret)
		dev_err_ratelimited(orion->dev, "write 0x%02x = 0x%02x failed: %d\n",
				    reg, val, ret);
	return ret;
}

static void orion_kick(struct apple_orion *orion, int flag)
{
	set_bit(flag, &orion->work_flags);
	queue_work(system_freezable_wq, &orion->work);
}

/* ---------------------------------------------------------------------- */
/* ID bus transfer (AppleOrionIDBus::startTransfer f6e51c, RX in f74a60)   */

static int orion_idbus_stop(struct apple_orion *orion)
{
	/* IDBus +0x590 (f6ea5c) */
	return orion_write(orion, ORION_XFER_RXLEN, 0x01);
}

static int orion_idbus_xfer(struct apple_orion *orion, const u8 *tx, unsigned int txlen,
			    u8 *rx, unsigned int rxlen, unsigned int timeout_ms)
{
	u8 buf[ORION_XFER_MAX_TX + 2];
	unsigned int i;
	long left;
	int ret;

	if (!txlen || txlen > ORION_XFER_MAX_TX || !rxlen || rxlen > ORION_XFER_MAX_RX)
		return -EINVAL;

	/* TX bytes reversed so that the first one lands on 0x5f */
	for (i = 0; i < txlen; i++)
		buf[i] = tx[txlen - 1 - i];
	buf[txlen] = 2 * (rxlen - 1);
	buf[txlen + 1] = ((txlen - 1) << 1) | 1;

	mutex_lock(&orion->xfer_lock);
	reinit_completion(&orion->xfer_done);
	orion->xfer_status = -EINPROGRESS;
	orion->xfer_rxlen = rxlen;
	mutex_unlock(&orion->xfer_lock);

	ret = orion_write(orion, ORION_FIFO, 0x00);
	if (!ret)
		ret = regmap_bulk_write(orion->regmap, ORION_XFER_RXLEN - txlen, buf, txlen + 2);
	if (ret)
		goto out;

	/* The host adds no CRC; the IC appends and checks it (derived) */
	/* a kernel thread polls here all day: wait without adding to the load average */
	if (current->flags & PF_KTHREAD)
		left = wait_for_completion_interruptible_timeout(&orion->xfer_done,
								 msecs_to_jiffies(timeout_ms));
	else
		left = wait_for_completion_timeout(&orion->xfer_done,
						   msecs_to_jiffies(timeout_ms));
	if (left <= 0) {
		ret = -ETIMEDOUT;
		orion_idbus_stop(orion);
		goto out;
	}

	mutex_lock(&orion->xfer_lock);
	ret = orion->xfer_status;
	if (!ret)
		memcpy(rx, orion->xfer_rx, rxlen);
	mutex_unlock(&orion->xfer_lock);
out:
	mutex_lock(&orion->xfer_lock);
	orion->xfer_rxlen = 0;
	mutex_unlock(&orion->xfer_lock);
	return ret;
}

/* IRQ thread: an RX-done event; returns true if it was an ID response */
static bool orion_rx_done(struct apple_orion *orion)
{
	bool digital_id = false;
	u8 b;

	mutex_lock(&orion->xfer_lock);
	if (orion->xfer_rxlen && orion->xfer_status != -EINPROGRESS) {
		/* the transfer ended already (timeout, wake): not ours any more */
	} else if (orion->xfer_rxlen) {
		/* rxlen + 1 bytes from 0x20, the last is the CRC (f74a60) */
		orion->xfer_status = regmap_bulk_read(orion->regmap, ORION_FIFO,
						      orion->xfer_rx, orion->xfer_rxlen + 1);
		if (orion->xfer_status)
			dev_err(orion->dev, "ID bus response read failed: %d\n",
				orion->xfer_status);
		complete(&orion->xfer_done);
	} else if (!orion_read(orion, ORION_FIFO, &b)) {
		if (b == ORION_IDRESP_TYPE)
			digital_id = true;
		else
			dev_warn_ratelimited(orion->dev, "unexpected ID bus response 0x%02x\n",
					     b);
	}
	mutex_unlock(&orion->xfer_lock);

	return digital_id;
}

static void orion_xfer_error(struct apple_orion *orion, int err)
{
	mutex_lock(&orion->xfer_lock);
	if (orion->xfer_rxlen && orion->xfer_status == -EINPROGRESS) {
		orion->xfer_status = err;
		complete(&orion->xfer_done);
	}
	mutex_unlock(&orion->xfer_lock);
}

int apple_orion_idbus_xfer(struct apple_orion *orion, const u8 *tx, unsigned int txlen,
			   u8 *rx, unsigned int rxlen, unsigned int timeout_ms)
{
	guard(mutex)(&orion->bus_lock);
	return orion_idbus_xfer(orion, tx, txlen, rx, rxlen, timeout_ms);
}

/* 20 us break: ends a failed transfer on the accessory's side */
void apple_orion_idbus_break(struct apple_orion *orion)
{
	guard(mutex)(&orion->bus_lock);
	orion_write(orion, ORION_IDBUS_CTRL, 0x04);
	usleep_range(1000, 1500);
}

/* ---------------------------------------------------------------------- */
/* Power, HS mode                                                           */

static int orion_set_provider(struct apple_orion *orion, bool enable)
{
	/* iPadOS: power mode 4 (level 3) if the digital ID asks for it (byte 1 > 0xef) */
	unsigned int level = enable && (power_high || (orion->have_id && orion->id[1] > 0xef)) ?
			     3 : 0;
	int ret;

	/* setPowerProviderMode f760ec: level, then Reg 0x01, then boost */
	ret = regmap_update_bits(orion->regmap, ORION_PWROUT, ORION_PWROUT_LEVEL, level);
	if (ret)
		return ret;

	if (enable)
		orion->shadow_power &= ~ORION_POWER_PROV_OFF;
	else
		orion->shadow_power |= ORION_POWER_PROV_OFF;
	ret = orion_write(orion, ORION_POWER, orion->shadow_power & ~ORION_POWER_STATUS);
	if (ret)
		return ret;

	if (orion->boost)
		gpiod_set_value_cansleep(orion->boost, enable);

	orion->powered = enable;
	orion->powered_at = jiffies;
	dev_info(orion->dev, "accessory power %s (level %u)\n", enable ? "on" : "off", level);
	return 0;
}

static int orion_set_hs(struct apple_orion *orion, bool on)
{
	unsigned int tries;
	u8 v, new;
	int ret;

	if (on == orion->hs)
		return 0;

	/* setHighSpeedMode f75d00 */
	if (on) {
		guard(mutex)(&orion->bus_lock);
		orion_idbus_stop(orion);
	}
	usleep_range(1000, 2000);

	ret = orion_read(orion, ORION_CONFIG, &v);
	for (tries = 0; !ret && tries < 10; tries++) {
		new = (v & ~ORION_CONFIG_HS) | (on ? ORION_CONFIG_HS : 0);
		if (v == new)
			break;
		ret = orion_write(orion, ORION_CONFIG, new);
		if (ret)
			break;
		usleep_range(100, 200);
		ret = orion_read(orion, ORION_CONFIG, &v);
	}
	if (!ret && v != new)
		ret = -EIO;
	if (ret) {
		dev_err(orion->dev, "HS mode %s failed: %d\n", on ? "on" : "off", ret);
		return ret;
	}

	orion->hs = on;
	dev_info(orion->dev, "HS mode %s\n", on ? "on" : "off");
	return 0;
}

/* ---------------------------------------------------------------------- */
/* Connection state, called with orion->lock held                          */

static void orion_link_down(struct apple_orion *orion)
{
	if (orion->link_up && orion->link_ops)
		orion->link_ops->link_down(orion->link_ctx);
	orion->link_up = false;
}

static void orion_disconnect(struct apple_orion *orion)
{
	if (orion->aid_on) {
		apple_aid_stop(orion->aid);
		orion->aid_on = false;
	}
	orion_link_down(orion);
	if (orion->hs)
		orion_set_hs(orion, false);
	if (orion->powered)
		orion_set_provider(orion, false);
	cancel_delayed_work(&orion->id_timeout);
	cancel_delayed_work(&orion->retry);
	if (orion->dnc) {
		regmap_update_bits(orion->regmap, ORION_CONFIG, ORION_CONFIG_DNC, 0);
		orion->dnc = false;
	}
	orion->have_id = false;
	orion->link_tries = 0;
	orion->link_noted = false;
}

static enum orion_role orion_get_role(struct apple_orion *orion)
{
	u8 s0, s2;

	/* getConDet f79780 */
	if (orion_read(orion, ORION_STATUS0, &s0))
		return ORION_ROLE_NONE;
	if (s0 & ORION_STATUS0_NOCON)
		return ORION_ROLE_NONE;
	if (orion_read(orion, ORION_STATUS2, &s2))
		return ORION_ROLE_NONE;
	if (s2 & ORION_STATUS2_CONSUMER)
		return ORION_ROLE_CONSUMER;
	if (s2 & ORION_STATUS2_PROVIDER)
		return ORION_ROLE_PROVIDER;

	dev_warn(orion->dev, "CON_DET but neither consumer nor provider (0x17 = 0x%02x)\n", s2);
	return ORION_ROLE_NONE;
}

static void orion_handle_connect(struct apple_orion *orion)
{
	enum orion_role role;

	/* handleAccessoryConnect after IOSleep(50) when a boost exists (f74a60) */
	if (orion->boost)
		msleep(50);
	role = orion_get_role(orion);
	if (role == ORION_ROLE_NONE && orion->role == ORION_ROLE_NONE)
		return;

	/*
	 * handleAccessoryConnect leaves HS mode for every connect with a role,
	 * so a quick replug (same role before and after) starts over too.
	 */
	orion_disconnect(orion);
	orion->role = role;

	switch (role) {
	case ORION_ROLE_NONE:
		dev_info(orion->dev, "accessory detached\n");
		break;
	case ORION_ROLE_PROVIDER:
		dev_info(orion->dev, "accessory attached as power source (not handled)\n");
		break;
	case ORION_ROLE_CONSUMER:
		dev_info(orion->dev, "accessory attached (consumer), waiting for its digital ID\n");
		if (orion->revision == 0xa0 && apple_sc_stage >= APPLE_SC_STAGE_POWER)
			regmap_update_bits(orion->regmap, ORION_REG06, 0x30, 0x20);
		queue_delayed_work(system_freezable_wq, &orion->id_timeout,
				   msecs_to_jiffies(id_timeout_ms));
		break;
	}
}

static int orion_read_id(struct apple_orion *orion)
{
	u8 r[8], s0;
	int ret;

	/* readIDResponse f71060 */
	ret = regmap_bulk_read(orion->regmap, ORION_IDRESP, r, sizeof(r));
	if (!ret)
		ret = orion_read(orion, ORION_STATUS0, &s0);
	if (ret)
		return ret;

	if (r[0] != ORION_IDRESP_TYPE) {
		dev_warn(orion->dev, "invalid ID response: 0x%02x, expected 0x75\n", r[0]);
		return -EIO;
	}
	if (apple_sc_crc8(r, 7) != r[7]) {
		dev_warn(orion->dev, "invalid ID CRC: 0x%02x, expected 0x%02x\n",
			 r[7], apple_sc_crc8(r, 7));
		return -EBADMSG;
	}
	if (!(s0 & ORION_STATUS0_IDVALID)) {
		dev_warn(orion->dev, "ID response without valid flag (0x0c = 0x%02x)\n", s0);
		return -ENODEV;
	}

	memcpy(orion->id, &r[1], sizeof(orion->id));
	/* handleDigitalID f70ae4: then IDBus +0x590; not into a running transfer */
	scoped_guard(mutex, &orion->bus_lock)
		orion_idbus_stop(orion);

	/* Field names from IOAccessoryManagerAID::handleDigitalID (0xfffffff00981f5f8) */
	dev_info(orion->dev,
		 "digital ID %6phN: UART %lu USB %lu PWR %lu HV %lu HS %lu HSAID %lu\n",
		 orion->id, orion->id[0] & GENMASK(1, 0),
		 (orion->id[0] & GENMASK(4, 3)) >> 3,
		 (orion->id[1] & GENMASK(7, 4)) >> 4,
		 (orion->id[1] & GENMASK(3, 2)) >> 2,
		 (orion->id[3] & GENMASK(6, 4)) >> 4,
		 orion->id[4] & BIT(0));
	return 0;
}

/* IOAccessoryManagerHSAID link state command (0xfffffff0097f2350 / 0xfffffff0097f1ea0) */
static int orion_link_state(struct apple_orion *orion, unsigned int *preamble,
			    unsigned int *max_tx)
{
	u8 tx[7] = { 0xf0, 0x01, 0x00, 0x03, 0xf9, 0x00, 0 };
	u8 rx[6];
	int ret;

	tx[6] = clamp(link_limit, 0, 2);
	dev_info(orion->dev, "sending link state command, current limit code %u\n", tx[6]);
	ret = apple_orion_idbus_xfer(orion, tx, sizeof(tx), rx, sizeof(rx), 100);
	if (ret) {
		dev_warn(orion->dev, "link state command failed: %d\n", ret);
		return ret;
	}

	dev_info(orion->dev, "link state response %6phN\n", rx);
	if (rx[0] != 0xf1)
		return -EPROTO;

	*max_tx = (rx[2] << 8) | rx[3];
	*preamble = rx[4];
	return 0;
}

static void orion_try_link(struct apple_orion *orion)
{
	unsigned int preamble, max_tx;

	if (apple_sc_stage < APPLE_SC_STAGE_LINK || orion->role != ORION_ROLE_CONSUMER ||
	    !orion->have_id || orion->link_up)
		return;
	if (!hsaid || !(orion->id[4] & BIT(0))) {
		/* AID: the accessory stays on the ID bus */
		if (orion->aid_on || !orion->powered)
			return;
		if (time_before(jiffies, orion->powered_at + msecs_to_jiffies(settle_ms))) {
			queue_delayed_work(system_freezable_wq, &orion->retry,
					   orion->powered_at + msecs_to_jiffies(settle_ms) - jiffies);
			return;
		}
		orion->aid_on = true;
		apple_aid_start(orion->aid);
		return;
	}
	if (!orion->link_ops) {
		if (!orion->link_noted)
			dev_warn(orion->dev, "no HSAID link driver bound\n");
		orion->link_noted = true;
		return;
	}
	if (orion->link_tries >= link_retries) {
		if (!orion->link_noted)
			dev_err(orion->dev, "giving up on the HSAID link after %u attempts\n",
				orion->link_tries);
		orion->link_noted = true;
		return;
	}
	if (!orion->powered)
		return;
	/* let the accessory come up on its new supply first (iPadOS: >= 5 ms timer) */
	if (time_before(jiffies, orion->powered_at + msecs_to_jiffies(settle_ms))) {
		queue_delayed_work(system_freezable_wq, &orion->retry,
				   orion->powered_at + msecs_to_jiffies(settle_ms) - jiffies);
		return;
	}
	orion->link_noted = false;
	orion->link_tries++;

	if (orion_link_state(orion, &preamble, &max_tx) || orion_set_hs(orion, true)) {
		if (orion->link_tries < link_retries)
			queue_delayed_work(system_freezable_wq, &orion->retry, HZ);
		return;
	}

	dev_info(orion->dev, "HSAID link: preamble %u, max. command length %u\n",
		 preamble, max_tx);
	orion->link_up = true;
	orion->link_ops->link_up(orion->link_ctx, preamble, max_tx);
}

static void orion_work(struct work_struct *work)
{
	struct apple_orion *orion = container_of(work, struct apple_orion, work);

	mutex_lock(&orion->lock);

	if (test_and_clear_bit(ORION_W_CONNECT, &orion->work_flags))
		orion_handle_connect(orion);

	if (test_and_clear_bit(ORION_W_IDBUS_WAKE, &orion->work_flags) && orion->hs) {
		/* f70ce4/f70a80: leave HS mode and drop the input power */
		dev_info(orion->dev, "IDBUS_WAKE in HS mode, back to the ID bus\n");
		orion_link_down(orion);
		orion_set_hs(orion, false);
		/*
		 * Nothing in this driver sets bit 0 again (connectInputPower is
		 * not used for a keyboard); open whether that matters.
		 */
		orion->shadow_power &= ~ORION_POWER_INPUT;
		orion_write(orion, ORION_POWER, orion->shadow_power);
		orion->have_id = false;
	}

	if (test_and_clear_bit(ORION_W_DIGITAL_ID, &orion->work_flags)) {
		if (orion->hs)
			dev_warn(orion->dev, "DIGITAL_ID in HS mode\n");
		if (!orion_read_id(orion)) {
			orion->have_id = true;
			cancel_delayed_work(&orion->id_timeout);
			if (orion->role == ORION_ROLE_CONSUMER &&
			    apple_sc_stage >= APPLE_SC_STAGE_POWER && !orion->powered)
				orion_set_provider(orion, true);
			else if (orion->powered && orion->id[1] > 0xef)
				regmap_update_bits(orion->regmap, ORION_PWROUT,
						   ORION_PWROUT_LEVEL, 3);
			/*
			 * iPadOS sets DNC at the first digital ID (f7a9e4). Without
			 * it the ID comes again every second, into the bulk data.
			 */
			if (apple_sc_stage >= APPLE_SC_STAGE_POWER && !orion->dnc) {
				regmap_update_bits(orion->regmap, ORION_CONFIG, ORION_CONFIG_DNC,
						   ORION_CONFIG_DNC);
				orion->dnc = true;
			}
			/*
			 * The accessory raises a wake-up and a new ID while the
			 * session runs (seen during the authentication). That is no
			 * restart: a real one shows as error BA 00 in the bulk data.
			 */
		}
	}

	if (test_and_clear_bit(ORION_W_ID_TIMEOUT, &orion->work_flags) &&
	    orion->role == ORION_ROLE_CONSUMER && !orion->have_id) {
		dev_warn(orion->dev, "no digital ID %u ms after the connect\n", id_timeout_ms);
		/* Not known whether the accessory needs power to send its ID */
		if (apple_sc_stage >= APPLE_SC_STAGE_POWER && !orion->powered)
			orion_set_provider(orion, true);
	}

	if (test_and_clear_bit(ORION_W_LINK_FAILED, &orion->work_flags) && orion->link_up) {
		dev_warn(orion->dev, "HSAID link failed, back to the ID bus\n");
		orion_link_down(orion);
		orion_set_hs(orion, false);
	}

	orion_try_link(orion);

	mutex_unlock(&orion->lock);
}

static void orion_id_timeout(struct work_struct *work)
{
	struct apple_orion *orion = container_of(to_delayed_work(work),
						 struct apple_orion, id_timeout);

	orion_kick(orion, ORION_W_ID_TIMEOUT);
}

static void orion_retry(struct work_struct *work)
{
	struct apple_orion *orion = container_of(to_delayed_work(work),
						 struct apple_orion, retry);

	queue_work(system_freezable_wq, &orion->work);	/* orion_try_link() runs every time */
}

/* interruptAction f74a60 */
static irqreturn_t orion_irq(int irq, void *data)
{
	struct apple_orion *orion = data;
	u8 evt, fb, fa, s1;

	if (orion_read(orion, ORION_EVENT, &evt)) {
		if (++orion->io_errors >= 100) {
			/* disable/enable_irq() stay balanced: it stays off until unbind */
			dev_err(orion->dev, "too many I2C errors, IRQ disabled\n");
			disable_irq_nosync(irq);
			orion->io_errors = 0;
		}
		return IRQ_HANDLED;
	}
	orion->io_errors = 0;

	if (!orion_read(orion, ORION_FAULTB, &fb) && fb) {
		orion_write(orion, ORION_FAULTB, 0);
		if (fb & ORION_FAULTB_EVBUS && !orion_read(orion, ORION_STATUS1, &s1))
			dev_info(orion->dev, "faultb 0x%02x, external VBUS %u\n",
				 fb, !!(s1 & BIT(1)));
		else
			dev_info(orion->dev, "faultb 0x%02x\n", fb);
	}

	if (!evt && !orion_read(orion, ORION_FAULTA, &fa) && fa) {
		dev_warn(orion->dev, "unexpected faulta 0x%02x\n", fa);
		orion_write(orion, ORION_FAULTA, 0);
	}

	if (evt & ORION_EV_W0C)
		orion_write(orion, ORION_EVENT, ~(evt & ORION_EV_W0C) & 0xff);

	dev_dbg(orion->dev, "event 0x%02x\n", evt);
	orion->evlog[orion->evn++ % sizeof(orion->evlog)] = evt;
	if (evt & ORION_EV_IDBUS_WAKE) {
		/* outside HS mode: the accessory wants attention, an open transfer ends */
		orion->wakes++;
		if (!orion->hs)
			apple_aid_wake(orion->aid);
	}

	if (evt & ORION_EV_ACC_PWR)
		dev_dbg(orion->dev, "accessory power event\n");
	if (evt & ORION_EV_IO_FAULT)
		dev_warn_ratelimited(orion->dev, "IO fault\n");
	if (evt & ORION_EV_IDBUS_WAKE)
		set_bit(ORION_W_IDBUS_WAKE, &orion->work_flags);
	if (evt & ORION_EV_CONNECT)
		set_bit(ORION_W_CONNECT, &orion->work_flags);
	if (evt & ORION_EV_DIGITAL_ID)
		set_bit(ORION_W_DIGITAL_ID, &orion->work_flags);
	/* RX done alone (f74a60: (evt & 0x38) == 0x10) */
	if ((evt & (ORION_EV_DIGITAL_ID | ORION_EV_RX_DONE | ORION_EV_CRC_ERR)) ==
	    ORION_EV_RX_DONE && orion_rx_done(orion))
		set_bit(ORION_W_DIGITAL_ID, &orion->work_flags);
	/* after RX done: an answer that came with the wake-up is not thrown away */
	if (evt & ORION_EV_IDBUS_WAKE)
		orion_xfer_error(orion, -ECANCELED);
	if (evt & ORION_EV_CRC_ERR) {
		dev_warn_ratelimited(orion->dev, "ID bus CRC error\n");
		orion_xfer_error(orion, -EBADMSG);
	}
	if (evt & ORION_EV_ID_TIMEOUT) {
		dev_info_ratelimited(orion->dev, "timeout waiting for digital ID\n");
		orion_xfer_error(orion, -ETIMEDOUT);
	}

	if (orion->work_flags)
		queue_work(system_freezable_wq, &orion->work);

	return IRQ_HANDLED;
}

/* ---------------------------------------------------------------------- */
/* Interface for the HSAID link driver                                     */

struct apple_orion *apple_orion_get(struct device_node *np)
{
	struct i2c_client *client = of_find_i2c_device_by_node(np);
	struct apple_orion *orion;

	if (!client)
		return ERR_PTR(-EPROBE_DEFER);

	orion = i2c_get_clientdata(client);
	if (!orion) {
		put_device(&client->dev);
		return ERR_PTR(-EPROBE_DEFER);
	}
	return orion;
}

struct device *apple_orion_device(struct apple_orion *orion)
{
	return &orion->client->dev;
}

void apple_orion_put(struct apple_orion *orion)
{
	put_device(&orion->client->dev);
}

int apple_orion_attach_link(struct apple_orion *orion,
			    const struct apple_hsaid_link_ops *ops, void *ctx)
{
	guard(mutex)(&orion->lock);

	if (orion->link_ops)
		return -EBUSY;
	orion->link_ops = ops;
	orion->link_ctx = ctx;
	orion->link_tries = 0;
	queue_work(system_freezable_wq, &orion->work);	/* an accessory may already wait */
	return 0;
}

void apple_orion_detach_link(struct apple_orion *orion)
{
	mutex_lock(&orion->lock);
	if (orion->link_up) {
		orion_link_down(orion);
		orion_set_hs(orion, false);
	}
	orion->link_ops = NULL;
	orion->link_ctx = NULL;
	mutex_unlock(&orion->lock);
}

void apple_orion_link_failed(struct apple_orion *orion)
{
	orion_kick(orion, ORION_W_LINK_FAILED);
}

/* ---------------------------------------------------------------------- */

static int orion_regs_show(struct seq_file *s, void *unused)
{
	static const u8 regs[] = {
		0x00, 0x01, 0x02, 0x03, 0x05, 0x06, 0x0c, 0x0d, 0x0e, 0x10, 0x11,
		0x16, 0x17, 0x18, 0x60, 0x61, 0x71, 0x72, 0x73, 0x74, 0x75, 0x76,
		0x77, 0x78, 0x79, 0x7a, 0x7b, 0xd1,
	};
	struct apple_orion *orion = s->private;
	unsigned int i, v;

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		/*
		 * Event and fault registers may clear on read: leave them to the
		 * IRQ, and keep stage 0 free of side effects.
		 */
		if (regs[i] == ORION_EVENT || regs[i] == ORION_FAULTA || regs[i] == ORION_FAULTB) {
			seq_printf(s, "%02x: --\n", regs[i]);
			continue;
		}
		if (regmap_read(orion->regmap, regs[i], &v))
			seq_printf(s, "%02x: error\n", regs[i]);
		else
			seq_printf(s, "%02x: %02x\n", regs[i], v);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(orion_regs);

static int orion_state_show(struct seq_file *s, void *unused)
{
	struct apple_orion *orion = s->private;

	guard(mutex)(&orion->lock);
	seq_printf(s, "stage %d\nrevision 0x%02x\nrole %d\npowered %d\nhs %d\nid %d %6phN\nlink %d (tries %u)\n",
		   apple_sc_stage, orion->revision, orion->role, orion->powered,
		   orion->hs, orion->have_id, orion->id, orion->link_up, orion->link_tries);
	seq_printf(s, "wakes %u\nevents %u, last %*ph\n", orion->wakes, orion->evn,
		   (int)sizeof(orion->evlog), orion->evlog);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(orion_state);

/*
 * debugfs xfer, for protocol tests from user space:
 *   write "76 : 11 100"  = TX bytes in hex, ':', RX length, timeout in ms
 *   write "brk" / "rst"  = ID bus break / bus reset (Reg 0x05)
 *   read                 = "<status> <RX bytes incl. CRC>" of the last transfer
 */
static ssize_t orion_xfer_write(struct file *file, const char __user *ubuf, size_t n,
				loff_t *ppos)
{
	struct apple_orion *orion = file->private_data;
	u8 tx[ORION_XFER_MAX_TX], rx[ORION_XFER_MAX_RX + 1] = {};
	unsigned int txlen = 0, rxlen = 0, tmo = 100;
	char buf[256], *p, *tok;
	int ret;

	if (n >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, n))
		return -EFAULT;
	buf[n] = 0;
	p = strim(buf);

	if (!strcmp(p, "brk") || !strcmp(p, "rst")) {
		ret = orion_write(orion, ORION_IDBUS_CTRL, p[0] == 'b' ? 0x04 : 0x08);
		return ret ? ret : n;
	}

	while ((tok = strsep(&p, " "))) {
		if (!*tok)
			continue;
		if (*tok == ':')
			break;
		if (txlen >= sizeof(tx) || kstrtou8(tok, 16, &tx[txlen]))
			return -EINVAL;
		txlen++;
	}
	if (!p || sscanf(p, "%u %u", &rxlen, &tmo) < 1 || tmo > 120000)
		return -EINVAL;

	mutex_lock(&orion->dbg_lock);
	ret = apple_orion_idbus_xfer(orion, tx, txlen, rx, rxlen, tmo);
	if (ret == -EINVAL) {
		mutex_unlock(&orion->dbg_lock);
		return ret;
	}
	/* in every case show what the FIFO holds, CRC byte included */
	regmap_bulk_read(orion->regmap, ORION_FIFO, rx, rxlen + 1);
	orion->dbg_len = scnprintf(orion->dbg_res, sizeof(orion->dbg_res), "%d %*ph\n",
				   ret, (int)rxlen + 1, rx);
	mutex_unlock(&orion->dbg_lock);
	return n;
}

static ssize_t orion_xfer_read(struct file *file, char __user *ubuf, size_t n, loff_t *ppos)
{
	struct apple_orion *orion = file->private_data;

	guard(mutex)(&orion->dbg_lock);
	return simple_read_from_buffer(ubuf, n, ppos, orion->dbg_res, orion->dbg_len);
}

static const struct file_operations orion_xfer_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = orion_xfer_read,
	.write = orion_xfer_write,
	.llseek = default_llseek,
};

static int orion_check_chip(struct apple_orion *orion)
{
	unsigned int tries;
	u8 v = 0;
	int ret;

	/* initIC f74510 / _initIC f7486c: Reg 0x73 must read 0x74 */
	for (tries = 0; tries < 10; tries++) {
		msleep(tries ? 100 : 10);
		ret = orion_read(orion, ORION_CHIPID, &v);
		if (!ret && v == ORION_CHIPID_VAL)
			return 0;
	}
	dev_err(orion->dev, "no Orion: 0x73 = 0x%02x (%d)\n", v, ret);
	return -ENODEV;
}

/*
 * Stop all work for good (until orion_unquiesce): the delayed works first,
 * so that a running orion_work() can no longer arm them, then the work.
 */
static void orion_quiesce(struct apple_orion *orion)
{
	disable_delayed_work_sync(&orion->id_timeout);
	disable_delayed_work_sync(&orion->retry);
	disable_work_sync(&orion->work);
	/* nothing from before the suspend is handled after the resume */
	orion->work_flags = 0;
	mutex_lock(&orion->lock);
	orion_disconnect(orion);
	orion->role = ORION_ROLE_NONE;
	mutex_unlock(&orion->lock);
}

static void orion_unquiesce(struct apple_orion *orion)
{
	enable_delayed_work(&orion->id_timeout);
	enable_delayed_work(&orion->retry);
	enable_work(&orion->work);
}

/* Runs before devm frees the IRQ */
static void orion_stop(void *data)
{
	struct apple_orion *orion = data;

	if (orion->irq_on)
		disable_irq(orion->irq);
	orion->irq_on = false;
	orion_quiesce(orion);
	orion->work_flags = 0;
	apple_aid_destroy(orion->aid);
	orion->aid = NULL;
}

static void orion_remove_debugfs(void *data)
{
	struct apple_orion *orion = data;

	debugfs_remove_recursive(orion->debugfs);
}

static int orion_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct apple_orion *orion;
	int ret;

	orion = devm_kzalloc(dev, sizeof(*orion), GFP_KERNEL);
	if (!orion)
		return -ENOMEM;

	orion->dev = dev;
	orion->client = client;
	orion->shadow_power = 0x03;
	orion->irq = client->irq;
	mutex_init(&orion->lock);
	mutex_init(&orion->xfer_lock);
	mutex_init(&orion->dbg_lock);
	mutex_init(&orion->bus_lock);
	init_completion(&orion->xfer_done);
	INIT_WORK(&orion->work, orion_work);
	INIT_DELAYED_WORK(&orion->id_timeout, orion_id_timeout);
	INIT_DELAYED_WORK(&orion->retry, orion_retry);

	orion->regmap = devm_regmap_init_i2c(client, &orion_regmap_config);
	if (IS_ERR(orion->regmap))
		return PTR_ERR(orion->regmap);

	/* function-boost: AP GPIO 94, output, active high, starts low */
	orion->boost = devm_gpiod_get_optional(dev, "boost", GPIOD_ASIS);
	if (IS_ERR(orion->boost))
		return dev_err_probe(dev, PTR_ERR(orion->boost), "boost GPIO\n");

	ret = orion_check_chip(orion);
	if (ret)
		return ret;

	/* getChipRevision f7ae10: 0xa0 needs a tweak; J417's ADT says 0x11 */
	if (orion_read(orion, ORION_REVISION, &orion->revision))
		return -EIO;
	dev_info(dev, "Orion found, 0xd1 = 0x%02x, stage %d\n", orion->revision, apple_sc_stage);

	orion->debugfs = debugfs_create_dir(dev_name(dev), NULL);
	debugfs_create_file("regs", 0400, orion->debugfs, orion, &orion_regs_fops);
	debugfs_create_file("state", 0400, orion->debugfs, orion, &orion_state_fops);
	debugfs_create_file("xfer", 0600, orion->debugfs, orion, &orion_xfer_fops);
	ret = devm_add_action_or_reset(dev, orion_remove_debugfs, orion);
	if (ret)
		return ret;

	/* Stage 0 is read only: no IRQ, no register writes */
	if (apple_sc_stage < APPLE_SC_STAGE_DETECT)
		return 0;

	if (orion->revision == 0xa0)
		orion_write(orion, ORION_TWEAK, 0x38);
	if (orion->boost)
		gpiod_direction_output(orion->boost, 0);
	ret = regmap_update_bits(orion->regmap, ORION_CONFIG, ORION_CONFIG_SUSPEND, 0);
	if (ret)
		return ret;

	if (orion->irq <= 0)
		return dev_err_probe(dev, -EINVAL, "no IRQ\n");
	orion->aid = apple_aid_create(orion, dev, orion->debugfs);
	if (IS_ERR(orion->aid)) {
		ret = PTR_ERR(orion->aid);
		orion->aid = NULL;
		return ret;
	}
	ret = devm_request_threaded_irq(dev, orion->irq, NULL, orion_irq, IRQF_ONESHOT,
					dev_name(dev), orion);
	if (ret) {
		apple_aid_destroy(orion->aid);
		orion->aid = NULL;
		return dev_err_probe(dev, ret, "IRQ\n");
	}
	orion->irq_on = true;
	ret = devm_add_action_or_reset(dev, orion_stop, orion);
	if (ret)
		return ret;

	/* last: from here on the HSAID driver can find us (apple_orion_get) */
	i2c_set_clientdata(client, orion);

	/* An accessory attached before boot raises no event */
	orion_kick(orion, ORION_W_CONNECT);
	return 0;
}

static int orion_suspend(struct device *dev)
{
	struct apple_orion *orion = dev_get_drvdata(dev);

	if (!orion || !orion->irq_on)
		return 0;

	/* Simplest safe state: link down, HS off, accessory power off */
	disable_irq(orion->irq);
	orion_quiesce(orion);
	return 0;
}

static int orion_resume(struct device *dev)
{
	struct apple_orion *orion = dev_get_drvdata(dev);

	if (!orion || !orion->irq_on)
		return 0;

	orion_unquiesce(orion);
	enable_irq(orion->irq);
	orion_kick(orion, ORION_W_CONNECT);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(orion_pm_ops, orion_suspend, orion_resume);

static const struct of_device_id orion_of_match[] = {
	{ .compatible = "apple,orion-bellatrix" },
	{ }
};
MODULE_DEVICE_TABLE(of, orion_of_match);

struct i2c_driver apple_orion_driver = {
	.driver = {
		.name = "apple-orion",
		.of_match_table = orion_of_match,
		.pm = pm_sleep_ptr(&orion_pm_ops),
	},
	.probe = orion_probe,
};
