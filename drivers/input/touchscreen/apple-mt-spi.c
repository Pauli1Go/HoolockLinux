// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple multitouch over SPI, as found on T8020
 *
 * Copyright (c) 2026 kiki <kieran@lavato.net>
 *
 * The touchscreen on A12 iPhones. This powers the controller the way iOS
 * does, boots it over HBPP by replaying the firmware's own boot script, and
 * then reads touch reports over HIDSPI into a multitouch input device.
 *
 * The firmware is Apple's, so it is not here. tools/mtfw.py turns the one in
 * the IPSW into the op list this reads.
 *
 * Still missing: the force sensor on the second interface.
 *
 * Where every number here comes from is in docs/touch.md in the project.
 */

#include <linux/crc16.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/macsmc.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

/* Acorn display PMU registers, from AppleAcornDisplayPMU. */
#define ACORN_STATUS		0x04
#define ACORN_STATUS_CLEAR	0x80
#define ACORN_LDO		0x05
#define ACORN_LDO_PULLDOWN	0x40	/* touch rail pulldown, set while off */
#define ACORN_LDO_ANA		0x06	/* touch analog rails */
#define ACORN_SEQ_TRG		0x22

/*
 * What the ADT's display-pmu node asks for, and AppleAcornDisplayPMU writes
 * at start: seq_trg = 4 and enable = 9. Touch does not answer without the
 * enable bits.
 */
#define ACORN_SEQ_TRG_ADT	0x04
#define ACORN_LDO_ADT		0x09

/* PMGR touch clock control, PMGR reg 0 + 0x78000, from AppleT8020PMGR. */
#define TOUCH_CLK		0x23b078000ULL
#define TOUCH_CLK_OFF		BIT(31)
#define TOUCH_CLK_ENABLE	BIT(19)
#define TOUCH_CLK_BUSY		BIT(18)
/* What ApplePMGR::enableTouchClock keeps of the old value. */
#define TOUCH_CLK_KEEP		0x7ffffc00
/* 24 MHz in, 24 MHz wanted. */
#define TOUCH_CLK_DIV		1

#define HBPP_LEN		8

/* Acknowledges, AHTProtocol for hbpp-version 0x105, +0x58 and +0x60. */
#define HBPP_ACK_WRITE		0x4bc1
#define HBPP_ACK_RMW		0x4ad1

/* tools/mtfw.py */
#define MTFW_MAGIC		0x5746544d	/* "MTFW" */
#define MTFW_OP_WRITE		1
#define MTFW_OP_RMW		2
#define MTFW_OP_POLL		3
#define MTFW_RMW_SKIP_CHECK	BIT(0)

struct mtfw_op {
	__le16 type;
	__le16 flags;
	__le32 len;
	__le32 addr;
	__le32 arg[];
};

/*
 * HIDSPI, the transport the firmware speaks once it runs, from
 * AppleHIDTransportSPI. Every transaction is the packet stage: 4 bytes of
 * padding and a 512 byte packet each way, full duplex. If the device sent a
 * real packet, or a broken one, a status stage follows: padding and a 32 bit
 * word each way, ACK or NAK from the host and the device's answer to the
 * packet the host sent. The packet is applespi's: flags, device, offset,
 * remaining, length, data, and a CRC-16/ARC of everything before it.
 */
#define HIDSPI_PAD		4
#define HIDSPI_PKT		512
#define HIDSPI_XFER		(HIDSPI_PAD + HIDSPI_PKT)
#define HIDSPI_DATA		(HIDSPI_PKT - 10)
#define HIDSPI_READ		0x20
#define HIDSPI_WRITE		0x40
#define HIDSPI_NONE		0x80
#define HIDSPI_ACK		0xd56827ac
#define HIDSPI_NAK		0x0e4fb139

/*
 * The multitouch interface, grape, sends report 0x44 as a message of type
 * 0x10. Its payload is the Touch Bar's Z2 report: the finger count at 16 and
 * 30 byte finger records from 24, the same as apple_z2 reads, with positions
 * in hundredths of a millimetre.
 */
#define GRAPE_IFACE		0
#define GRAPE_REPORT_TOUCH	0x44
#define MT_NUM_FINGERS		16
#define MT_FINGERS		24
#define MT_TOUCH_STARTED	3
#define MT_TOUCH_MOVED		4
#define MT_MAX_FINGERS		10

struct apple_mt_finger {
	u8 finger;
	u8 state;
	__le16 unknown2;
	__le16 abs_x;
	__le16 abs_y;
	__le16 rel_x;
	__le16 rel_y;
	__le16 tool_major;
	__le16 tool_minor;
	__le16 orientation;
	__le16 touch_major;
	__le16 touch_minor;
	__le16 unused[2];
	__le16 pressure;
	__le16 multi;
} __packed;

struct apple_mt {
	struct device *dev;
	struct spi_device *spi;
	struct i2c_adapter *pmu;
	u16 pmu_addr;
	/*
	 * A12Z iPad Pro (J417): the touch rails are SMC keys instead of an
	 * Acorn display PMU on i2c. The ADT has function-power_ldo =
	 * pKW4('rLDd') and function-power_ana = pKW4('rLDi') on smc-pmu.
	 */
	struct apple_smc *smc;
	smc_key key_ldo, key_ana;
	const char *fw_name;
	struct work_struct resume_work;
	bool running;		/* powered, booted, interrupt on */
	struct gpio_desc *reset;
	void __iomem *clk;
	u8 *tx;
	u8 *rx;
	u8 *pkt;
	u8 *htx;
	u8 *hrx;
	struct input_dev *input;
	struct touchscreen_properties props;
	/* Z2 runtime (J417: "Protocol: Z2" in the firmware's Config) */
	bool z2;
	bool z2_ready;
	int z2_parity;
	unsigned int z2_bad;
	unsigned int z2_fail;	/* interrupts in a row without a good frame */
	s16 sensor_min_x, sensor_max_x, sensor_min_y, sensor_max_y;
	bool surface_valid;
	u8 *ztx;
	u8 *zrx;
};

static int acorn_read(struct apple_mt *mt, u8 reg)
{
	union i2c_smbus_data data;
	int ret;

	ret = i2c_smbus_xfer(mt->pmu, mt->pmu_addr, 0, I2C_SMBUS_READ, reg,
			     I2C_SMBUS_BYTE_DATA, &data);

	return ret < 0 ? ret : data.byte;
}

static int acorn_write(struct apple_mt *mt, u8 reg, u8 val)
{
	union i2c_smbus_data data = { .byte = val };

	return i2c_smbus_xfer(mt->pmu, mt->pmu_addr, 0, I2C_SMBUS_WRITE, reg,
			      I2C_SMBUS_BYTE_DATA, &data);
}

/* Write 0 or 1 to an SMC rail key, in the size the SMC reports for it. */
static int smc_rail(struct apple_mt *mt, smc_key key, bool on)
{
	struct apple_smc_key_info info;
	u8 buf[8] = { on };
	int ret;

	ret = apple_smc_get_key_info(mt->smc, key, &info);
	if (ret)
		return ret;
	if (!info.size || info.size > sizeof(buf))
		return -EINVAL;

	return apple_smc_write(mt->smc, key, buf, info.size);
}

static void smc_rail_show(struct apple_mt *mt, smc_key key)
{
	struct apple_smc_key_info info;
	u8 buf[8] = {};
	int ret;

	ret = apple_smc_get_key_info(mt->smc, key, &info);
	if (!ret && info.size && info.size <= sizeof(buf))
		ret = apple_smc_read(mt->smc, key, buf, info.size);
	if (ret)
		dev_dbg(mt->dev, "SMC key %p4ch: %d\n", &key, ret);
	else
		dev_dbg(mt->dev, "SMC key %p4ch: type %p4ch size %u flags %#x value %*ph\n",
			 &key, &info.type_code, info.size, info.flags, info.size, buf);
}

/* AppleAcornDisplayPMU's start, for the registers this ADT sets. */
static int acorn_start(struct apple_mt *mt)
{
	int ret;

	if (mt->smc)
		return 0;

	ret = acorn_write(mt, ACORN_STATUS, ACORN_STATUS_CLEAR);
	if (ret)
		return ret;
	udelay(2);

	ret = acorn_write(mt, ACORN_SEQ_TRG, ACORN_SEQ_TRG_ADT);
	if (ret)
		return ret;

	return acorn_write(mt, ACORN_LDO, ACORN_LDO_ADT);
}

/* ApplePMGR::enableTouchClock(true, 8, 1) */
static int touch_clk_on(struct apple_mt *mt)
{
	u32 v = readl(mt->clk);

	writel(v & ~TOUCH_CLK_OFF, mt->clk);
	udelay(8);
	writel((v & TOUCH_CLK_KEEP) | TOUCH_CLK_DIV | TOUCH_CLK_ENABLE, mt->clk);

	return readl_poll_timeout(mt->clk, v, !(v & TOUCH_CLK_BUSY), 1, 10000);
}

/* ApplePMGR::enableTouchClock(false, 100, 0) */
static int touch_clk_off(struct apple_mt *mt)
{
	u32 v = readl(mt->clk) & ~TOUCH_CLK_ENABLE;
	int ret;

	writel(v, mt->clk);
	ret = readl_poll_timeout(mt->clk, v, !(v & TOUCH_CLK_BUSY), 1, 10000);
	writel(readl(mt->clk) | TOUCH_CLK_OFF, mt->clk);
	udelay(100);

	return ret;
}

/*
 * The ADT's power-sequence, where each entry is a function and four bytes:
 * assert ms, deassert ms, the value on power on, the value on power off.
 * power_pulldown is 0,0,0,1, power_ana 0,0,1,0 and clock_enable 10,0,3,0.
 * AppleHIDTransportSPI adds enable_cs, which here is the chip select pin
 * already sitting high.
 */
static int apple_mt_power_on(struct apple_mt *mt)
{
	int ldo, ret;

	if (mt->smc) {
		ret = smc_rail(mt, mt->key_ldo, true);
		if (ret)
			dev_warn(mt->dev, "SMC %p4ch on: %d\n", &mt->key_ldo, ret);
		ret = smc_rail(mt, mt->key_ana, true);
		if (ret)
			dev_warn(mt->dev, "SMC %p4ch on: %d\n", &mt->key_ana, ret);
		smc_rail_show(mt, mt->key_ldo);
		smc_rail_show(mt, mt->key_ana);
		msleep(10);
		return touch_clk_on(mt);
	}

	ldo = acorn_read(mt, ACORN_LDO);
	if (ldo < 0)
		return ldo;

	ldo &= ~ACORN_LDO_PULLDOWN;
	ret = acorn_write(mt, ACORN_LDO, ldo);
	if (ret)
		return ret;

	ret = acorn_write(mt, ACORN_LDO, ldo | ACORN_LDO_ANA);
	if (ret)
		return ret;

	msleep(10);

	return touch_clk_on(mt);
}

static void apple_mt_power_off(struct apple_mt *mt)
{
	int ldo;

	gpiod_set_value_cansleep(mt->reset, 1);
	touch_clk_off(mt);

	if (mt->smc) {
		smc_rail(mt, mt->key_ana, false);
		smc_rail(mt, mt->key_ldo, false);
		return;
	}

	ldo = acorn_read(mt, ACORN_LDO);
	if (ldo < 0)
		return;
	acorn_write(mt, ACORN_LDO, ldo & ~ACORN_LDO_ANA);
	acorn_write(mt, ACORN_LDO, (ldo & ~ACORN_LDO_ANA) | ACORN_LDO_PULLDOWN);
}

/*
 * 32 bit fields go on the wire as two 16 bit halves, each high byte first,
 * low half first: 0x400b0fd4 is sent 0f d4 40 0b. Checksums are the byte sum
 * of the fields, sent high byte first.
 */
static void hbpp_put32(u8 *p, u32 v)
{
	p[0] = v >> 8;
	p[1] = v;
	p[2] = v >> 24;
	p[3] = v >> 16;
}

static u32 hbpp_get32(const u8 *p)
{
	return p[0] << 8 | p[1] | p[2] << 24 | p[3] << 16;
}

static u16 hbpp_sum(const u8 *p, int len)
{
	u16 sum = 0;

	while (len--)
		sum += *p++;

	return sum;
}

/*
 * AppleHIDTransportBootloaderHBPP's readWord: the command, then, in a
 * transfer of its own, the acknowledge and filler while the reply comes back.
 * With chip select held between the two the reply arrives two bytes late.
 */
static int hbpp_read_word(struct apple_mt *mt, u32 addr, u32 *val)
{
	struct spi_transfer xfer[2] = {
		{
			.tx_buf = mt->tx,
			.len = HBPP_LEN,
			/* "Inter Transaction Us" in the firmware's HIDSPI config */
			.delay = { .value = 250, .unit = SPI_DELAY_UNIT_USECS },
			.cs_change = 1,
		}, {
			.tx_buf = mt->tx + HBPP_LEN,
			.rx_buf = mt->rx,
			.len = HBPP_LEN,
		},
	};
	u16 sum;
	int ret;

	mt->tx[0] = 0x1c;
	mt->tx[1] = 0x73;
	hbpp_put32(mt->tx + 2, addr);
	sum = hbpp_sum(mt->tx + 2, 4);
	mt->tx[6] = sum >> 8;
	mt->tx[7] = sum;

	mt->tx[8] = 0x1a;
	mt->tx[9] = 0xa1;
	mt->tx[10] = mt->tx[12] = mt->tx[14] = 0x18;
	mt->tx[11] = mt->tx[13] = mt->tx[15] = 0xe1;

	ret = spi_sync_transfer(mt->spi, xfer, ARRAY_SIZE(xfer));
	if (ret)
		return ret;

	if (mt->rx[0] != 0x4c || mt->rx[1] != 0x39) {
		dev_err(mt->dev, "read %08x: %*ph\n", addr, HBPP_LEN, mt->rx);
		return -EIO;
	}
	if ((mt->rx[6] << 8 | mt->rx[7]) != hbpp_sum(mt->rx + 2, 4))
		return -EBADMSG;

	*val = hbpp_get32(mt->rx + 2);

	return 0;
}

/* The 1a a1 acknowledge, in a transfer of its own. */
static int hbpp_ack(struct apple_mt *mt, u16 *ack)
{
	struct spi_transfer xfer = {
		.tx_buf = mt->tx,
		.rx_buf = mt->rx,
		.len = 2,
	};
	int ret;

	usleep_range(250, 300);
	mt->tx[0] = 0x1a;
	mt->tx[1] = 0xa1;
	ret = spi_sync_transfer(mt->spi, &xfer, 1);
	*ack = mt->rx[0] << 8 | mt->rx[1];

	return ret;
}

/*
 * A blob: 30 01, the length in words less one, the address, a sum of those,
 * then the payload in the same swapped halves and a 32 bit sum of its bytes.
 * The same layout apple_z2 uses, except for the length.
 */
static int hbpp_write(struct apple_mt *mt, u32 addr, const u8 *data, u32 len)
{
	u8 *p = mt->pkt;
	u32 sum = 0, i;
	u16 hsum, ack;
	int ret;

	if (!len || len % 4)
		return -EINVAL;

	p[0] = 0x30;
	p[1] = 0x01;
	p[2] = (len / 4 - 1) >> 8;
	p[3] = len / 4 - 1;
	hbpp_put32(p + 4, addr);
	hsum = hbpp_sum(p + 2, 6);
	p[8] = hsum >> 8;
	p[9] = hsum;

	for (i = 0; i < len; i += 4) {
		p[10 + i] = data[i + 1];
		p[11 + i] = data[i];
		p[12 + i] = data[i + 3];
		p[13 + i] = data[i + 2];
		sum += data[i] + data[i + 1] + data[i + 2] + data[i + 3];
	}
	hbpp_put32(p + 10 + len, sum);

	ret = spi_write(mt->spi, p, 14 + len);
	if (ret)
		return ret;

	ret = hbpp_ack(mt, &ack);
	if (ret)
		return ret;
	if (ack != HBPP_ACK_WRITE) {
		dev_err(mt->dev, "write %08x, %u bytes: ack %04x\n", addr, len, ack);
		return -EIO;
	}

	return 0;
}

/* 1e 33, the address, the mask, the value, and a sum of all three. */
static int hbpp_rmw(struct apple_mt *mt, u32 addr, u32 mask, u32 value,
		    bool check)
{
	u16 sum, ack;
	int ret;

	mt->tx[0] = 0x1e;
	mt->tx[1] = 0x33;
	hbpp_put32(mt->tx + 2, addr);
	hbpp_put32(mt->tx + 6, mask);
	hbpp_put32(mt->tx + 10, value);
	sum = hbpp_sum(mt->tx + 2, 12);
	mt->tx[14] = sum >> 8;
	mt->tx[15] = sum;

	ret = spi_write(mt->spi, mt->tx, 16);
	if (ret)
		return ret;

	/* The acknowledge is clocked out either way, only the check is skipped. */
	ret = hbpp_ack(mt, &ack);
	if (ret)
		return ret;
	if (check && ack != HBPP_ACK_RMW) {
		dev_err(mt->dev, "rmw %08x: ack %04x\n", addr, ack);
		return -EIO;
	}

	return 0;
}

static int hbpp_poll(struct apple_mt *mt, u32 addr, u32 mask, u32 value,
		     u32 timeout_ms, u32 read_on_error)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(timeout_ms);
	u32 v;
	int ret;

	for (;;) {
		ret = hbpp_read_word(mt, addr, &v);
		if (ret)
			return ret;
		if ((v & mask) == value)
			return 0;
		if (time_after(jiffies, deadline))
			break;
		usleep_range(1000, 2000);
	}

	dev_err(mt->dev, "poll %08x & %08x == %08x timed out, last %08x\n",
		addr, mask, value, v);
	if (read_on_error != ~0U && !hbpp_read_word(mt, read_on_error, &v))
		dev_err(mt->dev, "error word %08x = %08x\n", read_on_error, v);

	return -ETIMEDOUT;
}

/* Replay tools/mtfw.py's op list, the firmware's boot script. */
static int apple_mt_boot(struct apple_mt *mt, const struct firmware *fw)
{
	const u8 *pos = fw->data + 12, *end = fw->data + fw->size;
	const struct mtfw_op *op;
	u32 count, len, biggest = 0, i;
	int ret = 0;

	if (fw->size < 12 || get_unaligned_le32(fw->data) != MTFW_MAGIC ||
	    get_unaligned_le32(fw->data + 4) != 1)
		return -EINVAL;
	count = get_unaligned_le32(fw->data + 8);

	/* Check the whole list first, and size the packet buffer. */
	for (i = 0; i < count; i++) {
		if (end - pos < sizeof(*op))
			return -EINVAL;
		op = (const void *)pos;
		len = le32_to_cpu(op->len);
		if (len < 4 || len % 4 || end - pos - 8 < len)
			return -EINVAL;
		if (le16_to_cpu(op->type) == MTFW_OP_WRITE)
			biggest = max(biggest, len - 4);
		pos += 8 + len;
	}
	if (pos != end)
		return -EINVAL;

	mt->pkt = kmalloc(biggest + 14, GFP_KERNEL);
	if (!mt->pkt)
		return -ENOMEM;

	pos = fw->data + 12;
	for (i = 0; i < count && !ret; i++) {
		op = (const void *)pos;
		len = le32_to_cpu(op->len);

		switch (le16_to_cpu(op->type)) {
		case MTFW_OP_WRITE:
			ret = hbpp_write(mt, le32_to_cpu(op->addr),
					 (const u8 *)op->arg, len - 4);
			break;
		case MTFW_OP_RMW:
			ret = len < 12 ? -EINVAL :
			      hbpp_rmw(mt, le32_to_cpu(op->addr),
				       le32_to_cpu(op->arg[0]), le32_to_cpu(op->arg[1]),
				       !(le16_to_cpu(op->flags) & MTFW_RMW_SKIP_CHECK));
			break;
		case MTFW_OP_POLL:
			ret = len < 20 ? -EINVAL :
			      hbpp_poll(mt, le32_to_cpu(op->addr),
					le32_to_cpu(op->arg[0]), le32_to_cpu(op->arg[1]),
					le32_to_cpu(op->arg[2]), le32_to_cpu(op->arg[3]));
			break;
		default:
			ret = -EINVAL;
		}

		if (ret)
			dev_err(mt->dev, "boot script stopped at op %u of %u: %d\n",
				i + 1, count, ret);
		pos += 8 + len;
	}

	kfree(mt->pkt);
	mt->pkt = NULL;

	return ret;
}

static void apple_mt_unmap(void *addr)
{
	iounmap(addr);
}

/* An empty packet, for when the host has nothing to say. */
static void hidspi_tx_none(struct apple_mt *mt)
{
	u8 *pkt = mt->htx + HIDSPI_PAD;

	memset(mt->htx, 0, HIDSPI_XFER);
	pkt[0] = HIDSPI_NONE;
	put_unaligned_le16(crc16(0, pkt, HIDSPI_PKT - 2), pkt + HIDSPI_PKT - 2);
}

/*
 * One transaction. The host's packet goes out in mt->htx while the device's
 * comes back in mt->hrx.
 */
static int hidspi_xfer(struct apple_mt *mt)
{
	struct spi_transfer pkt_xfer = {
		.tx_buf = mt->htx,
		.rx_buf = mt->hrx,
		.len = HIDSPI_XFER,
	};
	struct spi_transfer status_xfer = {
		.tx_buf = mt->htx,
		.rx_buf = mt->hrx + HIDSPI_XFER,
		.len = HIDSPI_PAD + 4,
	};
	u8 *pkt = mt->hrx + HIDSPI_PAD;
	bool crc_ok, real;
	u16 len;
	int ret;

	ret = spi_sync_transfer(mt->spi, &pkt_xfer, 1);
	if (ret)
		return ret;

	len = get_unaligned_le16(pkt + 6);
	crc_ok = crc16(0, pkt, HIDSPI_PKT - 2) ==
		 get_unaligned_le16(pkt + HIDSPI_PKT - 2);
	real = crc_ok && len <= HIDSPI_DATA &&
	       (pkt[0] == 0x10 || pkt[0] == HIDSPI_READ || pkt[0] == HIDSPI_WRITE);

	/* AppleHIDTransportSPI skips the status stage for empty packets. */
	if (real || !crc_ok || (pkt[0] != HIDSPI_NONE && pkt[0] != 0x11 &&
				pkt[0] != 0x21)) {
		usleep_range(200, 250);
		memset(mt->htx, 0, HIDSPI_PAD);
		put_unaligned_le32(real ? HIDSPI_ACK : HIDSPI_NAK,
				   mt->htx + HIDSPI_PAD);
		ret = spi_sync_transfer(mt->spi, &status_xfer, 1);
		if (ret)
			return ret;
	}

	if (!crc_ok) {
		static int dumps = 4;

		dev_warn_ratelimited(mt->dev, "bad packet crc\n");
		/* dump the first few, for devices whose packet layout is unknown */
		if (dumps > 0) {
			dumps--;
			print_hex_dump_debug("mt-pkt: ", DUMP_PREFIX_OFFSET,
				       32, 1, mt->hrx, HIDSPI_XFER, false);
		}
	}
	usleep_range(250, 300);

	return real ? pkt[0] : 0;
}

static void apple_mt_touches(struct apple_mt *mt, const u8 *p, size_t len)
{
	const struct apple_mt_finger *f;
	int n, i, slot, x, y;

	if (len <= MT_NUM_FINGERS)
		return;
	n = min_t(int, p[MT_NUM_FINGERS], MT_MAX_FINGERS);
	if (len < MT_FINGERS + n * sizeof(*f))
		return;
	f = (const void *)(p + MT_FINGERS);

	for (i = 0; i < n; i++) {
		slot = input_mt_get_slot_by_key(mt->input, f[i].finger);
		if (slot < 0)
			continue;

		input_mt_slot(mt->input, slot);
		if (!input_mt_report_slot_state(mt->input, MT_TOOL_FINGER,
						f[i].state == MT_TOUCH_STARTED ||
						f[i].state == MT_TOUCH_MOVED))
			continue;

		/* Signed: a finger at the very edge reads slightly negative. */
		x = clamp_t(int, (s16)le16_to_cpu(f[i].abs_x), 0, mt->props.max_x);
		y = clamp_t(int, (s16)le16_to_cpu(f[i].abs_y), 0, mt->props.max_y);

		touchscreen_report_pos(mt->input, &mt->props, x, y, true);
		input_report_abs(mt->input, ABS_MT_WIDTH_MAJOR,
				 le16_to_cpu(f[i].tool_major));
		input_report_abs(mt->input, ABS_MT_WIDTH_MINOR,
				 le16_to_cpu(f[i].tool_minor));
		input_report_abs(mt->input, ABS_MT_ORIENTATION,
				 (s16)le16_to_cpu(f[i].orientation));
		input_report_abs(mt->input, ABS_MT_TOUCH_MAJOR,
				 le16_to_cpu(f[i].touch_major));
		input_report_abs(mt->input, ABS_MT_TOUCH_MINOR,
				 le16_to_cpu(f[i].touch_minor));
	}

	input_mt_sync_frame(mt->input);
	input_sync(mt->input);
}

/* A packet that holds a whole message, which every touch report so far has. */
static void apple_mt_packet(struct apple_mt *mt)
{
	const u8 *pkt = mt->hrx + HIDSPI_PAD;
	const u8 *msg = pkt + 8;
	u16 len = get_unaligned_le16(pkt + 6);
	u16 plen;

	if (pkt[0] != HIDSPI_READ || pkt[1] != GRAPE_IFACE ||
	    get_unaligned_le16(pkt + 2) || get_unaligned_le16(pkt + 4) ||
	    len < 10)
		return;
	if (crc16(0, msg, len - 2) != get_unaligned_le16(msg + len - 2))
		return;

	plen = get_unaligned_le16(msg + 6);
	if (msg[0] != 0x10 || plen + 10 > len || !plen ||
	    msg[8] != GRAPE_REPORT_TOUCH)
		return;

	apple_mt_touches(mt, msg + 8, plen);
}

static int z2_read_packet(struct apple_mt *mt, bool *valid);

/* The line stays low while the device has data, so this runs until it is out. */
static irqreturn_t apple_mt_irq(int irq, void *data)
{
	struct apple_mt *mt = data;

	if (mt->z2) {
		bool valid;
		int ret = z2_read_packet(mt, &valid);

		if (ret)
			dev_warn_ratelimited(mt->dev, "z2 read: %d\n", ret);
		/*
		 * A frame that cannot be read keeps the level interrupt asserted
		 * and this thread would run back to back. After a run of such
		 * reads, poll slowly until the chip delivers a good frame again.
		 */
		if (valid) {
			mt->z2_fail = 0;
		} else if (++mt->z2_fail >= 32) {
			if (mt->z2_fail == 32)
				dev_warn(mt->dev, "z2: no good frame in 32 interrupts, slowing down\n");
			msleep(50);
		}
		return IRQ_HANDLED;
	}

	hidspi_tx_none(mt);
	if (hidspi_xfer(mt) > 0)
		apple_mt_packet(mt);

	return IRQ_HANDLED;
}


/*
 * Z2 runtime, ported from the iPad 7 (J172) apple_z2 driver: the J417
 * firmware says "Protocol: Z2", SPI mode 3, CS delay 10 us, inter packet
 * delay 125 us. Commands are 16 bytes with a byte-sum LE16 at the end.
 */
#define Z2_CMD_SIZE		16
#define Z2_RX_SIZE		4000
#define Z2_CMD_READ_INT		0xeb
#define Z2_REPLY_INT		0xe1
#define Z2_CMD_DEVICE_INFO	0xe2
#define Z2_CMD_REPORT_INFO	0xe3
#define Z2_CMD_WRITE_SHORT	0xe4
#define Z2_CMD_READ_SHORT	0xe6
#define Z2_CMD_READ_LONG	0xe7
#define Z2_CMD_LAST		0xe1
#define Z2_CMD_WAKE		0xee
#define Z2_FRAME_INPUT		0x90
#define Z2_IFACE_GRAPE		BIT(1)
#define Z2_REPORT_TOUCH		0x76
#define Z2_REPORT_SURFACE	0xd9
#define Z2_SURFACE_SIZE		16
#define Z2_HDR_SIZE		32
#define Z2_CONTACT_SIZE		48
#define Z2_MAX_CONTACTS		32
#define Z2_FLOAT_FORMAT		BIT(1)
#define Z2_IPD_US		125

static void z2_sum(u8 *cmd, unsigned int len)
{
	u16 sum = 0;
	int i;

	for (i = 0; i < len - 2; i++)
		sum += cmd[i];
	put_unaligned_le16(sum, cmd + len - 2);
}

static bool z2_sum_ok(const u8 *cmd, unsigned int len)
{
	u16 sum = 0;
	int i;

	for (i = 0; i < len - 2; i++)
		sum += cmd[i];
	return get_unaligned_le16(cmd + len - 2) == sum;
}

static void z2_ipd(void)
{
	usleep_range(Z2_IPD_US, Z2_IPD_US + 100);
}

static int z2_spi_setup(struct apple_mt *mt, u32 mode)
{
	struct spi_device *spi = mt->spi;

	spi->mode = mode;
	spi->cs_setup.value = 10;
	spi->cs_setup.unit = SPI_DELAY_UNIT_USECS;
	spi->cs_hold.value = 10;
	spi->cs_hold.unit = SPI_DELAY_UNIT_USECS;
	spi->cs_inactive.value = 10;
	spi->cs_inactive.unit = SPI_DELAY_UNIT_USECS;
	return spi_setup(spi);
}

static int z2_xfer(struct apple_mt *mt, const char *tag, bool post)
{
	struct spi_transfer x = {
		.tx_buf = mt->ztx, .rx_buf = mt->zrx, .len = Z2_CMD_SIZE,
	};
	int ret;

	z2_sum(mt->ztx, Z2_CMD_SIZE);
	ret = spi_sync_transfer(mt->spi, &x, 1);
	if (ret) {
		dev_err(mt->dev, "z2 %s: %d\n", tag, ret);
		return ret;
	}
	if (post)
		z2_ipd();
	dev_dbg(mt->dev, "z2 %s tx=%*ph rx=%*ph\n", tag,
		 Z2_CMD_SIZE, mt->ztx, Z2_CMD_SIZE, mt->zrx);
	return 0;
}

static int z2_cmd(struct apple_mt *mt, u8 cmd, u8 arg, const char *tag, bool post)
{
	memset(mt->ztx, 0, Z2_CMD_SIZE);
	memset(mt->zrx, 0, Z2_CMD_SIZE);
	mt->ztx[0] = cmd;
	mt->ztx[1] = arg;
	return z2_xfer(mt, tag, post);
}

static int z2_device_info(struct apple_mt *mt)
{
	int ret;

	ret = z2_cmd(mt, Z2_CMD_WAKE, 0, "wake", false);
	if (ret)
		return ret;
	usleep_range(2000, 2100);
	ret = z2_cmd(mt, Z2_CMD_DEVICE_INFO, 0, "devinfo", false);
	if (ret)
		return ret;
	z2_ipd();
	ret = z2_cmd(mt, Z2_CMD_LAST, 0, "devinfo-last", false);
	if (ret)
		return ret;
	if (mt->zrx[0] != Z2_CMD_DEVICE_INFO || !z2_sum_ok(mt->zrx, Z2_CMD_SIZE))
		return -EPROTO;
	dev_dbg(mt->dev, "z2 device info: platform %u interface %u max packet %u\n",
		 mt->zrx[1], mt->zrx[2], get_unaligned_le16(mt->zrx + 3));
	return 0;
}

static int z2_report_info(struct apple_mt *mt, u8 report, u8 *status, u16 *len)
{
	int i, ret;

	/* The answer comes one transfer late, sometimes two: ask until it is there. */
	for (i = 0; i < 6; i++) {
		ret = z2_cmd(mt, Z2_CMD_REPORT_INFO, report, "report-info", true);
		if (ret)
			return ret;
		if (i && mt->zrx[0] == Z2_CMD_REPORT_INFO && mt->zrx[1] == report &&
		    z2_sum_ok(mt->zrx, Z2_CMD_SIZE))
			break;
	}
	if (i == 6)
		return -EPROTO;
	*status = mt->zrx[2];
	*len = get_unaligned_le16(mt->zrx + 3);
	dev_dbg(mt->dev, "z2 report %02x: status %u len %u\n", report, *status, *len);
	return 0;
}

static int z2_read_report(struct apple_mt *mt, u8 report, u16 len)
{
	struct spi_transfer x = { };
	int ret;

	if (!len || len > Z2_RX_SIZE - 5)
		return -EMSGSIZE;
	memset(mt->ztx, 0, Z2_CMD_SIZE);
	memset(mt->zrx, 0, Z2_CMD_SIZE);
	mt->ztx[0] = len <= 11 ? Z2_CMD_READ_SHORT : Z2_CMD_READ_LONG;
	mt->ztx[1] = report;
	put_unaligned_le16(len, mt->ztx + 3);
	ret = z2_xfer(mt, "read-report", true);
	if (ret)
		return ret;
	if (len <= 11)
		return z2_cmd(mt, Z2_CMD_LAST, 0, "read-report-last", true);

	memset(mt->zrx, 0xa5, len + 5);
	x.tx_buf = mt->zrx;
	x.rx_buf = mt->zrx;
	x.len = len + 5;
	ret = spi_sync_transfer(mt->spi, &x, 1);
	if (ret)
		return ret;
	z2_ipd();
	print_hex_dump_debug("z2-rep: ", DUMP_PREFIX_OFFSET, 32, 1,
		       mt->zrx, min_t(int, len + 5, 160), false);
	return 0;
}

static int z2_write_report(struct apple_mt *mt, u8 report, const u8 *data, u8 len)
{
	int ret;

	if (len > 11)
		return -EINVAL;
	memset(mt->ztx, 0, Z2_CMD_SIZE);
	memset(mt->zrx, 0, Z2_CMD_SIZE);
	mt->ztx[0] = Z2_CMD_WRITE_SHORT;
	mt->ztx[1] = report;
	mt->ztx[2] = len;
	memcpy(mt->ztx + 3, data, len);
	ret = z2_xfer(mt, "write-report", true);
	if (ret)
		return ret;
	return z2_cmd(mt, Z2_CMD_LAST, 0, "write-report-last", true);
}

static int z2_surface(struct apple_mt *mt)
{
	const u8 *d = mt->zrx + 3;
	u16 len;
	u8 st;
	int ret;

	ret = z2_report_info(mt, Z2_REPORT_SURFACE, &st, &len);
	if (ret)
		return ret;
	if (st || len != Z2_SURFACE_SIZE)
		return -EPROTO;
	ret = z2_read_report(mt, Z2_REPORT_SURFACE, len);
	if (ret)
		return ret;
	if (mt->zrx[0] != Z2_CMD_READ_LONG || mt->zrx[1] != Z2_REPORT_SURFACE ||
	    mt->zrx[2] || !z2_sum_ok(mt->zrx, len + 5))
		return -EPROTO;
	mt->sensor_min_x = (s16)get_unaligned_le16(d + 8);
	mt->sensor_min_y = (s16)get_unaligned_le16(d + 10);
	mt->sensor_max_x = (s16)get_unaligned_le16(d + 12);
	mt->sensor_max_y = (s16)get_unaligned_le16(d + 14);
	if (mt->sensor_max_x <= mt->sensor_min_x ||
	    mt->sensor_max_y <= mt->sensor_min_y)
		return -EPROTO;
	mt->surface_valid = true;
	dev_dbg(mt->dev, "z2 surface %ux%u, x %d..%d, y %d..%d\n",
		 get_unaligned_le32(d), get_unaligned_le32(d + 4),
		 mt->sensor_min_x, mt->sensor_max_x,
		 mt->sensor_min_y, mt->sensor_max_y);
	return 0;
}

static bool z2_float(const u8 *raw, s64 *value)
{
	u32 bits = get_unaligned_le32(raw);
	u32 e = (bits >> 23) & 0xff;
	u64 sig, mag;
	int shift;

	if (e == 0xff)
		return false;
	if (!e) {
		*value = 0;
		return true;
	}
	sig = BIT_ULL(23) | (bits & GENMASK(22, 0));
	shift = e - 127 - 23;
	if (shift >= 0) {
		if (shift > 7)
			return false;
		mag = sig << shift;
	} else if (-shift >= 64) {
		mag = 0;
	} else {
		mag = DIV_ROUND_CLOSEST_ULL(sig, BIT_ULL(-shift));
	}
	if (mag > S32_MAX)
		return false;
	*value = bits & BIT(31) ? -(s64)mag : mag;
	return true;
}

/* Contacts are in micrometres, the descriptor in 0.01 mm. */
static bool z2_scale(const u8 *raw, s16 max, s16 min, unsigned int pixels,
		     unsigned int *pos)
{
	s64 c, num, den;

	if (max <= min || !z2_float(raw, &c))
		return false;
	num = c - 10LL * min;
	den = 10LL * (max - min);
	if (num <= 0)
		*pos = 0;
	else if (num >= den)
		*pos = pixels;
	else
		*pos = DIV_ROUND_CLOSEST_ULL((u64)num * pixels, den);
	return true;
}

static void z2_touches(struct apple_mt *mt, const u8 *msg, size_t len)
{
	unsigned int off, bytes, n, i, x, y;
	const u8 *c;
	int slot;
	static int dumps = 3;

	if (len < Z2_HDR_SIZE || msg[0] != Z2_REPORT_TOUCH)
		return;
	off = msg[2] + msg[14];
	bytes = get_unaligned_le16(msg + 16);
	n = msg[22];
	if (dumps > 0 && n) {
		dumps--;
		print_hex_dump_debug("z2-touch: ", DUMP_PREFIX_OFFSET, 32, 1,
			       msg, min_t(size_t, len, 128), false);
	}
	if (msg[2] < Z2_HDR_SIZE ||
	    !(get_unaligned_le16(msg + 12) & Z2_FLOAT_FORMAT) ||
	    n > Z2_MAX_CONTACTS || bytes != n * Z2_CONTACT_SIZE ||
	    off > len || bytes > len - off) {
		dev_warn_ratelimited(mt->dev,
				     "z2 bad touch layout len %zu hdr %u n %u bytes %u\n",
				     len, msg[2], n, bytes);
		return;
	}
	if (n && !mt->surface_valid)
		return;

	c = msg + off;
	for (i = 0; i < n; i++, c += Z2_CONTACT_SIZE) {
		slot = input_mt_get_slot_by_key(mt->input, c[0]);
		if (slot < 0)
			continue;
		input_mt_slot(mt->input, slot);
		if (!input_mt_report_slot_state(mt->input, MT_TOOL_FINGER,
						c[1] == MT_TOUCH_STARTED ||
						c[1] == MT_TOUCH_MOVED))
			continue;
		/*
		 * J417 (measured at the corners): the sensor's x runs along the
		 * panel's short side, the framebuffer is 2388x1668 landscape.
		 * Screen X = max_x - sensor y, screen Y = max_y - sensor x.
		 */
		if (!z2_scale(c + 4, mt->sensor_max_x, mt->sensor_min_x,
			      mt->props.max_y, &y) ||
		    !z2_scale(c + 8, mt->sensor_max_y, mt->sensor_min_y,
			      mt->props.max_x, &x))
			continue;
		input_report_abs(mt->input, ABS_MT_POSITION_X, mt->props.max_x - x);
		input_report_abs(mt->input, ABS_MT_POSITION_Y, mt->props.max_y - y);
	}
	input_mt_sync_frame(mt->input);
	input_sync(mt->input);
}

static bool z2_packet_ok(const u8 *b, size_t blen, u8 counter)
{
	u16 plen, sum;
	int i;

	if (blen < 7)
		return false;
	plen = get_unaligned_le16(b + 2);
	if (((b[0] + b[1] + b[2] + b[3] + b[4]) & 0xff) ||
	    (b[0] & 0xfe) != 0xea || b[1] != counter ||
	    plen < 2 || plen + 5 > blen)
		return false;
	sum = get_unaligned_le16(b + 5 + plen - 2);
	for (i = 0; i < plen - 2; i++)
		sum -= b[5 + i];
	return !sum;
}

static int z2_read_packet(struct apple_mt *mt, bool *valid)
{
	struct spi_transfer x = { };
	const u8 *p;
	size_t len;
	u16 plen, rlen;
	u8 counter;
	int ret;

	*valid = false;
	memset(mt->ztx, 0, Z2_CMD_SIZE);
	memset(mt->zrx, 0, Z2_CMD_SIZE);
	mt->ztx[0] = Z2_CMD_READ_INT;
	counter = mt->z2_parity + 1;
	mt->ztx[1] = counter;
	z2_sum(mt->ztx, Z2_CMD_SIZE);
	x.tx_buf = mt->ztx;
	x.rx_buf = mt->zrx;
	x.len = Z2_CMD_SIZE;
	ret = spi_sync_transfer(mt->spi, &x, 1);
	if (ret)
		return ret;
	z2_ipd();
	if (mt->zrx[0] != Z2_REPLY_INT)
		return 0;

	len = (get_unaligned_le16(mt->zrx + 1) + 8) & ~3;
	if (len > Z2_RX_SIZE)
		return -EMSGSIZE;
	memset(mt->zrx, 0xa5, len);
	x.tx_buf = mt->zrx;
	x.rx_buf = mt->zrx;
	x.len = len;
	ret = spi_sync_transfer(mt->spi, &x, 1);
	if (ret)
		return ret;

	if (!z2_packet_ok(mt->zrx, len, counter)) {
		if (mt->z2_bad++ < 6)
			print_hex_dump_debug("z2-bad: ", DUMP_PREFIX_OFFSET,
				       32, 1, mt->zrx, min_t(size_t, len, 96), false);
		return 0;
	}
	*valid = true;
	mt->z2_parity = !mt->z2_parity;

	plen = get_unaligned_le16(mt->zrx + 2) - 2;
	p = mt->zrx + 5;
	if (plen < 4 || p[0] != Z2_FRAME_INPUT) {
		dev_dbg(mt->dev, "z2 frame type %#x len %u: %*ph\n", p[0], plen,
			min_t(int, plen, 48), p);
		return 0;
	}
	if (!mt->input)
		return 0;
	rlen = get_unaligned_le16(p + 2);
	if (rlen != plen - 4 || !(p[1] & Z2_IFACE_GRAPE) || !rlen)
		return 0;
	z2_touches(mt, p + 4, rlen);
	return 0;
}

/* Bytes the chip has waiting for a read, from the header every answer starts with. */
static int z2_pending(struct apple_mt *mt)
{
	int ret = z2_cmd(mt, Z2_CMD_LAST, 0, "poll", true);

	if (ret)
		return ret;
	if (mt->zrx[0] != Z2_REPLY_INT)
		return 0;
	return get_unaligned_le16(mt->zrx + 1);
}

/*
 * A finger on the glass while the chip starts queues a frame. Left there, the
 * chip never raises its interrupt again, so fetch what comes for @ms.
 * Returns the number of good frames fetched, or a negative error.
 */
static int z2_drain(struct apple_mt *mt, unsigned int ms)
{
	unsigned long end = jiffies + msecs_to_jiffies(ms);
	unsigned int n = 0;
	bool valid;
	int ret, i;

	do {
		ret = z2_pending(mt);
		if (ret < 0)
			return ret;
		for (i = 0; ret > 0 && i < 4; i++) {
			ret = z2_read_packet(mt, &valid);
			/* a garbled length is one bad frame, not a dead chip */
			if (ret && ret != -EMSGSIZE)
				return ret;
			if (valid) {
				n++;
				break;
			}
			ret = 1;
		}
		if (ms)
			msleep(20);
	} while (time_before(jiffies, end));
	if (n)
		dev_dbg(mt->dev, "z2 fetched %u frames while starting\n", n);
	return n;
}

/* The J172 sequence after the firmware is up: info, first frame, reports. */
static int z2_init(struct apple_mt *mt)
{
	static const u8 rep9d[] = { 1, 0, 0, 0, 0, 0, 0, 0 };
	static const u8 repbf[] = { 0x9d, 0x81, 0x09, 0x00 };
	bool valid = false;
	u16 len;
	u8 st;
	int i, ret = -EPROTO;

	mt->z2_parity = 0;
	mt->z2_bad = 0;
	mt->z2_fail = 0;
	mt->surface_valid = false;

	/*
	 * The firmware's SPI config says CPOL=1/CPHA=1, but in mode 3 the chip
	 * never answered device info; mode 0 works at once.
	 */
	ret = z2_spi_setup(mt, SPI_MODE_0);
	if (ret)
		return ret;
	for (i = 0; i < 10; i++) {
		ret = z2_device_info(mt);
		if (!ret)
			break;
		msleep(20);
	}
	if (ret)
		dev_warn(mt->dev, "z2 device info failed: %d, going on\n", ret);

	for (i = 0; i < 10 && !valid; i++) {
		ret = z2_read_packet(mt, &valid);
		if (ret)
			return ret;
		if (!valid)
			msleep(10);
	}
	dev_dbg(mt->dev, "z2 first frame %s\n", valid ? "ok" : "missing");

	ret = z2_surface(mt);
	if (ret)
		dev_warn(mt->dev, "z2 surface descriptor failed: %d\n", ret);

	if (!z2_report_info(mt, 0xdb, &st, &len) && !st && len)
		z2_read_report(mt, 0xdb, len);
	if (!z2_report_info(mt, 0x73, &st, &len) && !st && len)
		z2_read_report(mt, 0x73, len);

	ret = z2_drain(mt, 2260);
	if (ret < 0)
		return ret;

	ret = z2_cmd(mt, Z2_CMD_WAKE, 0, "wake2", true);
	if (ret)
		return ret;
	usleep_range(2200, 2300);
	if (!z2_report_info(mt, 0x9d, &st, &len) && !st && len == sizeof(rep9d)) {
		z2_write_report(mt, 0x9d, rep9d, sizeof(rep9d));
		usleep_range(50500, 50700);
		z2_write_report(mt, 0x9d, rep9d, sizeof(rep9d));
	}
	if (!z2_report_info(mt, 0xbf, &st, &len) && !st && len == sizeof(repbf))
		z2_write_report(mt, 0xbf, repbf, sizeof(repbf));
	if (!z2_report_info(mt, 0xaf, &st, &len))
		dev_dbg(mt->dev, "z2 report enable state %u (2 = on)\n", st);

	/*
	 * With a finger on the glass the chip keeps queueing frames, so data
	 * waiting here is only a problem if it cannot be read: a good frame
	 * shows the chip is streaming, and the interrupt takes over.
	 */
	for (i = 0; i < 20; i++) {
		int fetched = z2_drain(mt, 0);

		if (fetched < 0)
			return fetched;
		ret = z2_pending(mt);
		if (ret <= 0 || fetched)
			break;
		msleep(10);
	}
	if (ret < 0)
		return ret;
	if (ret && i == 20) {
		dev_warn(mt->dev, "z2 frame of %d bytes stuck, starting again\n", ret);
		return -EAGAIN;
	}

	mt->z2_ready = true;
	dev_dbg(mt->dev, "z2 runtime up\n");
	return 0;
}

static int apple_mt_input(struct apple_mt *mt)
{
	struct input_dev *input;
	int ret;

	input = devm_input_allocate_device(mt->dev);
	if (!input)
		return -ENOMEM;

	input->name = "Apple multitouch";
	input->phys = "apple-mt-spi/input0";
	input->id.bustype = BUS_SPI;

	input_set_abs_params(input, ABS_MT_POSITION_X, 0, 0, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, 0, 0, 0);
	touchscreen_parse_properties(input, true, &mt->props);
	input_set_abs_params(input, ABS_MT_WIDTH_MAJOR, 0, 65535, 0, 0);
	input_set_abs_params(input, ABS_MT_WIDTH_MINOR, 0, 65535, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 65535, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MINOR, 0, 65535, 0, 0);
	input_set_abs_params(input, ABS_MT_ORIENTATION, -32768, 32767, 0, 0);

	ret = input_mt_init_slots(input, MT_MAX_FINGERS,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;

	mt->input = input;

	return input_register_device(input);
}

/*
 * The bootloader's SPI settings, as probe first sets them: "CS Delay" in the
 * firmware's SPI config, 200000 ns. z2_init() changes them for the runtime.
 */
static int apple_mt_spi_boot(struct spi_device *spi)
{
	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	spi->cs_setup.value = 200;
	spi->cs_setup.unit = SPI_DELAY_UNIT_USECS;
	spi->cs_hold.value = 0;
	spi->cs_hold.unit = SPI_DELAY_UNIT_USECS;
	spi->cs_inactive.value = 0;
	spi->cs_inactive.unit = SPI_DELAY_UNIT_USECS;
	return spi_setup(spi);
}

/* Power on, release reset and replay the boot script: 2.6 s. */
static int apple_mt_start_once(struct apple_mt *mt, const struct firmware *fw)
{
	int ret;

	/* a restart after z2_init() must not boot with the runtime's timing */
	if (mt->z2) {
		ret = apple_mt_spi_boot(mt->spi);
		if (ret)
			return ret;
	}

	ret = apple_mt_power_on(mt);
	if (ret)
		return ret;

	gpiod_set_value_cansleep(mt->reset, 0);
	/* The chip pulls its interrupt line within a millisecond. */
	msleep(20);

	ret = apple_mt_boot(mt, fw);
	if (!ret && mt->z2) {
		ret = z2_init(mt);
		if (ret)
			dev_err(mt->dev, "z2 init failed: %d\n", ret);
	}
	if (ret)
		apple_mt_power_off(mt);

	return ret;
}

/*
 * After running its firmware, the chip ignores the bootloader on the first
 * power cycle and answers on the second, so try twice. A cold chip answers
 * at once. Back to back the second try fails too: it worked after a rebind,
 * which waits and starts the Acorn again, so do both.
 */
static int apple_mt_start(struct apple_mt *mt)
{
	const struct firmware *fw;
	int ret;

	ret = request_firmware(&fw, mt->fw_name, mt->dev);
	if (ret)
		return ret;

	ret = apple_mt_start_once(mt, fw);
	if (ret) {
		msleep(200);
		ret = acorn_start(mt);
		if (!ret)
			ret = apple_mt_start_once(mt, fw);
	}
	release_firmware(fw);

	return ret;
}

static void apple_mt_stop(void *data)
{
	apple_mt_power_off(data);
}

static void apple_mt_put_pmu(void *pmu)
{
	i2c_put_adapter(pmu);
}

/* Lift every finger, so nothing stays pressed across a power cycle. */
static void apple_mt_release(struct apple_mt *mt)
{
	int i;

	for (i = 0; i < MT_MAX_FINGERS; i++) {
		input_mt_slot(mt->input, i);
		input_mt_report_slot_inactive(mt->input);
	}
	input_mt_sync_frame(mt->input);
	input_sync(mt->input);
}

/*
 * The boot script takes seconds, so resume returns at once and touch comes
 * back from a work item. The interrupt stays off until then.
 */
static void apple_mt_resume_work(struct work_struct *work)
{
	struct apple_mt *mt = container_of(work, struct apple_mt, resume_work);
	int ret;

	ret = apple_mt_start(mt);
	if (ret) {
		dev_err(mt->dev, "power on after resume failed: %d\n", ret);
		return;
	}
	mt->running = true;
	enable_irq(mt->spi->irq);
}

static int apple_mt_suspend(struct device *dev)
{
	struct apple_mt *mt = dev_get_drvdata(dev);

	cancel_work_sync(&mt->resume_work);
	if (!mt->running)
		return 0;

	disable_irq(mt->spi->irq);
	mt->running = false;
	apple_mt_release(mt);
	apple_mt_power_off(mt);

	return 0;
}

static int apple_mt_resume(struct device *dev)
{
	struct apple_mt *mt = dev_get_drvdata(dev);

	schedule_work(&mt->resume_work);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(apple_mt_pm, apple_mt_suspend, apple_mt_resume);

static void apple_mt_cancel(void *work)
{
	cancel_work_sync(work);
}

static int apple_mt_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct device_node *np;
	struct apple_mt *mt;
	u64 clk_reg;
	u32 addr;
	int ret;

	mt = devm_kzalloc(dev, sizeof(*mt), GFP_KERNEL);
	if (!mt)
		return -ENOMEM;

	mt->dev = dev;
	mt->spi = spi;
	INIT_WORK(&mt->resume_work, apple_mt_resume_work);
	spi_set_drvdata(spi, mt);
	mt->tx = devm_kzalloc(dev, 2 * HBPP_LEN, GFP_KERNEL);
	mt->rx = devm_kzalloc(dev, HBPP_LEN, GFP_KERNEL);
	mt->htx = devm_kzalloc(dev, HIDSPI_XFER, GFP_KERNEL);
	mt->hrx = devm_kzalloc(dev, HIDSPI_XFER + HIDSPI_PAD + 4, GFP_KERNEL);
	if (!mt->tx || !mt->rx || !mt->htx || !mt->hrx)
		return -ENOMEM;
	mt->z2 = of_property_read_bool(dev->of_node, "apple,z2");
	if (mt->z2) {
		mt->ztx = devm_kzalloc(dev, Z2_CMD_SIZE, GFP_KERNEL);
		mt->zrx = devm_kzalloc(dev, Z2_RX_SIZE, GFP_KERNEL);
		if (!mt->ztx || !mt->zrx)
			return -ENOMEM;
	}

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	/* "CS Delay" in the firmware's SPI config, 200000 ns. */
	spi->cs_setup.value = 200;
	spi->cs_setup.unit = SPI_DELAY_UNIT_USECS;
	ret = spi_setup(spi);
	if (ret)
		return ret;

	/* iBoot leaves it driven low, which is reset asserted. */
	mt->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(mt->reset))
		return PTR_ERR(mt->reset);

	/*
	 * Non-posted, like everything else on this SoC: a posted write to
	 * PMGR is dropped without an error.
	 */
	if (of_property_read_u64(dev->of_node, "apple,touch-clk-reg", &clk_reg))
		clk_reg = TOUCH_CLK;
	mt->clk = ioremap_np(clk_reg, 4);
	if (!mt->clk)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, apple_mt_unmap, mt->clk);
	if (ret)
		return ret;

	ret = device_property_read_string(dev, "firmware-name", &mt->fw_name);
	if (ret)
		return ret;

	np = of_parse_phandle(dev->of_node, "apple,smc", 0);
	if (np) {
		struct platform_device *pdev = of_find_device_by_node(np);
		const char *ldo, *ana;

		of_node_put(np);
		if (!pdev)
			return -EPROBE_DEFER;
		mt->smc = platform_get_drvdata(pdev);
		if (!mt->smc) {
			put_device(&pdev->dev);
			return -EPROBE_DEFER;
		}
		/* unbind before the SMC goes, suspend before and resume after it */
		if (!device_link_add(dev, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
			dev_warn(dev, "no device link to the SMC\n");
		put_device(&pdev->dev);
		if (of_property_read_string(dev->of_node, "apple,smc-ldo-key", &ldo) ||
		    of_property_read_string(dev->of_node, "apple,smc-ana-key", &ana) ||
		    strlen(ldo) != 4 || strlen(ana) != 4)
			return dev_err_probe(dev, -EINVAL, "need 4 character SMC rail keys\n");
		mt->key_ldo = get_unaligned_be32(ldo);
		mt->key_ana = get_unaligned_be32(ana);
		smc_rail_show(mt, mt->key_ldo);
		smc_rail_show(mt, mt->key_ana);
		dev_dbg(mt->dev, "touch clock %#llx = %#x\n", clk_reg, readl(mt->clk));
		goto start;
	}

	ret = of_property_read_u32(dev->of_node, "apple,pmu-addr", &addr);
	if (ret)
		return ret;
	mt->pmu_addr = addr;

	np = of_parse_phandle(dev->of_node, "apple,pmu-bus", 0);
	if (!np)
		return -ENODEV;
	mt->pmu = of_get_i2c_adapter_by_node(np);
	of_node_put(np);
	if (!mt->pmu)
		return -EPROBE_DEFER;
	ret = devm_add_action_or_reset(dev, apple_mt_put_pmu, mt->pmu);
	if (ret)
		return ret;

start:
	ret = acorn_start(mt);
	if (!ret)
		ret = apple_mt_start(mt);
	if (ret)
		return dev_err_probe(dev, ret, "bring-up failed\n");

	/*
	 * Undone in reverse: work, interrupt, input, then power. The work goes
	 * first, so a resume still running cannot enable a freed interrupt.
	 */
	ret = devm_add_action_or_reset(dev, apple_mt_stop, mt);
	if (ret)
		return ret;

	ret = apple_mt_input(mt);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, spi->irq, NULL, apple_mt_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					"apple-mt", mt);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, apple_mt_cancel, &mt->resume_work);
	if (ret)
		return ret;

	mt->running = true;
	enable_irq(spi->irq);

	return 0;
}

static const struct of_device_id apple_mt_of_match[] = {
	{ .compatible = "apple,t8020-multitouch" },
	{}
};
MODULE_DEVICE_TABLE(of, apple_mt_of_match);

static const struct spi_device_id apple_mt_spi_ids[] = {
	{ "t8020-multitouch" },
	{}
};
MODULE_DEVICE_TABLE(spi, apple_mt_spi_ids);

static struct spi_driver apple_mt_driver = {
	.driver = {
		.name = "apple-mt-spi",
		.of_match_table = apple_mt_of_match,
		.pm = pm_sleep_ptr(&apple_mt_pm),
	},
	.id_table = apple_mt_spi_ids,
	.probe = apple_mt_probe,
};
module_spi_driver(apple_mt_driver);

MODULE_DESCRIPTION("Apple multitouch over SPI");
MODULE_LICENSE("GPL");
