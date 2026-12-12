// SPDX-License-Identifier: GPL-2.0
/*
 * ST VL62L0, the time of flight proximity sensor ("Doppler") behind the AOP
 * on the iPhone XS. No datasheet: the start sequence and the calibration
 * from the chip's own NVM follow Apple's AOP firmware (VL62L0.cpp). Each
 * read runs one scan; the raw value is the return signal count, about 300
 * with nothing in front and about 28000 with a hand on the glass.
 */
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iio/iio.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/unaligned.h>

#define VL62L0_ID		0xd0
#define VL62L0_REG_STATUS	0x94	/* bits 1 and 3: scan done */
#define VL62L0_REG_RESULT	0x76	/* six u32 BE counters, then two u24 */
#define VL62L0_REG_VCSEL	0x9a	/* u32 BE, for the threshold search */
#define VL62L0_STATUS_DONE	(BIT(1) | BIT(3))
#define VL62L0_VCSEL_TARGET	0x180
#define VL62L0_VCSEL_MAX	0x2a

/* SPADs in the order the firmware enables them, as bit numbers */
static const u8 vl62l0_spads[] = {
	0x53, 0x56, 0x52, 0x57, 0x51, 0x54, 0x50, 0x55, 0x4d, 0x58, 0x4c, 0x59,
	0x49, 0x5c, 0x48, 0x5d, 0x4f, 0x5a, 0x4e, 0x5b, 0x4b, 0x5e, 0x4a, 0x5f,
};

/* FUN_0107efb4 and the two helpers it calls, minus the calibrated parts */
static const u8 vl62l0_config[][2] = {
	{ 0x09, 0x18 }, { 0xc5, 0x00 }, { 0x0c, 0x00 }, { 0x14, 0x00 },
	{ 0x70, 0xff },
	{ 0x71, 0x04 }, { 0x0c, 0x0e }, { 0xc5, 0x01 }, { 0x07, 0x01 },
	{ 0x08, 0x01 }, { 0x5a, 0x01 }, { 0x02, 0x02 }, { 0x13, 0x00 },
	{ 0x0e, 0x0b }, { 0x06, 0x05 }, { 0x24, 0x03 }, { 0x25, 0x03 },
	{ 0xc4, 0x45 }, { 0x18, 0x03 }, { 0x17, 0x3e }, { 0x5d, 0x02 },
	{ 0x5e, 0x05 }, { 0x5f, 0x01 }, { 0x62, 0x02 }, { 0x63, 0x02 },
	{ 0x60, 0x05 }, { 0x61, 0x05 }, { 0x64, 0x0c },
};

struct vl62l0_data {
	struct i2c_client *client;
	struct mutex lock;	/* one scan at a time */
	u32 near_level;
};

static int vl62l0_write(struct i2c_client *c, u8 reg, const u8 *val, int n)
{
	u8 buf[20];
	int ret;

	buf[0] = reg;
	memcpy(buf + 1, val, n);
	ret = i2c_master_send(c, buf, n + 1);
	return ret < 0 ? ret : 0;
}

static int vl62l0_w(struct i2c_client *c, u8 reg, u8 val)
{
	return vl62l0_write(c, reg, &val, 1);
}

/* One transfer: the PA Semi adapter has no SMBus block reads. */
static int vl62l0_read(struct i2c_client *c, u8 reg, u8 *val, int n)
{
	struct i2c_msg msgs[] = {
		{ .addr = c->addr, .len = 1, .buf = &reg },
		{ .addr = c->addr, .flags = I2C_M_RD, .len = n, .buf = val },
	};
	int ret = i2c_transfer(c->adapter, msgs, ARRAY_SIZE(msgs));

	if (ret < 0)
		return ret;
	return ret == ARRAY_SIZE(msgs) ? 0 : -EIO;
}

/* NVM byte reads through a word window, FUN_0107eb4c */
static int vl62l0_nvm(struct i2c_client *c, u8 addr, u8 *val, int n)
{
	u8 word[4];
	int i, ret = 0;

	for (i = 0; i < n && !ret; i++) {
		ret = vl62l0_w(c, 0x2d, (addr + i) >> 2) ?: vl62l0_w(c, 0x2e, 0) ?:
		      vl62l0_w(c, 0x2e, 1) ?: vl62l0_read(c, 0x2f, word, 4);
		val[i] = word[(addr + i) & 3];
	}
	return ret;
}

static int vl62l0_vcsel_reading(struct i2c_client *c, u8 step, u8 base, u32 *v)
{
	u8 buf[4] = { step - base, 0x16 };
	int ret = vl62l0_write(c, 0x66, buf, 2);

	if (ret)
		return ret;
	usleep_range(1040, 1200);
	ret = vl62l0_read(c, VL62L0_REG_VCSEL, buf, 4);
	*v = get_unaligned_be32(buf);
	return ret;
}

/*
 * Laser threshold search, FUN_0107fa8c: step the drive until the reading
 * crosses 0x180, at most ten steps from the NVM's starting point.
 */
static int vl62l0_vcsel(struct i2c_client *c, u8 step, u8 base)
{
	static const u8 search[] = { 0x00, 0x15 }, run[] = { 0x00, 0x0d };
	u32 v = 0;
	int i, ret;

	ret = vl62l0_write(c, 0x6d, search, 2) ?:
	      vl62l0_vcsel_reading(c, step, base, &v);
	if (v > VL62L0_VCSEL_TARGET) {
		/* down until at or under, then one back up */
		for (i = 0; !ret && v > VL62L0_VCSEL_TARGET && step > base && i < 10; i++)
			ret = vl62l0_vcsel_reading(c, --step, base, &v);
		step++;
	} else {
		for (i = 0; !ret && v < VL62L0_VCSEL_TARGET && step < VL62L0_VCSEL_MAX && i < 10; i++)
			ret = vl62l0_vcsel_reading(c, ++step, base, &v);
	}
	return ret ?: vl62l0_write(c, 0x6d, run, 2) ?: vl62l0_w(c, 0x66, step);
}

static int vl62l0_seq(struct i2c_client *c, const u8 (*seq)[2], int n)
{
	int i, ret = 0;

	for (i = 0; i < n && !ret; i++)
		ret = vl62l0_w(c, seq[i][0], seq[i][1]);
	return ret;
}

static int vl62l0_start(struct i2c_client *c)
{
	static const u8 zero[2], reset[][2] = {
		{ 0xfe, 1 }, { 0xfe, 0 }, { 0x04, 0x18 }, { 0x0d, 0x0c },
		{ 0x16, 0x04 }, { 0x03, 0x06 }, { 0x75, 0 }, { 0xc1, 0 },
		/* oscillator on, FUN_0107e9c0 */
		{ 0x71, 0 }, { 0x14, 1 }, { 0x0c, 0x0e }, { 0xc5, 1 },
	}, nvm_close[][2] = { { 0x26, 0 }, { 0x27, 0 }, { 0x05, 9 } },
	   spad_tail[][2] = { { 0x0f, 0x90 }, { 0x35, 7 }, { 0x05, 1 } };
	u8 id, rev, cal[18], spad[6], cnt, b[20], spads[18] = { 0 }, good[18] = { 0 };
	u8 sel, st[2], base;
	int i, n, ret;

	ret = vl62l0_write(c, 0x10, zero, 2);
	usleep_range(70, 100);
	ret = ret ?: vl62l0_w(c, 0x04, 0x18) ?: vl62l0_read(c, 0, &id, 1);
	if (ret)
		return ret;
	if (id != VL62L0_ID)
		return -ENODEV;
	ret = vl62l0_seq(c, reset, ARRAY_SIZE(reset));
	usleep_range(20, 50);
	ret = ret ?: vl62l0_w(c, 0x09, 0x1a);
	usleep_range(100, 150);

	/* NVM window open, FUN_0107eab8 */
	ret = ret ?: vl62l0_w(c, 0x05, 4) ?: vl62l0_w(c, 0x27, 1);
	usleep_range(50, 100);
	ret = ret ?: vl62l0_w(c, 0x26, 1) ?:
	      vl62l0_nvm(c, 0x0a, &rev, 1) ?:
	      vl62l0_nvm(c, 0x24, cal, sizeof(cal)) ?:
	      vl62l0_nvm(c, 0x36, spad, sizeof(spad)) ?:
	      vl62l0_nvm(c, 0x43, &sel, 1) ?:
	      vl62l0_nvm(c, rev < 0x27 ? 0x58 : 0x45, &cnt, 1) ?:
	      vl62l0_nvm(c, 0x3c, b, sizeof(b)) ?:
	      vl62l0_seq(c, nvm_close, ARRAY_SIZE(nvm_close));
	if (ret)
		return ret;

	/*
	 * SPAD map, FUN_010776c4: the NVM marks good SPADs in a 6-byte group
	 * per bank; take the first cnt good ones in the firmware's order.
	 */
	memcpy(good, spad, 6);
	sel >>= 6;
	if (sel && sel < 3)
		for (i = 0; i < 6; i++)
			good[sel * 6 + i] = ~spad[i];
	for (i = 0, n = 0; i < ARRAY_SIZE(vl62l0_spads) && n < cnt; i++) {
		u8 s = vl62l0_spads[i];

		if (good[6 + (s >> 3)] & BIT(s & 7)) {
			spads[s >> 3] |= BIT(s & 7);
			n++;
		}
	}
	for (i = 0; i < sizeof(cal); i++)
		cal[i] = ~cal[i];

	/* then the self check, FUN_0107ee30 */
	ret = vl62l0_write(c, 0x4e, spads, 6) ?:
	      vl62l0_write(c, 0x48, spads + 6, 6) ?:
	      vl62l0_write(c, 0x54, spads + 12, 6) ?:
	      vl62l0_write(c, 0x36, cal, sizeof(cal)) ?:
	      vl62l0_w(c, 0x34, rev < 0x25 ? b[4] : b[14]) ?:
	      vl62l0_seq(c, spad_tail, ARRAY_SIZE(spad_tail));
	usleep_range(750, 1000);
	ret = ret ?: vl62l0_read(c, VL62L0_REG_STATUS, st, 2);
	if (ret)
		return ret;
	if ((st[0] & BIT(5)) && (st[1] & BIT(5)))
		return -EIO;
	ret = vl62l0_w(c, 0x05, 9) ?:
	      vl62l0_seq(c, vl62l0_config, ARRAY_SIZE(vl62l0_config));
	if (ret)
		return ret;
	base = b[6] > 7 ? b[6] >> 3 : 10;
	return vl62l0_vcsel(c, base + (b[7] & 0x3f), base);
}

static int vl62l0_scan(struct vl62l0_data *data, int *val)
{
	static const u8 go[] = { 0xff, 0x16 };
	struct i2c_client *c = data->client;
	u8 st, res[31];
	int ret, err;

	ret = vl62l0_write(c, 0x70, go, 2);
	if (ret)
		return ret;
	ret = read_poll_timeout(vl62l0_read, err, err || (st & VL62L0_STATUS_DONE),
				2000, 200000, true, c, VL62L0_REG_STATUS, &st, 1);
	if (ret || err)
		return ret ?: err;
	ret = vl62l0_read(c, VL62L0_REG_RESULT, res, sizeof(res));
	if (ret)
		return ret;
	*val = get_unaligned_be32(res + 4);
	return 0;
}

static ssize_t vl62l0_near_level(struct iio_dev *indio_dev, uintptr_t priv,
				 const struct iio_chan_spec *chan, char *buf)
{
	struct vl62l0_data *data = iio_priv(indio_dev);

	return sysfs_emit(buf, "%u\n", data->near_level);
}

static const struct iio_chan_spec_ext_info vl62l0_ext_info[] = {
	{ .name = "nearlevel", .shared = IIO_SEPARATE, .read = vl62l0_near_level },
	{ }
};

static const struct iio_chan_spec vl62l0_channels[] = {
	{
		.type = IIO_PROXIMITY,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
		.ext_info = vl62l0_ext_info,
	},
};

static int vl62l0_read_raw(struct iio_dev *indio_dev,
			   struct iio_chan_spec const *chan,
			   int *val, int *val2, long mask)
{
	struct vl62l0_data *data = iio_priv(indio_dev);
	int ret;

	if (mask != IIO_CHAN_INFO_RAW)
		return -EINVAL;

	mutex_lock(&data->lock);
	ret = vl62l0_scan(data, val);
	mutex_unlock(&data->lock);

	return ret ?: IIO_VAL_INT;
}

static const struct iio_info vl62l0_info = {
	.read_raw = vl62l0_read_raw,
};

/* Power down, FUN_0107f4d8 */
static void vl62l0_stop(void *client)
{
	vl62l0_w(client, 0x71, 0);
	vl62l0_w(client, 0x11, 3);
}

static int vl62l0_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct iio_dev *indio_dev;
	struct vl62l0_data *data;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	data->client = client;
	mutex_init(&data->lock);
	device_property_read_u32(dev, "proximity-near-level", &data->near_level);

	ret = vl62l0_start(client);
	if (ret)
		return dev_err_probe(dev, ret, "failed to start\n");
	ret = devm_add_action_or_reset(dev, vl62l0_stop, client);
	if (ret)
		return ret;

	indio_dev->name = "vl62l0";
	indio_dev->info = &vl62l0_info;
	indio_dev->channels = vl62l0_channels;
	indio_dev->num_channels = ARRAY_SIZE(vl62l0_channels);
	indio_dev->modes = INDIO_DIRECT_MODE;

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id vl62l0_of_match[] = {
	{ .compatible = "st,vl62l0" },
	{ }
};
MODULE_DEVICE_TABLE(of, vl62l0_of_match);

static struct i2c_driver vl62l0_driver = {
	.driver = {
		.name = "vl62l0",
		.of_match_table = vl62l0_of_match,
	},
	.probe = vl62l0_probe,
};
module_i2c_driver(vl62l0_driver);

MODULE_DESCRIPTION("ST VL62L0 proximity sensor");
MODULE_LICENSE("GPL");
