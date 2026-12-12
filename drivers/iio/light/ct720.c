// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple CT720 four-channel ambient light sensor, as found twice behind the
 * AOP on the 2020 iPad Pro (ADT als,ct720, I2C 0x29 and 0x39).
 *
 * No datasheet. The register map is the AMS TCS3472 one with the command bit
 * folded into the address, taken from the AOP firmware (ALSCT720.cpp) and
 * checked on the device: enable at 0x80, integration time at 0x81, gain as a
 * power of two at 0x8f, ID 0xe8 at 0x92, status at 0x93 and four u16 LE
 * channels from 0x94. The firmware calls them R, G, B, C with C read first.
 *
 * The lux scale is not calibrated: iPadOS uses a per-device calibration that
 * is not in the device tree. in_illuminance is the clear channel normalised
 * to the highest gain and the longest integration time, and its scale can be
 * written.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/math64.h>
#include <linux/iio/iio.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/unaligned.h>

#define CT720_REG_ENABLE	0x80
#define CT720_REG_ATIME		0x81	/* (256 - val) cycles of 2.78 ms */
#define CT720_REG_CFG		0x8e	/* firmware writes 0 */
#define CT720_REG_GAIN		0x8f	/* gain is 2^val */
#define CT720_REG_ID		0x92
#define CT720_REG_STATUS	0x93	/* then C, R, G, B */

#define CT720_ID		0xe8
#define CT720_ENABLE		0x03
#define CT720_STATUS_VALID	BIT(0)
#define CT720_ATIME		0xdd	/* 35 cycles, 97 ms: the firmware's */
#define CT720_CYCLES		(256 - CT720_ATIME)
#define CT720_GAIN_MAX		11
#define CT720_NUM_CH		4

struct ct720_data {
	struct i2c_client *client;
	struct mutex lock;
	u16 ch[CT720_NUM_CH];
	u8 gain;
	u8 sample_gain;		/* the gain ch[] was measured with */
	int scale_micro;
};

enum { CT720_C, CT720_R, CT720_G, CT720_B };

#define CT720_CHANNEL(idx, mod) {				\
	.type = IIO_INTENSITY,					\
	.modified = 1,						\
	.channel2 = mod,					\
	.address = idx,						\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),		\
}

static const struct iio_chan_spec ct720_channels[] = {
	CT720_CHANNEL(CT720_C, IIO_MOD_LIGHT_CLEAR),
	CT720_CHANNEL(CT720_R, IIO_MOD_LIGHT_RED),
	CT720_CHANNEL(CT720_G, IIO_MOD_LIGHT_GREEN),
	CT720_CHANNEL(CT720_B, IIO_MOD_LIGHT_BLUE),
	{
		.type = IIO_LIGHT,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_SCALE),
	},
};

static int ct720_set_gain(struct ct720_data *data, u8 gain)
{
	int ret = i2c_smbus_write_byte_data(data->client, CT720_REG_GAIN, gain);

	if (!ret)
		data->gain = gain;
	return ret;
}

/* Reads one sample and moves the gain towards the middle of the range. */
static int ct720_update(struct ct720_data *data)
{
	u8 reg = CT720_REG_STATUS, buf[1 + 2 * CT720_NUM_CH];
	struct i2c_msg msgs[] = {
		{ .addr = data->client->addr, .len = 1, .buf = &reg },
		{ .addr = data->client->addr, .flags = I2C_M_RD,
		  .len = sizeof(buf), .buf = buf },
	};
	int i, ret, tries;

	for (tries = 0; tries < 4; tries++) {
		ret = i2c_transfer(data->client->adapter, msgs, ARRAY_SIZE(msgs));
		if (ret < 0)
			return ret;
		if (ret != ARRAY_SIZE(msgs))
			return -EIO;
		if (!(buf[0] & CT720_STATUS_VALID))
			return 0;

		for (i = 0; i < CT720_NUM_CH; i++)
			data->ch[i] = get_unaligned_le16(&buf[1 + 2 * i]);
		data->sample_gain = data->gain;

		if (data->ch[CT720_C] > 40000 && data->gain > 0)
			ret = ct720_set_gain(data, data->gain > 2 ? data->gain - 2 : 0);
		else if (data->ch[CT720_C] < 400 && data->gain < CT720_GAIN_MAX)
			ret = ct720_set_gain(data, min(data->gain + 2, CT720_GAIN_MAX));
		else
			return 0;
		if (ret)
			return ret;
		/* two integration times: one to finish, one with the new gain */
		msleep(2 * CT720_CYCLES * 3);
	}

	return 0;
}

static int ct720_read_raw(struct iio_dev *indio_dev,
			  struct iio_chan_spec const *chan,
			  int *val, int *val2, long mask)
{
	struct ct720_data *data = iio_priv(indio_dev);
	int ret;

	if (mask == IIO_CHAN_INFO_SCALE) {
		*val = data->scale_micro / 1000000;
		*val2 = data->scale_micro % 1000000;
		return IIO_VAL_INT_PLUS_MICRO;
	}

	if (mask != IIO_CHAN_INFO_RAW)
		return -EINVAL;

	mutex_lock(&data->lock);
	ret = ct720_update(data);
	if (chan->type == IIO_LIGHT)
		/* at most 65535 << 19 / 35, which fits an int; the product does not */
		*val = div_u64((u64)data->ch[CT720_C] <<
			       (CT720_GAIN_MAX - data->sample_gain + 8),
			       CT720_CYCLES);
	else
		*val = data->ch[chan->address];
	mutex_unlock(&data->lock);

	return ret ? ret : IIO_VAL_INT;
}

static int ct720_write_raw(struct iio_dev *indio_dev,
			   struct iio_chan_spec const *chan,
			   int val, int val2, long mask)
{
	struct ct720_data *data = iio_priv(indio_dev);

	if (mask != IIO_CHAN_INFO_SCALE || chan->type != IIO_LIGHT)
		return -EINVAL;

	data->scale_micro = val * 1000000 + val2;
	return 0;
}

static int ct720_write_raw_get_fmt(struct iio_dev *indio_dev,
				   struct iio_chan_spec const *chan, long mask)
{
	return IIO_VAL_INT_PLUS_MICRO;
}

static const struct iio_info ct720_info = {
	.read_raw = ct720_read_raw,
	.write_raw = ct720_write_raw,
	.write_raw_get_fmt = ct720_write_raw_get_fmt,
};

static void ct720_disable(void *client)
{
	i2c_smbus_write_byte_data(client, CT720_REG_ENABLE, 0);
}

static int ct720_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct iio_dev *indio_dev;
	struct ct720_data *data;
	int ret;

	ret = i2c_smbus_read_byte_data(client, CT720_REG_ID);
	if (ret < 0)
		return ret;
	if (ret != CT720_ID)
		return dev_err_probe(dev, -ENODEV, "unknown id %02x\n", ret);

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	data->client = client;
	mutex_init(&data->lock);
	/* a guess, to be replaced by a measured value */
	data->scale_micro = 2000;
	data->sample_gain = 6;

	ret = i2c_smbus_write_byte_data(client, CT720_REG_CFG, 0);
	if (!ret)
		ret = i2c_smbus_write_byte_data(client, CT720_REG_ATIME,
						CT720_ATIME);
	if (!ret)
		ret = ct720_set_gain(data, 6);
	if (!ret)
		ret = i2c_smbus_write_byte_data(client, CT720_REG_ENABLE,
						CT720_ENABLE);
	if (ret)
		return dev_err_probe(dev, ret, "failed to start\n");

	ret = devm_add_action_or_reset(dev, ct720_disable, client);
	if (ret)
		return ret;

	indio_dev->name = "ct720";
	indio_dev->info = &ct720_info;
	indio_dev->channels = ct720_channels;
	indio_dev->num_channels = ARRAY_SIZE(ct720_channels);
	indio_dev->modes = INDIO_DIRECT_MODE;

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id ct720_of_match[] = {
	{ .compatible = "apple,ct720" },
	{ }
};
MODULE_DEVICE_TABLE(of, ct720_of_match);

static struct i2c_driver ct720_driver = {
	.driver = {
		.name = "ct720",
		.of_match_table = ct720_of_match,
	},
	.probe = ct720_probe,
};
module_i2c_driver(ct720_driver);

MODULE_DESCRIPTION("Apple CT720 ambient light sensor");
MODULE_LICENSE("GPL");
