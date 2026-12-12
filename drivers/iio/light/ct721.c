// SPDX-License-Identifier: GPL-2.0
/*
 * Apple CT721/CT723 six-channel ambient light sensor ("IceFish"), behind the
 * AOP on the iPhone XS and XR. No public datasheet: registers follow Apple's
 * AOP firmware (ALSCT721.cpp). Raw counts only: iOS turns them into lux with
 * a 220-byte per-unit calibration that is not in the device tree.
 */
#include <linux/bits.h>
#include <linux/i2c.h>
#include <linux/iio/iio.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/unaligned.h>

#define CT721_REG_INIT		0x86	/* firmware writes 4 once */
#define CT721_REG_GAIN		0x87
#define CT721_REG_ATIME		0x88	/* (256 - val) * 2.78 ms */
#define CT721_REG_ENABLE	0x89
#define CT721_REG_STATUS	0x8a	/* then six u16 LE channels */
#define CT721_REG_ID		0xa4	/* 0xf8 | variant */

#define CT721_ENABLE		0x23
#define CT721_STATUS_VALID	BIT(1)
#define CT721_NUM_CH		6

/* The AOP firmware's defaults. */
#define CT721_ATIME_DEFAULT	0x24
#define CT721_GAIN_DEFAULT	0x08

struct ct721_data {
	struct i2c_client *client;
	struct mutex lock;	/* protects ch */
	u16 ch[CT721_NUM_CH];	/* last valid sample: a read clears the chip's */
};

#define CT721_CHANNEL(idx) {					\
	.type = IIO_INTENSITY,					\
	.indexed = 1,						\
	.channel = idx,						\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),		\
}

static const struct iio_chan_spec ct721_channels[] = {
	CT721_CHANNEL(0), CT721_CHANNEL(1), CT721_CHANNEL(2),
	CT721_CHANNEL(3), CT721_CHANNEL(4), CT721_CHANNEL(5),
};

static int ct721_update(struct ct721_data *data)
{
	u8 reg = CT721_REG_STATUS, buf[1 + 2 * CT721_NUM_CH];
	struct i2c_msg msgs[] = {
		{ .addr = data->client->addr, .len = 1, .buf = &reg },
		{ .addr = data->client->addr, .flags = I2C_M_RD,
		  .len = sizeof(buf), .buf = buf },
	};
	int i, ret;

	/* One transfer: the PA Semi adapter has no SMBus block reads. */
	ret = i2c_transfer(data->client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret < 0)
		return ret;
	if (ret != ARRAY_SIZE(msgs))
		return -EIO;

	if (buf[0] & CT721_STATUS_VALID)
		for (i = 0; i < CT721_NUM_CH; i++)
			data->ch[i] = get_unaligned_le16(&buf[1 + 2 * i]);

	return 0;
}

static int ct721_read_raw(struct iio_dev *indio_dev,
			  struct iio_chan_spec const *chan,
			  int *val, int *val2, long mask)
{
	struct ct721_data *data = iio_priv(indio_dev);
	int ret;

	if (mask != IIO_CHAN_INFO_RAW)
		return -EINVAL;

	mutex_lock(&data->lock);
	ret = ct721_update(data);
	*val = data->ch[chan->channel];
	mutex_unlock(&data->lock);

	return ret ? ret : IIO_VAL_INT;
}

static const struct iio_info ct721_info = {
	.read_raw = ct721_read_raw,
};

static void ct721_disable(void *client)
{
	i2c_smbus_write_byte_data(client, CT721_REG_ENABLE, 0);
}

static int ct721_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct iio_dev *indio_dev;
	struct ct721_data *data;
	int ret;

	ret = i2c_smbus_read_byte_data(client, CT721_REG_ID);
	if (ret < 0)
		return ret;
	if ((ret & 0xfc) != 0xf8)
		return dev_err_probe(dev, -ENODEV, "unknown id %02x\n", ret);

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	data->client = client;
	mutex_init(&data->lock);

	ret = i2c_smbus_write_byte_data(client, CT721_REG_INIT, 4);
	if (!ret)
		ret = i2c_smbus_write_byte_data(client, CT721_REG_ATIME,
						CT721_ATIME_DEFAULT);
	if (!ret)
		ret = i2c_smbus_write_byte_data(client, CT721_REG_GAIN,
						CT721_GAIN_DEFAULT);
	if (!ret)
		ret = i2c_smbus_write_byte_data(client, CT721_REG_ENABLE,
						CT721_ENABLE);
	if (ret)
		return dev_err_probe(dev, ret, "failed to start\n");

	ret = devm_add_action_or_reset(dev, ct721_disable, client);
	if (ret)
		return ret;

	indio_dev->name = "ct721";
	indio_dev->info = &ct721_info;
	indio_dev->channels = ct721_channels;
	indio_dev->num_channels = ARRAY_SIZE(ct721_channels);
	indio_dev->modes = INDIO_DIRECT_MODE;

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id ct721_of_match[] = {
	{ .compatible = "apple,ct721" },
	{ }
};
MODULE_DEVICE_TABLE(of, ct721_of_match);

static struct i2c_driver ct721_driver = {
	.driver = {
		.name = "ct721",
		.of_match_table = ct721_of_match,
	},
	.probe = ct721_probe,
};
module_i2c_driver(ct721_driver);

MODULE_DESCRIPTION("Apple CT721 ambient light sensor");
MODULE_LICENSE("GPL");
