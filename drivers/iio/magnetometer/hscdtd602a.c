// SPDX-License-Identifier: GPL-2.0
/*
 * ALPS HSCDTD602A ("Moly") 3-axis magnetometer, as found behind the AOP on
 * the iPhone XS and XR. No public datasheet: register use follows Apple's
 * AOP firmware (HSCDTD602A.cpp), scale and axes were measured on a phone.
 */
#include <linux/bits.h>
#include <linux/i2c.h>
#include <linux/iio/iio.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/unaligned.h>

#define HSCD_REG_WIA1		0x00	/* 0xdd */
#define HSCD_REG_WIA2		0x01	/* 0x40 */
#define HSCD_REG_14		0x14
#define HSCD_REG_15		0x15
#define HSCD_REG_POWER		0x16
#define HSCD_REG_CTRL		0x17
#define HSCD_REG_DATA		0x1e	/* X, Y, Z: s16 big endian */

#define HSCD_POWER_ON		0x40
#define HSCD_POWER_STANDBY	0xc0
#define HSCD_CTRL_IDLE		0x20
#define HSCD_CTRL_CONT		0x24

struct hscd_data {
	struct i2c_client *client;
	struct iio_mount_matrix orientation;
	struct mutex lock;	/* one data read at a time */
};

static const struct iio_mount_matrix *
hscd_get_mount_matrix(const struct iio_dev *indio_dev,
		      const struct iio_chan_spec *chan)
{
	struct hscd_data *data = iio_priv(indio_dev);

	return &data->orientation;
}

static const struct iio_chan_spec_ext_info hscd_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_DIR, hscd_get_mount_matrix),
	{ }
};

#define HSCD_CHANNEL(axis, idx) {					\
	.type = IIO_MAGN,						\
	.modified = 1,							\
	.channel2 = IIO_MOD_##axis,					\
	.address = idx,							\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),		\
	.ext_info = hscd_ext_info,					\
}

static const struct iio_chan_spec hscd_channels[] = {
	HSCD_CHANNEL(X, 0),
	HSCD_CHANNEL(Y, 1),
	HSCD_CHANNEL(Z, 2),
};

static int hscd_read_raw(struct iio_dev *indio_dev,
			 struct iio_chan_spec const *chan,
			 int *val, int *val2, long mask)
{
	struct hscd_data *data = iio_priv(indio_dev);
	u8 reg = HSCD_REG_DATA, buf[6];
	struct i2c_msg msgs[] = {
		{ .addr = data->client->addr, .len = 1, .buf = &reg },
		{ .addr = data->client->addr, .flags = I2C_M_RD,
		  .len = sizeof(buf), .buf = buf },
	};
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		/*
		 * Continuous mode: the registers always hold the last sample.
		 * One transfer, the PA Semi adapter has no SMBus block reads.
		 */
		mutex_lock(&data->lock);
		ret = i2c_transfer(data->client->adapter, msgs, ARRAY_SIZE(msgs));
		mutex_unlock(&data->lock);
		if (ret < 0)
			return ret;
		if (ret != ARRAY_SIZE(msgs))
			return -EIO;
		*val = (s16)get_unaligned_be16(&buf[2 * chan->address]);
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		/*
		 * About 0.1 uT (0.001 G) per count: 487 counts for Lubbock's
		 * 48.8 uT field. ponytail: measured, not from a datasheet.
		 */
		*val = 0;
		*val2 = 1000;
		return IIO_VAL_INT_PLUS_MICRO;
	default:
		return -EINVAL;
	}
}

static const struct iio_info hscd_info = {
	.read_raw = hscd_read_raw,
};

static int hscd_write(struct i2c_client *client, u8 reg, u8 val)
{
	return i2c_smbus_write_byte_data(client, reg, val);
}

static void hscd_standby(void *client)
{
	hscd_write(client, HSCD_REG_CTRL, HSCD_CTRL_IDLE);
	hscd_write(client, HSCD_REG_POWER, HSCD_POWER_STANDBY);
}

static int hscd_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct iio_dev *indio_dev;
	struct hscd_data *data;
	int id1, id2, ret;

	id1 = i2c_smbus_read_byte_data(client, HSCD_REG_WIA1);
	id2 = i2c_smbus_read_byte_data(client, HSCD_REG_WIA2);
	if (id1 < 0)
		return id1;
	if (id2 < 0)
		return id2;
	if (id1 != 0xdd && id2 != 0x40)
		return dev_err_probe(dev, -ENODEV, "unknown id %02x %02x\n",
				     id1, id2);

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	data->client = client;
	mutex_init(&data->lock);

	ret = iio_read_mount_matrix(dev, &data->orientation);
	if (ret)
		return ret;

	/* The AOP firmware's init and start sequence. */
	ret = hscd_write(client, HSCD_REG_POWER, HSCD_POWER_ON);
	if (!ret)
		ret = hscd_write(client, HSCD_REG_14, 0x07);
	if (!ret)
		ret = hscd_write(client, HSCD_REG_15, 0x04);
	if (!ret)
		ret = hscd_write(client, HSCD_REG_CTRL, HSCD_CTRL_CONT);
	if (ret)
		return dev_err_probe(dev, ret, "failed to start\n");

	ret = devm_add_action_or_reset(dev, hscd_standby, client);
	if (ret)
		return ret;

	indio_dev->name = "hscdtd602a";
	indio_dev->info = &hscd_info;
	indio_dev->channels = hscd_channels;
	indio_dev->num_channels = ARRAY_SIZE(hscd_channels);
	indio_dev->modes = INDIO_DIRECT_MODE;

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id hscd_of_match[] = {
	{ .compatible = "alps,hscdtd602a" },
	{ }
};
MODULE_DEVICE_TABLE(of, hscd_of_match);

static struct i2c_driver hscd_driver = {
	.driver = {
		.name = "hscdtd602a",
		.of_match_table = hscd_of_match,
	},
	.probe = hscd_probe,
};
module_i2c_driver(hscd_driver);

MODULE_DESCRIPTION("ALPS HSCDTD602A magnetometer");
MODULE_LICENSE("GPL");
