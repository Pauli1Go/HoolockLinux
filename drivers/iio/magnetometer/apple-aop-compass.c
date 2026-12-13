// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * HSCDTD602A magnetometer of the 2020 iPad Pro through the AOP firmware
 * (service "compass", endpoint 0x23). The direct driver hscdtd602a is I2C
 * only, while on the iPad the chip sits on the AOP SPI bus, so Linux had
 * no compass here before.
 *
 * Reports: EPIC report 0xc3 of 22 bytes {le16 sequence; le32 flags;
 * s32 x, y, z (Q16.16); u32 status}. The firmware subtracts a hard-iron
 * offset (property 0xd7) and rotates by a matrix (property 0x18) before it
 * reports; neither is set here, so the values are uncalibrated. The unit
 * is taken to be microtesla, and the firmware's default matrix to be the
 * identity: both still need a measurement.
 */
#include <linux/bits.h>
#include <linux/iio/iio.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/soc/apple/aop.h>
#include <linux/unaligned.h>

#define COMPASS_REPORT		0xc3
#define COMPASS_REPORT_LEN	22
#define COMPASS_INTERVAL_US	20000

struct aop_compass {
	struct apple_aop_service *svc;
	struct apple_aop_stream stream;
	struct iio_mount_matrix orientation;
	struct mutex lock;	/* sample */
	s32 val[3];
	u32 status;
	bool valid;
};

static const struct iio_mount_matrix *
aop_compass_get_mount_matrix(const struct iio_dev *indio_dev,
			     const struct iio_chan_spec *chan)
{
	struct aop_compass *c = iio_priv(indio_dev);

	return &c->orientation;
}

static const struct iio_chan_spec_ext_info aop_compass_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_DIR, aop_compass_get_mount_matrix),
	{ }
};

#define COMPASS_CHANNEL(axis, idx) {					\
	.type = IIO_MAGN,						\
	.modified = 1,							\
	.channel2 = IIO_MOD_##axis,					\
	.address = idx,							\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),		\
	.ext_info = aop_compass_ext_info,				\
}

static const struct iio_chan_spec aop_compass_channels[] = {
	COMPASS_CHANNEL(X, 0),
	COMPASS_CHANNEL(Y, 1),
	COMPASS_CHANNEL(Z, 2),
};

static void aop_compass_report(void *priv, u16 type, const void *data, size_t len)
{
	struct aop_compass *c = priv;
	const u8 *p = data;

	if (type != COMPASS_REPORT || len < COMPASS_REPORT_LEN)
		return;

	mutex_lock(&c->lock);
	c->val[0] = get_unaligned_le32(p + 6);
	c->val[1] = get_unaligned_le32(p + 10);
	c->val[2] = get_unaligned_le32(p + 14);
	c->status = get_unaligned_le32(p + 18);
	c->valid = true;
	mutex_unlock(&c->lock);

	apple_aop_stream_sample(&c->stream);
}

static int aop_compass_read_raw(struct iio_dev *indio_dev,
				struct iio_chan_spec const *chan,
				int *val, int *val2, long mask)
{
	struct aop_compass *c = iio_priv(indio_dev);
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		ret = apple_aop_stream_use(&c->stream);
		if (ret)
			return ret;
		mutex_lock(&c->lock);
		if (c->valid)
			*val = c->val[chan->address];
		else
			ret = -ENODATA;
		mutex_unlock(&c->lock);
		return ret ?: IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		/* uT / 65536 in gauss (1 uT = 0.01 G) */
		*val = 1;
		*val2 = 6553600;
		return IIO_VAL_FRACTIONAL;
	}
	return -EINVAL;
}

static const struct iio_info aop_compass_info = {
	.read_raw = aop_compass_read_raw,
};

static void aop_compass_detach(void *data)
{
	struct aop_compass *c = data;

	apple_aop_set_report_handler(c->svc, NULL, NULL);
}

static int aop_compass_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct iio_dev *indio_dev;
	struct aop_compass *c;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*c));
	if (!indio_dev)
		return -ENOMEM;
	c = iio_priv(indio_dev);
	mutex_init(&c->lock);

	ret = iio_read_mount_matrix(dev, &c->orientation);
	if (ret)
		return ret;

	c->svc = apple_aop_get_service(dev, "compass");
	if (IS_ERR(c->svc))
		return dev_err_probe(dev, PTR_ERR(c->svc), "no AOP service compass\n");

	c->stream.svc = c->svc;
	c->stream.interval_us = COMPASS_INTERVAL_US;
	ret = devm_apple_aop_stream_init(dev, &c->stream);
	if (ret)
		return ret;

	apple_aop_set_report_handler(c->svc, aop_compass_report, c);
	ret = devm_add_action_or_reset(dev, aop_compass_detach, c);
	if (ret)
		return ret;

	indio_dev->name = "hscdtd602a";
	indio_dev->info = &aop_compass_info;
	indio_dev->channels = aop_compass_channels;
	indio_dev->num_channels = ARRAY_SIZE(aop_compass_channels);
	indio_dev->modes = INDIO_DIRECT_MODE;
	platform_set_drvdata(pdev, c);

	return devm_iio_device_register(dev, indio_dev);
}

static int aop_compass_suspend(struct device *dev)
{
	struct aop_compass *c = dev_get_drvdata(dev);

	apple_aop_stream_stop(&c->stream);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(aop_compass_pm, aop_compass_suspend, NULL);

static const struct of_device_id aop_compass_of_match[] = {
	{ .compatible = "apple,aop-compass" },
	{ }
};
MODULE_DEVICE_TABLE(of, aop_compass_of_match);

static struct platform_driver aop_compass_driver = {
	.driver = {
		.name = "apple-aop-compass",
		.of_match_table = aop_compass_of_match,
		.pm = pm_sleep_ptr(&aop_compass_pm),
	},
	.probe = aop_compass_probe,
};
module_platform_driver(aop_compass_driver);

MODULE_DESCRIPTION("Apple AOP magnetometer (HSCDTD602A)");
MODULE_LICENSE("Dual MIT/GPL");
