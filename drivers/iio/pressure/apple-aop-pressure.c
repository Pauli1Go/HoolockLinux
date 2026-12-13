// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * BMP284 barometer of the 2020 iPad Pro through the AOP firmware (service
 * "pressure", endpoint 0x24). The chip sits on the AOP SPI bus, for which
 * Linux had no BMP284 driver, so there was no barometer here before.
 *
 * Reports: EPIC report 0xc4 of 10 bytes {le16 sequence; s32 pressure;
 * s32 temperature}, Q16.16. The firmware computes the BMP28x compensation
 * itself and reports (P - offset) / 1000, which is taken to be kPa with
 * the offset (syscfg SPPO on iOS, not sent here) at 0; the temperature is
 * taken to be degrees Celsius. Both units still need a measurement.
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

#define PRESSURE_REPORT		0xc4
#define PRESSURE_REPORT_LEN	10
#define PRESSURE_INTERVAL_US	100000

struct aop_pressure {
	struct apple_aop_service *svc;
	struct apple_aop_stream stream;
	struct mutex lock;	/* sample */
	s32 pressure;
	s32 temp;
	bool valid;
};

static const struct iio_chan_spec aop_pressure_channels[] = {
	{
		.type = IIO_PRESSURE,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_SCALE),
	}, {
		.type = IIO_TEMP,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_SCALE),
	},
};

static void aop_pressure_report(void *priv, u16 type, const void *data, size_t len)
{
	struct aop_pressure *b = priv;
	const u8 *p = data;

	if (type != PRESSURE_REPORT || len < PRESSURE_REPORT_LEN)
		return;

	mutex_lock(&b->lock);
	b->pressure = get_unaligned_le32(p + 2);
	b->temp = get_unaligned_le32(p + 6);
	b->valid = true;
	mutex_unlock(&b->lock);

	apple_aop_stream_sample(&b->stream);
}

static int aop_pressure_read_raw(struct iio_dev *indio_dev,
				 struct iio_chan_spec const *chan,
				 int *val, int *val2, long mask)
{
	struct aop_pressure *b = iio_priv(indio_dev);
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		ret = apple_aop_stream_use(&b->stream);
		if (ret)
			return ret;
		mutex_lock(&b->lock);
		if (b->valid)
			*val = chan->type == IIO_PRESSURE ? b->pressure : b->temp;
		else
			ret = -ENODATA;
		mutex_unlock(&b->lock);
		return ret ?: IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		if (chan->type == IIO_PRESSURE) {	/* kPa / 65536 */
			*val = 1;
			*val2 = 16;
			return IIO_VAL_FRACTIONAL_LOG2;
		}
		*val = 1000;				/* degC / 65536 in mdegC */
		*val2 = 16;
		return IIO_VAL_FRACTIONAL_LOG2;
	}
	return -EINVAL;
}

static const struct iio_info aop_pressure_info = {
	.read_raw = aop_pressure_read_raw,
};

static void aop_pressure_detach(void *data)
{
	struct aop_pressure *b = data;

	apple_aop_set_report_handler(b->svc, NULL, NULL);
}

static int aop_pressure_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct iio_dev *indio_dev;
	struct aop_pressure *b;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*b));
	if (!indio_dev)
		return -ENOMEM;
	b = iio_priv(indio_dev);
	mutex_init(&b->lock);

	b->svc = apple_aop_get_service(dev, "pressure");
	if (IS_ERR(b->svc))
		return dev_err_probe(dev, PTR_ERR(b->svc), "no AOP service pressure\n");

	b->stream.svc = b->svc;
	b->stream.interval_us = PRESSURE_INTERVAL_US;
	ret = devm_apple_aop_stream_init(dev, &b->stream);
	if (ret)
		return ret;

	apple_aop_set_report_handler(b->svc, aop_pressure_report, b);
	ret = devm_add_action_or_reset(dev, aop_pressure_detach, b);
	if (ret)
		return ret;

	indio_dev->name = "bmp284";
	indio_dev->info = &aop_pressure_info;
	indio_dev->channels = aop_pressure_channels;
	indio_dev->num_channels = ARRAY_SIZE(aop_pressure_channels);
	indio_dev->modes = INDIO_DIRECT_MODE;
	platform_set_drvdata(pdev, b);

	return devm_iio_device_register(dev, indio_dev);
}

static int aop_pressure_suspend(struct device *dev)
{
	struct aop_pressure *b = dev_get_drvdata(dev);

	apple_aop_stream_stop(&b->stream);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(aop_pressure_pm, aop_pressure_suspend, NULL);

static const struct of_device_id aop_pressure_of_match[] = {
	{ .compatible = "apple,aop-pressure" },
	{ }
};
MODULE_DEVICE_TABLE(of, aop_pressure_of_match);

static struct platform_driver aop_pressure_driver = {
	.driver = {
		.name = "apple-aop-pressure",
		.of_match_table = aop_pressure_of_match,
		.pm = pm_sleep_ptr(&aop_pressure_pm),
	},
	.probe = aop_pressure_probe,
};
module_platform_driver(aop_pressure_driver);

MODULE_DESCRIPTION("Apple AOP barometer (BMP284)");
MODULE_LICENSE("Dual MIT/GPL");
