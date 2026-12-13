// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * CT720 ambient light sensors of the 2020 iPad Pro through the AOP firmware
 * (services "als", I2C 0x39, and "als2", I2C 0x29), in place of the direct
 * I2C driver ct720 while the AOP owns its I2C bus.
 *
 * The firmware reports (EPIC report 0xc4, 0x37 bytes) only when it has a
 * calibration (property 0xb, 0x91 bytes from syscfg CSCI on iPadOS) or in
 * test mode (property 0xd). Without calibration this driver uses test mode,
 * where the channels are the raw counts and the firmware's lux is 0, and
 * sets the gain itself (property 7, bit n = gain 2^n, test mode only).
 * The interval (property 0) sets the integration time, ATIME = 256 -
 * interval / 2.78 ms; 97.3 ms gives the 35 cycles of the direct driver.
 *
 * The IIO device keeps the direct driver's name ("ct720") and channels:
 * intensity C, R, G, B raw and in_illuminance_raw, the clear channel
 * normalised to gain 2048 and 256 cycles, with a writable scale (0.002 by
 * default, udev sets the measured one). With a calibration from the DT
 * ("apple,calibration") the firmware's lux is also in_illuminance_input.
 */
#include <linux/bits.h>
#include <linux/iio/iio.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/soc/apple/aop.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#define ALS_REPORT		0xc4
#define ALS_REPORT_LEN		0x37
#define ALS_REPORT_ID		0xec

#define ALS_PROP_GAIN		0x07	/* u32 bit mask, test mode only */
#define ALS_PROP_RAW_MODE	0x0a	/* u8 */
#define ALS_PROP_CALIBRATION	0x0b	/* 0x91 bytes, always answers 0xe00002bc */
#define ALS_PROP_TEST_MODE	0x0d	/* u8 */
#define ALS_PROP_NAME		0x0f

#define ALS_CAL_LEN		0x91
#define ALS_CYCLE_NS		2780000
#define ALS_CYCLES		35
#define ALS_INTERVAL_US		(ALS_CYCLES * ALS_CYCLE_NS / 1000)
#define ALS_GAIN_MAX		9	/* 2^9 = 512, the firmware's largest */
#define ALS_GAIN_REF		11	/* in_illuminance_raw is at gain 2^11 */

enum { ALS_C, ALS_R, ALS_G, ALS_B, ALS_LUX };

struct aop_als {
	struct device *dev;
	struct apple_aop_service *svc;
	struct apple_aop_stream stream;
	struct work_struct gain_work;
	struct mutex lock;	/* sample */
	bool calibrated;
	int scale_micro;

	/* last report */
	u32 ch[4];
	u32 gain;		/* the factor, 1..512 */
	u32 integ_us;
	u32 lux_milli;
	bool valid;

	u8 gain_idx;		/* what is asked for in test mode */
};

#define ALS_CHANNEL(idx, mod) {					\
	.type = IIO_INTENSITY,					\
	.modified = 1,						\
	.channel2 = mod,					\
	.address = idx,						\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),		\
}

static const struct iio_chan_spec aop_als_channels[] = {
	ALS_CHANNEL(ALS_C, IIO_MOD_LIGHT_CLEAR),
	ALS_CHANNEL(ALS_R, IIO_MOD_LIGHT_RED),
	ALS_CHANNEL(ALS_G, IIO_MOD_LIGHT_GREEN),
	ALS_CHANNEL(ALS_B, IIO_MOD_LIGHT_BLUE),
	{
		.type = IIO_LIGHT,
		.address = ALS_LUX,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_SCALE),
	},
};

static const struct iio_chan_spec aop_als_channels_cal[] = {
	ALS_CHANNEL(ALS_C, IIO_MOD_LIGHT_CLEAR),
	ALS_CHANNEL(ALS_R, IIO_MOD_LIGHT_RED),
	ALS_CHANNEL(ALS_G, IIO_MOD_LIGHT_GREEN),
	ALS_CHANNEL(ALS_B, IIO_MOD_LIGHT_BLUE),
	{
		.type = IIO_LIGHT,
		.address = ALS_LUX,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_SCALE) |
				      BIT(IIO_CHAN_INFO_PROCESSED),
	},
};

static int aop_als_set_u8(struct aop_als *als, u32 key, u8 val)
{
	return apple_aop_set_prop(als->svc, key, &val, 1, NULL);
}

static int aop_als_prepare(struct apple_aop_stream *st)
{
	struct aop_als *als = st->priv;
	int ret;

	if (als->calibrated)
		/* calibrated reports, but with the raw counts in the channels */
		return aop_als_set_u8(als, ALS_PROP_RAW_MODE, 1);

	ret = aop_als_set_u8(als, ALS_PROP_TEST_MODE, 1);
	if (ret)
		return ret;
	/* test mode has just set the reference gain; ask for ours */
	return apple_aop_set_prop_u32(als->svc, ALS_PROP_GAIN, BIT(als->gain_idx));
}

/* Keeps the clear channel between 400 and 40000, as the direct driver. */
static void aop_als_gain_work(struct work_struct *work)
{
	struct aop_als *als = container_of(work, struct aop_als, gain_work);
	u8 idx;

	mutex_lock(&als->lock);
	idx = als->gain_idx;
	if (als->gain != BIT(idx)) {
		/* the last change has not reached the reports yet */
		mutex_unlock(&als->lock);
		return;
	}
	if (als->ch[ALS_C] > 40000 && idx > 0)
		idx = idx > 2 ? idx - 2 : 0;
	else if (als->ch[ALS_C] < 400 && idx < ALS_GAIN_MAX)
		idx = min(idx + 2, ALS_GAIN_MAX);
	mutex_unlock(&als->lock);

	if (idx != als->gain_idx &&
	    !apple_aop_set_prop_u32(als->svc, ALS_PROP_GAIN, BIT(idx))) {
		mutex_lock(&als->lock);
		als->gain_idx = idx;
		mutex_unlock(&als->lock);
	}
}

static void aop_als_report(void *priv, u16 type, const void *data, size_t len)
{
	struct aop_als *als = priv;
	const u8 *p = data;
	u32 lux;

	if (type != ALS_REPORT || len < ALS_REPORT_LEN || p[0] != ALS_REPORT_ID)
		return;

	mutex_lock(&als->lock);
	als->ch[ALS_R] = get_unaligned_le32(p + 0x0d);
	als->ch[ALS_G] = get_unaligned_le32(p + 0x11);
	als->ch[ALS_B] = get_unaligned_le32(p + 0x15);
	als->ch[ALS_C] = get_unaligned_le32(p + 0x19);
	lux = get_unaligned_le32(p + 0x1d);	/* f32, 0..150000 */
	als->gain = get_unaligned_le16(p + 0x29);
	als->integ_us = get_unaligned_le32(p + 0x2f);
	als->valid = true;
	/* f32 to milli-lux without floating point: only 0 <= lux <= 150000 */
	if (lux & BIT(31) || ((lux >> 23) & 0xff) < 127) {
		als->lux_milli = 0;
	} else {
		int e = ((lux >> 23) & 0xff) - 127;
		u64 m = (lux & GENMASK(22, 0)) | BIT(23);

		als->lux_milli = e > 17 ? 150000000 :
				 (u32)((m * 1000) >> (23 - e));
	}
	mutex_unlock(&als->lock);

	apple_aop_stream_sample(&als->stream);
	if (!als->calibrated)
		schedule_work(&als->gain_work);
}

static int aop_als_read_raw(struct iio_dev *indio_dev,
			    struct iio_chan_spec const *chan,
			    int *val, int *val2, long mask)
{
	struct aop_als *als = iio_priv(indio_dev);
	u64 v;
	int ret;

	if (mask == IIO_CHAN_INFO_SCALE) {
		*val = als->scale_micro / 1000000;
		*val2 = als->scale_micro % 1000000;
		return IIO_VAL_INT_PLUS_MICRO;
	}
	if (mask != IIO_CHAN_INFO_RAW && mask != IIO_CHAN_INFO_PROCESSED)
		return -EINVAL;

	ret = apple_aop_stream_use(&als->stream);
	if (ret)
		return ret;

	mutex_lock(&als->lock);
	if (!als->valid) {
		ret = -ENODATA;
	} else if (mask == IIO_CHAN_INFO_PROCESSED) {
		*val = als->lux_milli / 1000;
		*val2 = (als->lux_milli % 1000) * 1000;
		ret = IIO_VAL_INT_PLUS_MICRO;
	} else if (chan->address == ALS_LUX) {
		/* clear counts at gain 2^11 and 256 cycles, as ct720 reports */
		v = (u64)als->ch[ALS_C] << ALS_GAIN_REF;
		v = div64_u64(v * 256 * ALS_CYCLE_NS,
			      (u64)max(als->gain, 1U) * max(als->integ_us, 1U) * 1000);
		*val = min_t(u64, v, INT_MAX);
		ret = IIO_VAL_INT;
	} else {
		*val = min_t(u32, als->ch[chan->address], INT_MAX);
		ret = IIO_VAL_INT;
	}
	mutex_unlock(&als->lock);
	return ret;
}

static int aop_als_write_raw(struct iio_dev *indio_dev,
			     struct iio_chan_spec const *chan,
			     int val, int val2, long mask)
{
	struct aop_als *als = iio_priv(indio_dev);

	if (mask != IIO_CHAN_INFO_SCALE || chan->type != IIO_LIGHT)
		return -EINVAL;
	als->scale_micro = val * 1000000 + val2;
	return 0;
}

static int aop_als_write_raw_get_fmt(struct iio_dev *indio_dev,
				     struct iio_chan_spec const *chan, long mask)
{
	return IIO_VAL_INT_PLUS_MICRO;
}

static const struct iio_info aop_als_info = {
	.read_raw = aop_als_read_raw,
	.write_raw = aop_als_write_raw,
	.write_raw_get_fmt = aop_als_write_raw_get_fmt,
};

static void aop_als_detach(void *data)
{
	struct aop_als *als = data;

	apple_aop_set_report_handler(als->svc, NULL, NULL);
	cancel_work_sync(&als->gain_work);
}

static int aop_als_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct iio_dev *indio_dev;
	const char *name;
	struct aop_als *als;
	u8 cal[ALS_CAL_LEN];
	char sensor[16] = "";
	size_t len = sizeof(sensor) - 1;
	u32 rc;
	int ret;

	ret = device_property_read_string(dev, "apple,services", &name);
	if (ret)
		return dev_err_probe(dev, ret, "no apple,services\n");

	indio_dev = devm_iio_device_alloc(dev, sizeof(*als));
	if (!indio_dev)
		return -ENOMEM;
	als = iio_priv(indio_dev);
	als->dev = dev;
	mutex_init(&als->lock);
	INIT_WORK(&als->gain_work, aop_als_gain_work);
	als->scale_micro = 2000;	/* as ct720; udev sets the measured one */
	als->gain_idx = 6;

	als->svc = apple_aop_get_service(dev, name);
	if (IS_ERR(als->svc))
		return dev_err_probe(dev, PTR_ERR(als->svc), "no AOP service %s\n", name);

	if (!apple_aop_get_prop(als->svc, ALS_PROP_NAME, sensor, &len))
		dev_dbg(dev, "%s: sensor %.*s\n", name, (int)len, sensor);

	if (device_property_read_u8_array(dev, "apple,calibration", cal, sizeof(cal)) == 0 &&
	    device_property_count_u8(dev, "apple,calibration") == ALS_CAL_LEN) {
		/* the firmware answers 0xe00002bc whether it took it or not */
		ret = apple_aop_set_prop(als->svc, ALS_PROP_CALIBRATION, cal, sizeof(cal), &rc);
		als->calibrated = !ret && cal[0x17] == 4;
		dev_info(dev, "%s: calibration %s\n", name,
			 als->calibrated ? "sent" : "not usable, test mode");
	}

	als->stream.svc = als->svc;
	als->stream.interval_us = ALS_INTERVAL_US;
	als->stream.idle_ms = 5000;
	als->stream.prepare = aop_als_prepare;
	als->stream.priv = als;
	ret = devm_apple_aop_stream_init(dev, &als->stream);
	if (ret)
		return ret;

	apple_aop_set_report_handler(als->svc, aop_als_report, als);
	ret = devm_add_action_or_reset(dev, aop_als_detach, als);
	if (ret)
		return ret;

	indio_dev->name = "ct720";
	indio_dev->info = &aop_als_info;
	if (als->calibrated) {
		indio_dev->channels = aop_als_channels_cal;
		indio_dev->num_channels = ARRAY_SIZE(aop_als_channels_cal);
	} else {
		indio_dev->channels = aop_als_channels;
		indio_dev->num_channels = ARRAY_SIZE(aop_als_channels);
	}
	indio_dev->modes = INDIO_DIRECT_MODE;
	platform_set_drvdata(pdev, als);

	return devm_iio_device_register(dev, indio_dev);
}

static int aop_als_suspend(struct device *dev)
{
	struct aop_als *als = dev_get_drvdata(dev);

	apple_aop_stream_stop(&als->stream);
	cancel_work_sync(&als->gain_work);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(aop_als_pm, aop_als_suspend, NULL);

static const struct of_device_id aop_als_of_match[] = {
	{ .compatible = "apple,aop-als" },
	{ }
};
MODULE_DEVICE_TABLE(of, aop_als_of_match);

static struct platform_driver aop_als_driver = {
	.driver = {
		.name = "apple-aop-als",
		.of_match_table = aop_als_of_match,
		.pm = pm_sleep_ptr(&aop_als_pm),
	},
	.probe = aop_als_probe,
};
module_platform_driver(aop_als_driver);

MODULE_DESCRIPTION("Apple AOP ambient light sensor (CT720)");
MODULE_LICENSE("Dual MIT/GPL");
