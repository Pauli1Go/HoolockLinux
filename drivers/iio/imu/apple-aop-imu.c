// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * BMI282 accelerometer and gyroscope of the 2020 iPad Pro through the AOP
 * firmware (services "accel", endpoint 0x21, and "gyro", 0x22), in place of
 * the direct SPI driver bmi282 while the AOP owns its SPI bus.
 *
 * Both services report as EPIC reports (0xc2 accel, 0xc1 gyro) of 22 bytes:
 * {le16 sequence; le32 flags; s32 x, y, z; s32 temperature}, all Q16.16:
 * g, degrees per second and degrees Celsius (0x7fffffff: none). The axes
 * are the chip's: the firmware's default rotation is the identity and iOS
 * sends no other, so the mount matrix stays what it is for the direct
 * driver (udev, or "mount-matrix" in the DT).
 *
 * Properties (set, u32): 0x00 report interval in us (0 stops), 0x16 batch
 * interval, 0x5c raw interval (0: off), 0x0d output mode (0: scaled).
 * The firmware takes 20000, 10000, 5000, 2500 and 1250 us.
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

#define IMU_REPORT_GYRO		0xc1
#define IMU_REPORT_ACCEL	0xc2
#define IMU_REPORT_LEN		22
#define IMU_TEMP_NONE		0x7fffffff

#define IMU_PROP_OUTPUT_MODE	0x0d
#define IMU_PROP_RAW_INTERVAL	0x5c
#define IMU_INTERVAL_US		10000

enum { IMU_ACCEL, IMU_GYRO, IMU_NUM };

struct aop_imu;

struct aop_imu_sensor {
	struct aop_imu *imu;
	struct apple_aop_service *svc;
	struct apple_aop_stream stream;
	u16 report;
	s32 val[3];
	s32 temp;
	bool valid;
};

struct aop_imu {
	struct iio_mount_matrix orientation;
	struct mutex lock;	/* samples */
	struct aop_imu_sensor s[IMU_NUM];
};

static const struct iio_mount_matrix *
aop_imu_get_mount_matrix(const struct iio_dev *indio_dev,
			 const struct iio_chan_spec *chan)
{
	struct aop_imu *imu = iio_priv(indio_dev);

	return &imu->orientation;
}

static const struct iio_chan_spec_ext_info aop_imu_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_DIR, aop_imu_get_mount_matrix),
	{ }
};

#define IMU_CHANNEL(_type, _axis, _sensor, _idx) {			\
	.type = _type,							\
	.modified = 1,							\
	.channel2 = IIO_MOD_##_axis,					\
	.channel = _sensor,						\
	.address = _idx,						\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),		\
	.ext_info = aop_imu_ext_info,					\
}

/* same channels as bmi282, and the temperature */
static const struct iio_chan_spec aop_imu_channels[] = {
	IMU_CHANNEL(IIO_ACCEL, X, IMU_ACCEL, 0),
	IMU_CHANNEL(IIO_ACCEL, Y, IMU_ACCEL, 1),
	IMU_CHANNEL(IIO_ACCEL, Z, IMU_ACCEL, 2),
	IMU_CHANNEL(IIO_ANGL_VEL, X, IMU_GYRO, 0),
	IMU_CHANNEL(IIO_ANGL_VEL, Y, IMU_GYRO, 1),
	IMU_CHANNEL(IIO_ANGL_VEL, Z, IMU_GYRO, 2),
	{
		.type = IIO_TEMP,
		.channel = IMU_ACCEL,
		.address = 3,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_SCALE),
	},
};

static int aop_imu_prepare(struct apple_aop_stream *st)
{
	struct aop_imu_sensor *s = st->priv;

	return apple_aop_set_prop_u32(s->svc, IMU_PROP_OUTPUT_MODE, 0) ?:
	       apple_aop_set_prop_u32(s->svc, IMU_PROP_RAW_INTERVAL, 0);
}

static void aop_imu_report(void *priv, u16 type, const void *data, size_t len)
{
	struct aop_imu_sensor *s = priv;
	const u8 *p = data;

	if (type != s->report || len < IMU_REPORT_LEN)
		return;

	mutex_lock(&s->imu->lock);
	s->val[0] = get_unaligned_le32(p + 6);
	s->val[1] = get_unaligned_le32(p + 10);
	s->val[2] = get_unaligned_le32(p + 14);
	s->temp = get_unaligned_le32(p + 18);
	s->valid = true;
	mutex_unlock(&s->imu->lock);

	apple_aop_stream_sample(&s->stream);
}

static int aop_imu_read_raw(struct iio_dev *indio_dev,
			    struct iio_chan_spec const *chan,
			    int *val, int *val2, long mask)
{
	struct aop_imu *imu = iio_priv(indio_dev);
	struct aop_imu_sensor *s = &imu->s[chan->channel];
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		ret = apple_aop_stream_use(&s->stream);
		if (ret)
			return ret;
		mutex_lock(&imu->lock);
		if (!s->valid || (chan->type == IIO_TEMP && s->temp == IMU_TEMP_NONE))
			ret = -ENODATA;
		else
			*val = chan->type == IIO_TEMP ? s->temp : s->val[chan->address];
		mutex_unlock(&imu->lock);
		return ret ?: IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		switch (chan->type) {
		case IIO_ACCEL:		/* g / 65536 in m/s^2 */
			*val = 0;
			*val2 = 149637;
			return IIO_VAL_INT_PLUS_NANO;
		case IIO_ANGL_VEL:	/* dps / 65536 in rad/s, pi = 355/113 */
			*val = 355;
			*val2 = 113 * 180 * 65536;
			return IIO_VAL_FRACTIONAL;
		case IIO_TEMP:		/* degC / 65536 in millidegC */
			*val = 1000;
			*val2 = 65536;
			return IIO_VAL_FRACTIONAL;
		default:
			return -EINVAL;
		}
	}
	return -EINVAL;
}

static const struct iio_info aop_imu_info = {
	.read_raw = aop_imu_read_raw,
};

static void aop_imu_detach(void *data)
{
	struct aop_imu_sensor *s = data;

	apple_aop_set_report_handler(s->svc, NULL, NULL);
}

static int aop_imu_init_sensor(struct device *dev, struct aop_imu *imu, int i,
			       const char *name, u16 report)
{
	struct aop_imu_sensor *s = &imu->s[i];
	int ret;

	s->imu = imu;
	s->report = report;
	s->svc = apple_aop_get_service(dev, name);
	if (IS_ERR(s->svc))
		return dev_err_probe(dev, PTR_ERR(s->svc), "no AOP service %s\n", name);

	s->stream.svc = s->svc;
	s->stream.interval_us = IMU_INTERVAL_US;
	s->stream.batch_us = IMU_INTERVAL_US;
	s->stream.prepare = aop_imu_prepare;
	s->stream.priv = s;
	ret = devm_apple_aop_stream_init(dev, &s->stream);
	if (ret)
		return ret;

	apple_aop_set_report_handler(s->svc, aop_imu_report, s);
	return devm_add_action_or_reset(dev, aop_imu_detach, s);
}

static int aop_imu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct iio_dev *indio_dev;
	struct aop_imu *imu;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*imu));
	if (!indio_dev)
		return -ENOMEM;
	imu = iio_priv(indio_dev);
	mutex_init(&imu->lock);

	ret = iio_read_mount_matrix(dev, &imu->orientation);
	if (ret)
		return ret;

	ret = aop_imu_init_sensor(dev, imu, IMU_ACCEL, "accel", IMU_REPORT_ACCEL);
	if (ret)
		return ret;
	ret = aop_imu_init_sensor(dev, imu, IMU_GYRO, "gyro", IMU_REPORT_GYRO);
	if (ret)
		return ret;

	/* the name of the direct driver, for udev and iio-sensor-proxy */
	indio_dev->name = "bmi282";
	indio_dev->info = &aop_imu_info;
	indio_dev->channels = aop_imu_channels;
	indio_dev->num_channels = ARRAY_SIZE(aop_imu_channels);
	indio_dev->modes = INDIO_DIRECT_MODE;
	platform_set_drvdata(pdev, imu);

	return devm_iio_device_register(dev, indio_dev);
}

static int aop_imu_suspend(struct device *dev)
{
	struct aop_imu *imu = dev_get_drvdata(dev);
	int i;

	for (i = 0; i < IMU_NUM; i++)
		apple_aop_stream_stop(&imu->s[i].stream);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(aop_imu_pm, aop_imu_suspend, NULL);

static const struct of_device_id aop_imu_of_match[] = {
	{ .compatible = "apple,aop-imu" },
	{ }
};
MODULE_DEVICE_TABLE(of, aop_imu_of_match);

static struct platform_driver aop_imu_driver = {
	.driver = {
		.name = "apple-aop-imu",
		.of_match_table = aop_imu_of_match,
		.pm = pm_sleep_ptr(&aop_imu_pm),
	},
	.probe = aop_imu_probe,
};
module_platform_driver(aop_imu_driver);

MODULE_DESCRIPTION("Apple AOP accelerometer and gyroscope (BMI282)");
MODULE_LICENSE("Dual MIT/GPL");
