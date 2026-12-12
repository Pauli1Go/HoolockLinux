// SPDX-License-Identifier: GPL-2.0
/*
 * Bosch BMI282, Apple's variant of the BMI262 accelerometer and gyroscope,
 * on the AOP SPI bus of the iPhone XS. No public datasheet: the start
 * sequence is the AOP firmware's (BMI262.cpp); the data layout and scales
 * were measured: 1024 counts per g (flat, upright and on its side) and about
 * 16.4 counts per dps (a quarter turn). Register 0x1d drifts by thousands of
 * counts at rest and is not exported.
 */
#include <linux/bits.h>
#include <linux/iio/iio.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/spi/spi.h>

#define BMI282_REG_ID		0x00	/* 0xe4 */
#define BMI282_REG_ENABLE	0x17	/* 0x10 accel, 0x20 gyro */
#define BMI282_REG_ACCEL	0x1f	/* X, Y, Z, s16 LE */
#define BMI282_REG_GYRO		0x25	/* X, Y, Z, s16 LE */

#define BMI282_READ		BIT(7)

/* The firmware's writes, in its order. */
static const u8 bmi282_init[][2] = {
	{ 0x11, 0x10 }, { 0x18, 0x03 }, { 0x1a, 0x02 }, { 0x1b, 0x08 },
	{ 0x14, 0x07 }, { 0x16, 0x44 }, { BMI282_REG_ENABLE, 0x30 },
};

struct bmi282_data {
	struct spi_device *spi;
	struct iio_mount_matrix orientation;
	s16 last[8];	/* last good sample, by register */
	unsigned long stamp[8];	/* and when it was read */
	u8 have;
};

static const struct iio_mount_matrix *
bmi282_get_mount_matrix(const struct iio_dev *indio_dev,
			const struct iio_chan_spec *chan)
{
	struct bmi282_data *data = iio_priv(indio_dev);

	return &data->orientation;
}

static const struct iio_chan_spec_ext_info bmi282_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_DIR, bmi282_get_mount_matrix),
	{ }
};

#define BMI282_CHANNEL(_type, _axis, _reg) {				\
	.type = _type,							\
	.modified = 1,							\
	.channel2 = IIO_MOD_##_axis,					\
	.address = _reg,						\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),		\
	.ext_info = bmi282_ext_info,					\
}

static const struct iio_chan_spec bmi282_channels[] = {
	BMI282_CHANNEL(IIO_ACCEL, X, BMI282_REG_ACCEL),
	BMI282_CHANNEL(IIO_ACCEL, Y, BMI282_REG_ACCEL + 2),
	BMI282_CHANNEL(IIO_ACCEL, Z, BMI282_REG_ACCEL + 4),
	BMI282_CHANNEL(IIO_ANGL_VEL, X, BMI282_REG_GYRO),
	BMI282_CHANNEL(IIO_ANGL_VEL, Y, BMI282_REG_GYRO + 2),
	BMI282_CHANNEL(IIO_ANGL_VEL, Z, BMI282_REG_GYRO + 4),
};

static int bmi282_read_raw(struct iio_dev *indio_dev,
			   struct iio_chan_spec const *chan,
			   int *val, int *val2, long mask)
{
	struct bmi282_data *data = iio_priv(indio_dev);
	u8 reg = BMI282_READ | chan->address;
	__le16 raw;
	int ret, i;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		/*
		 * The bus loses a transfer now and then. An error here reaches
		 * iio-sensor-proxy as a missing axis and turns the screen, so
		 * try again and then fall back on the last good sample, if it
		 * is recent: a bus that stays dead must still show as an error.
		 */
		i = (chan->address >> 1) & 7;
		ret = spi_write_then_read(data->spi, &reg, 1, &raw, 2);
		if (ret)
			ret = spi_write_then_read(data->spi, &reg, 1, &raw, 2);
		if (ret) {
			if (!(READ_ONCE(data->have) & BIT(i)) ||
			    time_after(jiffies, READ_ONCE(data->stamp[i]) + 3 * HZ))
				return ret;
			*val = READ_ONCE(data->last[i]);
			return IIO_VAL_INT;
		}
		*val = (s16)le16_to_cpu(raw);
		WRITE_ONCE(data->last[i], *val);
		WRITE_ONCE(data->stamp[i], jiffies);
		data->have |= BIT(i);
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		*val = 0;
		if (chan->type == IIO_ACCEL) {	/* g / 1024 in m/s^2 */
			*val2 = 9577;
			return IIO_VAL_INT_PLUS_MICRO;
		}
		*val2 = 1065264;	/* 2000 dps / 32768 in rad/s */
		return IIO_VAL_INT_PLUS_NANO;
	}
	return -EINVAL;
}

static const struct iio_info bmi282_info = {
	.read_raw = bmi282_read_raw,
};

static void bmi282_disable(void *spi)
{
	u8 buf[] = { BMI282_REG_ENABLE, 0 };

	spi_write(spi, buf, sizeof(buf));
}

static int bmi282_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct iio_dev *indio_dev;
	struct bmi282_data *data;
	u8 reg = BMI282_READ | BMI282_REG_ID, id[2];
	int i, ret;

	/* The firmware throws away one read first. */
	spi_write_then_read(spi, &reg, 1, id, 2);
	ret = spi_write_then_read(spi, &reg, 1, id, 2);
	if (ret)
		return ret;
	if (id[0] != 0xe4 || (id[1] & 0xfb) != 0x08)
		return dev_err_probe(dev, -ENODEV, "unknown id %02x %02x\n",
				     id[0], id[1]);

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	data->spi = spi;

	ret = iio_read_mount_matrix(dev, &data->orientation);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(bmi282_init); i++) {
		ret = spi_write(spi, bmi282_init[i], 2);
		if (ret)
			return dev_err_probe(dev, ret, "failed to start\n");
	}
	ret = devm_add_action_or_reset(dev, bmi282_disable, spi);
	if (ret)
		return ret;

	indio_dev->name = id[1] == 0x08 ? "bmi262" : "bmi282";
	indio_dev->info = &bmi282_info;
	indio_dev->channels = bmi282_channels;
	indio_dev->num_channels = ARRAY_SIZE(bmi282_channels);
	indio_dev->modes = INDIO_DIRECT_MODE;

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id bmi282_of_match[] = {
	{ .compatible = "bosch,bmi282" },
	{ }
};
MODULE_DEVICE_TABLE(of, bmi282_of_match);

static const struct spi_device_id bmi282_id[] = {
	{ "bmi282" },
	{ }
};
MODULE_DEVICE_TABLE(spi, bmi282_id);

static struct spi_driver bmi282_driver = {
	.driver = {
		.name = "bmi282",
		.of_match_table = bmi282_of_match,
	},
	.probe = bmi282_probe,
	.id_table = bmi282_id,
};
module_spi_driver(bmi282_driver);

MODULE_DESCRIPTION("Bosch BMI282 accelerometer and gyroscope");
MODULE_LICENSE("GPL");
