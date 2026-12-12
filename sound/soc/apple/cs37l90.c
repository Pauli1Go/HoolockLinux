// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Cirrus Logic CS37L90 boost converter, as found in the iPad Pro 2020
 *
 * It raises the supply of the CS35L91 speaker amps. Two of them work as a
 * pair, a master and a slave. No public datasheet: the values are the ones
 * iOS's AppleCS37L90Boost writes on the J417 (its ADT btp-config).
 *
 * The converter is a component without a DAI. The card lists it as an
 * auxiliary device and routes its "VBST" supply to the amps' outputs.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>

#define CS37L90_DEVID		0x0000
#define CS37L90_REVID		0x0004
#define CS37L90_GLOBAL_EN	0x2000
#define CS37L90_BLOCK_EN	0x2008
#define CS37L90_MODE		0x2014
#define CS37L90_STATE		0x4300
#define CS37L90_BTP(n)		(0x4800 + 4 * (n))

#define CS37L90_ID		0x37a900
#define CS37L90_MODE_MASTER	0x14
#define CS37L90_MODE_SLAVE	0x15

struct cs37l90 {
	struct regmap *regmap;
	struct gpio_desc *reset;
	bool master;
};

static const u32 cs37l90_btp[] = {
	0x078b0a0c, 0x04870a0c, 0x1b6, 0x249, 0x318c6, 0xc,
};

static int cs37l90_event(struct snd_soc_dapm_widget *w,
			 struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct cs37l90 *boost = snd_soc_component_get_drvdata(component);

	/* the slave follows the master */
	if (!boost->master)
		return 0;
	return regmap_write(boost->regmap, CS37L90_GLOBAL_EN,
			    SND_SOC_DAPM_EVENT_ON(event));
}

static const struct snd_soc_dapm_widget cs37l90_widgets[] = {
	SND_SOC_DAPM_SUPPLY("VBST", SND_SOC_NOPM, 0, 0, cs37l90_event,
			    SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
};

static int cs37l90_component_probe(struct snd_soc_component *component)
{
	struct cs37l90 *boost = snd_soc_component_get_drvdata(component);
	struct regmap *map = boost->regmap;
	int ret, i;

	ret = regmap_write(map, CS37L90_GLOBAL_EN, 0);
	if (ret)
		return ret;
	regmap_write(map, CS37L90_MODE, boost->master ? CS37L90_MODE_MASTER :
		     CS37L90_MODE_SLAVE);
	for (i = 0; i < ARRAY_SIZE(cs37l90_btp); i++)
		regmap_write(map, CS37L90_BTP(i), cs37l90_btp[i]);
	return regmap_write(map, CS37L90_BLOCK_EN, 3);
}

static const struct snd_soc_component_driver cs37l90_component = {
	.probe = cs37l90_component_probe,
	.dapm_widgets = cs37l90_widgets,
	.num_dapm_widgets = ARRAY_SIZE(cs37l90_widgets),
};

static bool cs37l90_readable(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case CS37L90_DEVID:
	case CS37L90_REVID:
	case CS37L90_GLOBAL_EN:
	case CS37L90_BLOCK_EN:
	case CS37L90_MODE:
	case CS37L90_STATE:
	case CS37L90_BTP(0) ... CS37L90_BTP(5):
		return true;
	default:
		return false;
	}
}

static const struct regmap_config cs37l90_regmap = {
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.reg_format_endian = REGMAP_ENDIAN_BIG,
	.val_format_endian = REGMAP_ENDIAN_BIG,
	.max_register = 0x7fff,
	.readable_reg = cs37l90_readable,
	.cache_type = REGCACHE_NONE,
};

static int cs37l90_i2c_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct cs37l90 *boost;
	unsigned int id;
	int ret;

	boost = devm_kzalloc(dev, sizeof(*boost), GFP_KERNEL);
	if (!boost)
		return -ENOMEM;
	i2c_set_clientdata(client, boost);
	boost->master = device_property_read_bool(dev, "cirrus,master");

	boost->regmap = devm_regmap_init_i2c(client, &cs37l90_regmap);
	if (IS_ERR(boost->regmap))
		return PTR_ERR(boost->regmap);

	/* one reset line for both converters */
	boost->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW |
					       GPIOD_FLAGS_BIT_NONEXCLUSIVE);
	if (IS_ERR(boost->reset))
		return dev_err_probe(dev, PTR_ERR(boost->reset), "reset GPIO\n");
	usleep_range(20000, 25000);

	ret = regmap_read(boost->regmap, CS37L90_DEVID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "no answer\n");
	if (id != CS37L90_ID)
		return dev_err_probe(dev, -ENODEV, "unexpected ID %#x\n", id);
	dev_info(dev, "CS37L90 boost, %s\n", boost->master ? "master" : "slave");

	return devm_snd_soc_register_component(dev, &cs37l90_component, NULL, 0);
}

static void cs37l90_i2c_shutdown(struct i2c_client *client)
{
	struct cs37l90 *boost = i2c_get_clientdata(client);

	regmap_write(boost->regmap, CS37L90_GLOBAL_EN, 0);
}

static const struct of_device_id cs37l90_of_match[] = {
	{ .compatible = "cirrus,cs37l90" },
	{ }
};
MODULE_DEVICE_TABLE(of, cs37l90_of_match);

static const struct i2c_device_id cs37l90_i2c_id[] = {
	{ "cs37l90" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, cs37l90_i2c_id);

static struct i2c_driver cs37l90_i2c_driver = {
	.driver = {
		.name = "cs37l90",
		.of_match_table = cs37l90_of_match,
	},
	.probe = cs37l90_i2c_probe,
	.shutdown = cs37l90_i2c_shutdown,
	.remove = cs37l90_i2c_shutdown,
	.id_table = cs37l90_i2c_id,
};
module_i2c_driver(cs37l90_i2c_driver);

MODULE_DESCRIPTION("Cirrus Logic CS37L90 boost converter");
MODULE_LICENSE("Dual MIT/GPL");
