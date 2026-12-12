// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Cirrus Logic CS35L91 speaker amplifier, as found in the iPad Pro 2020
 *
 * There is no public datasheet. The register sequence is the one iOS's
 * AppleCS35L91Amp uses on the J417 (no override-config in the ADT, so its
 * defaults: 48 kHz, 12.288 MHz BCLK, a 256 bit frame). The register layout
 * is close to the CS35L41's.
 *
 * Several amps share the bus. Each takes its sample from one 16 bit slot of
 * the frame ("ASP RX Slot") and sends its voltage and current sense in two
 * slots of its own. One amp is the sync master: enabling it starts all of
 * them, so only the master writes the global enable.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <sound/pcm.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>

#define CS35L91_DEVID		0x0000
#define CS35L91_REVID		0x0004
#define CS35L91_GLOBAL_EN	0x2000
#define CS35L91_BLOCK_EN	0x2008
#define CS35L91_IRQ_STATUS	0x2814
#define CS35L91_IRQ_STATUS4	0x2820
#define CS35L91_GLOBAL_FS	0x3004
#define CS35L91_SDL_CFG1	0x4010
#define CS35L91_SDL_CFG2	0x4014
#define CS35L91_SDL_CFG3	0x4018
#define CS35L91_AMP_MUTE	0x5c04
#define CS35L91_AMP_STATE	0x5d20
#define CS35L91_ASP_EN		0x7200
#define CS35L91_ASP_CTRL1	0x7204
#define CS35L91_ASP_BCLK	0x7208
#define CS35L91_ASP_CTRL3	0x720c
#define CS35L91_ASP_TX_CTRL	0x7210
#define CS35L91_ASP_TX_SLOT(n)	(0x7214 + 4 * (n))
#define CS35L91_ASP_RX1_SLOT	0x7254
#define CS35L91_ASP_RX_CTRL	0x72a4
#define CS35L91_SYNC_CTRL	0x7400
#define CS35L91_SYNC_CFG	0x7508

#define CS35L91_ID		0x35a910
#define CS35L91_SYNC_MASTER	0x310
#define CS35L91_SYNC_SLAVE	0x320
/* V and I sense onto the bus, plus the eight further TX channels iOS enables */
#define CS35L91_ASP_EN_SENSE	0xff03
#define CS35L91_SLOT_BITS	16
#define CS35L91_MAX_SLOT	15

struct cs35l91 {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_desc *reset;
	bool sync_master;
	u32 rx_slot;
	u32 sense_slot;
};

static const struct reg_sequence cs35l91_init[] = {
	{ CS35L91_SDL_CFG1, 0x1208 },
	{ CS35L91_SDL_CFG2, 0x03912000 },
	{ CS35L91_SDL_CFG3, 0x10 },
	{ CS35L91_BLOCK_EN, 0x53360c05 },
	{ CS35L91_GLOBAL_FS, 3 },		/* 48 kHz */
	{ CS35L91_ASP_BCLK, 0x33 },		/* 12.288 MHz */
	{ CS35L91_ASP_CTRL3, 0 },
	{ CS35L91_ASP_CTRL1, 1 },
	{ CS35L91_ASP_RX_CTRL, 2 },
	{ CS35L91_ASP_TX_CTRL, 3 },
};

static int cs35l91_setup(struct cs35l91 *amp)
{
	struct regmap *map = amp->regmap;
	unsigned int v = amp->sense_slot * CS35L91_SLOT_BITS;
	int ret, k;

	/* stay silent and off until a stream asks for sound */
	ret = regmap_write(map, CS35L91_AMP_MUTE, 1);
	if (ret)
		return ret;
	regmap_write(map, CS35L91_GLOBAL_EN, 0);

	ret = regmap_multi_reg_write(map, cs35l91_init, ARRAY_SIZE(cs35l91_init));
	if (ret)
		return ret;

	/* TX channel 0: voltage sense in the low half, current in the high */
	regmap_write(map, CS35L91_ASP_TX_SLOT(0),
		     (v + CS35L91_SLOT_BITS) << 16 | v);
	/* the others as the ADT's asp-tx-config places them */
	for (k = 0; k < 9; k++)
		regmap_write(map, CS35L91_ASP_TX_SLOT(1 + k),
			     (0x30 + 0x20 * k) << 16 | (0x20 + 0x20 * k));
	regmap_write(map, CS35L91_ASP_EN, CS35L91_ASP_EN_SENSE);
	regmap_write(map, CS35L91_ASP_RX1_SLOT, amp->rx_slot * CS35L91_SLOT_BITS);
	regmap_write(map, CS35L91_SYNC_CFG, 0x232c78e3);
	return regmap_write(map, CS35L91_SYNC_CTRL, amp->sync_master ?
			    CS35L91_SYNC_MASTER : CS35L91_SYNC_SLAVE);
}

static int cs35l91_enable_event(struct snd_soc_dapm_widget *w,
				struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct cs35l91 *amp = snd_soc_component_get_drvdata(component);

	/* the sync master's enable switches every amp */
	if (!amp->sync_master)
		return 0;
	return regmap_write(amp->regmap, CS35L91_GLOBAL_EN,
			    SND_SOC_DAPM_EVENT_ON(event));
}

static const struct snd_soc_dapm_widget cs35l91_widgets[] = {
	SND_SOC_DAPM_SUPPLY("Amp Enable", SND_SOC_NOPM, 0, 0, cs35l91_enable_event,
			    SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUTPUT("SPK"),
	SND_SOC_DAPM_INPUT("VISENSE"),
};

static const struct snd_soc_dapm_route cs35l91_routes[] = {
	{ "SPK", NULL, "ASP Playback" },
	{ "SPK", NULL, "Amp Enable" },
	{ "ASP Capture", NULL, "VISENSE" },
	{ "ASP Capture", NULL, "Amp Enable" },
};

static int cs35l91_slot_get(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct cs35l91 *amp = snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = amp->rx_slot;
	return 0;
}

static int cs35l91_slot_put(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct cs35l91 *amp = snd_soc_component_get_drvdata(component);
	long slot = ucontrol->value.integer.value[0];
	int ret;

	if (slot < 0 || slot > CS35L91_MAX_SLOT)
		return -EINVAL;
	if (slot == amp->rx_slot)
		return 0;
	ret = regmap_write(amp->regmap, CS35L91_ASP_RX1_SLOT,
			   slot * CS35L91_SLOT_BITS);
	if (ret)
		return ret;
	amp->rx_slot = slot;
	return 1;
}

static const struct snd_kcontrol_new cs35l91_controls[] = {
	SOC_SINGLE_EXT("ASP RX Slot", SND_SOC_NOPM, 0, CS35L91_MAX_SLOT, 0,
		       cs35l91_slot_get, cs35l91_slot_put),
};

static int cs35l91_mute(struct snd_soc_dai *dai, int mute, int direction)
{
	struct cs35l91 *amp = snd_soc_component_get_drvdata(dai->component);

	return regmap_write(amp->regmap, CS35L91_AMP_MUTE, !!mute);
}

static const struct snd_soc_dai_ops cs35l91_dai_ops = {
	.mute_stream = cs35l91_mute,
	.no_capture_mute = 1,
};

static struct snd_soc_dai_driver cs35l91_dai = {
	.name = "cs35l91",
	.playback = {
		.stream_name = "ASP Playback",
		.channels_min = 1,
		.channels_max = 16,
		.rates = SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
	.capture = {
		.stream_name = "ASP Capture",
		.channels_min = 1,
		.channels_max = 16,
		.rates = SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
	.ops = &cs35l91_dai_ops,
};

static int cs35l91_component_probe(struct snd_soc_component *component)
{
	struct cs35l91 *amp = snd_soc_component_get_drvdata(component);

	return cs35l91_setup(amp);
}

static const struct snd_soc_component_driver cs35l91_component = {
	.probe = cs35l91_component_probe,
	.controls = cs35l91_controls,
	.num_controls = ARRAY_SIZE(cs35l91_controls),
	.dapm_widgets = cs35l91_widgets,
	.num_dapm_widgets = ARRAY_SIZE(cs35l91_widgets),
	.dapm_routes = cs35l91_routes,
	.num_dapm_routes = ARRAY_SIZE(cs35l91_routes),
	.endianness = 1,
};

static bool cs35l91_readable(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case CS35L91_DEVID:
	case CS35L91_REVID:
	case CS35L91_GLOBAL_EN:
	case CS35L91_BLOCK_EN:
	case CS35L91_IRQ_STATUS4:
	case CS35L91_GLOBAL_FS:
	case CS35L91_SDL_CFG1 ... CS35L91_SDL_CFG3:
	case CS35L91_AMP_MUTE:
	case CS35L91_AMP_STATE:
	case CS35L91_ASP_EN ... CS35L91_ASP_TX_SLOT(9):
	case CS35L91_ASP_RX1_SLOT:
	case CS35L91_ASP_RX_CTRL:
	case CS35L91_SYNC_CTRL:
	case CS35L91_SYNC_CFG:
		return true;
	default:
		/* IRQ_STATUS clears on read: not for debugfs */
		return false;
	}
}

static const struct regmap_config cs35l91_regmap = {
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.reg_format_endian = REGMAP_ENDIAN_BIG,
	.val_format_endian = REGMAP_ENDIAN_BIG,
	.max_register = 0x7fff,
	.readable_reg = cs35l91_readable,
	.cache_type = REGCACHE_NONE,
};

static int cs35l91_i2c_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct cs35l91 *amp;
	unsigned int id, rev;
	int ret;

	amp = devm_kzalloc(dev, sizeof(*amp), GFP_KERNEL);
	if (!amp)
		return -ENOMEM;
	amp->dev = dev;
	i2c_set_clientdata(client, amp);

	amp->sync_master = device_property_read_bool(dev, "cirrus,sync-master");
	device_property_read_u32(dev, "cirrus,asp-rx-slot", &amp->rx_slot);
	device_property_read_u32(dev, "cirrus,sense-slot", &amp->sense_slot);
	if (amp->rx_slot > CS35L91_MAX_SLOT ||
	    amp->sense_slot > CS35L91_MAX_SLOT - 1)
		return dev_err_probe(dev, -EINVAL, "slot out of range\n");

	amp->regmap = devm_regmap_init_i2c(client, &cs35l91_regmap);
	if (IS_ERR(amp->regmap))
		return PTR_ERR(amp->regmap);

	/* one reset line for all the amps on the board: taken out of reset
	 * by whichever probes first and left there */
	amp->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW |
					     GPIOD_FLAGS_BIT_NONEXCLUSIVE);
	if (IS_ERR(amp->reset))
		return dev_err_probe(dev, PTR_ERR(amp->reset), "reset GPIO\n");
	usleep_range(20000, 25000);

	ret = regmap_read(amp->regmap, CS35L91_DEVID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "no answer\n");
	regmap_read(amp->regmap, CS35L91_REVID, &rev);
	if (id != CS35L91_ID)
		return dev_err_probe(dev, -ENODEV, "unexpected ID %#x\n", id);
	dev_info(dev, "CS35L91 rev %#x%s\n", rev,
		 amp->sync_master ? ", sync master" : "");

	/* never leave an amp playing that nobody is driving */
	ret = regmap_write(amp->regmap, CS35L91_AMP_MUTE, 1);
	if (ret)
		return ret;

	return devm_snd_soc_register_component(dev, &cs35l91_component,
					       &cs35l91_dai, 1);
}

static void cs35l91_i2c_shutdown(struct i2c_client *client)
{
	struct cs35l91 *amp = i2c_get_clientdata(client);

	regmap_write(amp->regmap, CS35L91_AMP_MUTE, 1);
	regmap_write(amp->regmap, CS35L91_GLOBAL_EN, 0);
}

static const struct of_device_id cs35l91_of_match[] = {
	{ .compatible = "cirrus,cs35l91" },
	{ }
};
MODULE_DEVICE_TABLE(of, cs35l91_of_match);

static const struct i2c_device_id cs35l91_i2c_id[] = {
	{ "cs35l91" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, cs35l91_i2c_id);

static struct i2c_driver cs35l91_i2c_driver = {
	.driver = {
		.name = "cs35l91",
		.of_match_table = cs35l91_of_match,
	},
	.probe = cs35l91_i2c_probe,
	.shutdown = cs35l91_i2c_shutdown,
	.remove = cs35l91_i2c_shutdown,
	.id_table = cs35l91_i2c_id,
};
module_i2c_driver(cs35l91_i2c_driver);

MODULE_DESCRIPTION("Cirrus Logic CS35L91 speaker amplifier");
MODULE_LICENSE("Dual MIT/GPL");
