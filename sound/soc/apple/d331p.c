// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Machine driver for the iPhone XS Max (D331p) speakers
 *
 * One front end, MCA cluster 2, on MCA port 0, which the ADT routes as "tx.4"
 * to "pin0", the bus of the CS42L75 codec's ASP3. The codec passes ASP3 RX
 * slots 12 and 13 to its ASP1, where both CS35L27 amps listen: the earpiece
 * at bit 16, the bottom speaker at bit 0. The bottom amp takes its bit clock
 * from the codec's ASP2. Neither chip has a
 * driver yet, so this one sets them up at probe with iOS's register values.
 * The codec then runs all the time, as the bus clock master; the amps are on
 * while a stream is open.
 *
 * Copyright (c) 2026 kiki <kieran@lavato.net>
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/of_dma.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>
#include <sound/soc.h>
#include <sound/tlv.h>

/*
 * Asahi's macaudio format, except that the cs42l75 codec's ASP1 drives BCLK
 * and FSYNC on pin0 (its tdmC function in iOS), so MCA is a clock consumer.
 */
#define D331P_DAI_FMT (SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_CBP_CFP | \
		       SND_SOC_DAIFMT_GATED | SND_SOC_DAIFMT_IB_IF)

SND_SOC_DAILINK_DEFS(fe,
	DAILINK_COMP_ARRAY(COMP_CPU("mca-pcm-2")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(be,
	DAILINK_COMP_ARRAY(COMP_CPU("mca-i2s-0")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()));

/*
 * The codec's ASP frames (iOS default 0xf9 + 1) are 250 BCLKs at 12 MHz, with
 * 16 bit slots from their start. MCA's slot 12 starts at the codec's bit
 * 191, not 192: with 192 both directions are one bit off, playback 6 dB hot
 * and wrapping above half scale, capture without its sign bit. Stereo, as
 * on iOS: left in slot 12 to the earpiece, right in slot 13 to the bottom
 * speaker. The mic comes back in slot 12.
 */

static int d331p_fe_hw_params(struct snd_pcm_substream *substream,
			      struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu = snd_soc_rtd_to_cpu(rtd, 0);
	int ret;

	ret = snd_soc_dai_set_tdm_slot(cpu, 0x3000, 0x1000, 15, 16);
	if (ret)
		return ret;
	return snd_soc_dai_set_bclk_ratio(cpu, 250);
}

struct d331p {
	struct regmap *amp[2];	/* earpiece, bottom speaker */
	int vol;		/* "Speaker Playback Volume" */
	struct spi_device *codec;
	u8 *tx, *rx;		/* SPI buffers, under lock */
	struct mutex lock;
};

static int d331p_codec_write(struct spi_device *spi, u8 *tx, u8 *rx,
			     u32 reg, u32 val, bool word);

/* Byte writes, with a pause when the value is ~0 (micbias settling). */
static int d331p_codec_seq(struct d331p *d, const u32 (*regs)[2], int n)
{
	int ret = 0, i;

	mutex_lock(&d->lock);
	for (i = 0; i < n && !ret; i++) {
		if (regs[i][0] == ~0U)
			msleep(regs[i][1]);
		else
			ret = d331p_codec_write(d->codec, d->tx, d->rx,
						regs[i][0], regs[i][1], false);
	}
	mutex_unlock(&d->lock);
	return ret;
}

/*
 * imic (AIN1) through ADC1 to codec ASP3 TX ch0 at slot 12, which comes back
 * on pin0 into the capture stream (iOS records on ASP2/pin4 instead).
 * ponytail: 0x10003 reset value assumed 0x3f (all ADCs down); read it back
 * if another ADC is ever used.
 */
static const u32 d331p_mic_on[][2] = {
	{ 0x1000a, 0x02 },	/* micbias 1 at the ADT level */
	{ ~0U, 20 },		/* iOS waits 10..12 ms */
	{ 0x10003, 0x3e },	/* ADC1 up */
	{ 0x320014, 0x04 },	/* ASP3 TX ch0 source: ADC1 */
	{ 0x430000, 191 },	/* ASP3 TX ch0 at slot 12 */
	{ 0x43000a, 5 },	/* 16 bit, enabled */
};

static const u32 d331p_mic_off[][2] = {
	{ 0x43000a, 0 },
	{ 0x320014, 0 },
	{ 0x10003, 0x3f },
	{ 0x1000a, 0 },
};

/* GLOBAL_EN on every amp the DT has */
static int d331p_amps_on(struct d331p *d, unsigned int on)
{
	int ret = 0;

	for (int i = 0; i < ARRAY_SIZE(d->amp) && d->amp[i] && !ret; i++)
		ret = regmap_write(d->amp[i], 0x2000, on);
	return ret;
}

/*
 * The codec clocks the bus at 48 kHz whatever the stream asks for. Playback
 * turns the amp on (GLOBAL_EN), capture the microphone.
 */
static int d331p_fe_startup(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct d331p *d = snd_soc_card_get_drvdata(rtd->card);
	int ret;

	ret = snd_pcm_hw_constraint_single(substream->runtime,
					   SNDRV_PCM_HW_PARAM_RATE, 48000);
	if (ret < 0)
		return ret;
	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE)
		return d331p_codec_seq(d, d331p_mic_on, ARRAY_SIZE(d331p_mic_on));
	return d331p_amps_on(d, 1);
}

static void d331p_fe_shutdown(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct d331p *d = snd_soc_card_get_drvdata(rtd->card);

	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE)
		d331p_codec_seq(d, d331p_mic_off, ARRAY_SIZE(d331p_mic_off));
	else
		d331p_amps_on(d, 0);
}

static const struct snd_soc_ops d331p_fe_ops = {
	.startup = d331p_fe_startup,
	.shutdown = d331p_fe_shutdown,
	.hw_params = d331p_fe_hw_params,
};

static struct snd_soc_dai_link d331p_links[] = {
	{
		.name = "Speakers",
		.stream_name = "Speakers",
		.dynamic = 1,
		.dpcm_merged_rate = 1,
		.dpcm_merged_chan = 1,
		.dpcm_merged_format = 1,
		.dai_fmt = D331P_DAI_FMT,
		.ops = &d331p_fe_ops,
		SND_SOC_DAILINK_REG(fe),
	},
	{
		.name = "Speaker amps",
		.no_pcm = 1,
		.dai_fmt = D331P_DAI_FMT,
		SND_SOC_DAILINK_REG(be),
	},
};

/*
 * Both amps' digital volume, 0x5000 bits 10:0: signed, 0.125 dB steps (iOS
 * writes 0x7fd, -0.375 dB). Here 0.5 dB steps from -64 dB, 0 muted (0x400).
 */
static int d331p_vol_get(struct snd_kcontrol *kc, struct snd_ctl_elem_value *uc)
{
	struct d331p *d = snd_soc_card_get_drvdata(snd_kcontrol_chip(kc));

	uc->value.integer.value[0] = d->vol;
	return 0;
}

static int d331p_vol_put(struct snd_kcontrol *kc, struct snd_ctl_elem_value *uc)
{
	struct d331p *d = snd_soc_card_get_drvdata(snd_kcontrol_chip(kc));
	long v = uc->value.integer.value[0];
	unsigned int reg;
	int ret = 0;

	if (v < 0 || v > 128)
		return -EINVAL;
	if (v == d->vol)
		return 0;
	reg = v ? ((v - 128) * 4) & 0x7ff : 0x400;
	for (int i = 0; i < ARRAY_SIZE(d->amp) && d->amp[i] && !ret; i++)
		ret = regmap_update_bits(d->amp[i], 0x5000, 0x7ff, reg);
	if (ret)
		return ret;
	d->vol = v;
	return 1;
}

static const DECLARE_TLV_DB_SCALE(d331p_vol_tlv, -6400, 50, 1);

static const struct snd_kcontrol_new d331p_controls[] = {
	SOC_SINGLE_EXT_TLV("Speaker Playback Volume", SND_SOC_NOPM, 0, 128, 0,
			   d331p_vol_get, d331p_vol_put, d331p_vol_tlv),
};

static const struct snd_soc_dapm_route d331p_routes[] = {
	{ "I2S0 TX", NULL, "PCM2 TX" },
	{ "PCM2 RX", NULL, "I2S0 RX" },
};

/* Reply pairs to 0x90 status polls: ready once one has bits 0x90 set. */
static bool d331p_spi_ready(const u8 *rx)
{
	for (int i = 0; i < 10; i++)
		if ((rx[2 * i + 1] & 0x90) == 0x90)
			return true;
	return false;
}

static void d331p_spi_polls(u8 *tx)
{
	for (int i = 0; i < 20; i += 2) {
		tx[i] = 0x90;
		tx[i + 1] = 0;
	}
}

/*
 * One CS42L75 write in Apple's SPIv2 framing (AppleCSSPIv2Audio
 * _writeDataBlock): address and count, status polls until ready, then a
 * byte (0xb5) or a little endian word (0xb2), chip select held throughout.
 */
static int d331p_codec_write(struct spi_device *spi, u8 *tx, u8 *rx,
			     u32 reg, u32 val, bool word)
{
	struct spi_transfer t = { .tx_buf = tx, .rx_buf = rx, .cs_change = 1 };
	unsigned int nb = word ? 4 : 1;
	const u8 *st = rx + 7;
	int ret, tries = 0;

	tx[0] = 0x80;
	tx[1] = reg;
	tx[2] = reg >> 8;
	tx[3] = reg >> 16;
	tx[4] = 0x81;
	tx[5] = 1;
	tx[6] = 0;
	d331p_spi_polls(tx + 7);
	t.len = 27;
	ret = spi_sync_transfer(spi, &t, 1);
	while (!ret && !d331p_spi_ready(st)) {
		if (tries++ == 5)
			return -ETIMEDOUT;
		d331p_spi_polls(tx);
		t.len = 20;
		ret = spi_sync_transfer(spi, &t, 1);
		st = rx;
	}
	if (ret)
		return ret;

	tx[0] = word ? 0xb2 : 0xb5;
	put_unaligned_le32(val, tx + 1);
	d331p_spi_polls(tx + 1 + nb);
	t.len = nb + 21;
	t.cs_change = 0;
	ret = spi_sync_transfer(spi, &t, 1);
	if (!ret && !d331p_spi_ready(rx + 1 + nb))
		ret = -EIO;
	return ret;
}

/* After reset, 0x5 = 0 and the 0x20000 clock word select MCLK on pin0. */
static const u32 d331p_codec_regs[][2] = {
	{ 0x10000, 0x1e },	/* PDN_ALL off, PCM bus on */
	{ 0x20005, 0x38 },	/* ASP1, the amp bus: master, 250 bit frame */
	{ 0x20006, 0x82 },
	{ 0x2000b, 0x38 },	/* ASP2, the bottom amp's BCLK: the same */
	{ 0x2000c, 0x82 },
	{ 0x20011, 0x38 },	/* ASP3, the AP bus: the same */
	{ 0x20012, 0x82 },
	{ 0x410014, 4 },	/* ASP1 to ASP3 data pins; ASP2 carries no data */
	{ 0x420014, 4 },
	{ 0x430014, 4 },
	{ 0x10009, 0x3f },
	{ 0x460008, 191 },	/* ASP3 RX ch8 at slot 12, 16 bit */
	{ 0x460012, 5 },
	{ 0x460009, 207 },	/* ASP3 RX ch9 at slot 13 */
	{ 0x460013, 5 },
	/* A TX source only takes effect when its channel is enabled after it. */
	{ 0x320000, 0x3a },	/* ASP1 TX ch0 source: ASP3 RX ch8 */
	{ 0x410000, 16 },	/* ASP1 TX ch0 at bit 16, the amp's slot */
	{ 0x41000a, 5 },
	{ 0x320001, 0x3b },	/* ASP1 TX ch1 source: ASP3 RX ch9 */
	{ 0x410001, 0 },	/* ASP1 TX ch1 at bit 0, the bottom amp's slot */
	{ 0x41000b, 5 },
};

struct d331p_amp_reg {
	u32 reg, mask, val;
};

/*
 * iOS _configureAllAmps for the earpiece, minus its PAC firmware. GLOBAL_EN
 * (0x2000) follows the stream, see d331p_fe_startup. The bottom amp takes the
 * same, except that its PLL runs from ASP2's BCLK, as it has no MCLK from the
 * AP, and it reads ASP1 at bit 0. iOS names those slots bspm and tspm.
 */
static const struct {
	u32 refclk, slot;
} d331p_amp_cfg[] = {
	{ 0x655, 0x10 },	/* earpiece: PLL from MCLK, 12 MHz; RX1 at bit 16 */
	{ 0x650, 0 },		/* bottom: PLL from BCLK, 12 MHz; RX1 at bit 0 */
};

static const struct d331p_amp_reg d331p_amp_regs[] = {
	{ 0x3004, 0x1f, 3 },		/* 48 kHz */
	{ 0x2008, ~0U, 0x53000d0d },	/* default power blocks + PCM path */
	{ 0x3800, 0x130, 0x110 },	/* boost, PCM mode */
	{ 0x4404, 0x20000, 0x20000 },	/* noise gate */
	{ 0x1c08, ~0U, 0 },		/* PDM port off */
	{ 0x5c00, ~0U, 0 },		/* PCM input */
	{ 0x5000, 0x1177ff, 0x100000 },	/* volume 0 dB, see d331p_vol_put */
	{ 0x5800, 0x1f1f, 0x030f },	/* gain */
	{ 0x7208, 0x751, 0x440 },	/* ASP format */
	{ 0x720c, 3, 3 },
	{ 0x7258, 0x77, 0x22 },		/* RX 16 bit */
	{ 0x7200, ~0U, 0x10000 },	/* RX1 on */
	{ 0x7000, ~0U, 8 },		/* DAC from RX1 */
	{ 0x5c04, ~0U, 0 },		/* unmute */
};

static const struct regmap_config d331p_amp_regmap = {
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
};

static int d331p_reset(struct device *dev, const char *name, int idx)
{
	struct gpio_desc *gpio = devm_gpiod_get_index(dev, name, idx, GPIOD_OUT_HIGH);

	if (IS_ERR(gpio))
		return dev_err_probe(dev, PTR_ERR(gpio), "no %s gpio\n", name);
	msleep(5);
	gpiod_set_value_cansleep(gpio, 0);
	return 0;
}

static int d331p_amp_init(struct device *dev, struct regmap *map, int idx)
{
	unsigned int id = 0;
	int ret, i;

	ret = d331p_reset(dev, "amp-reset", idx);
	if (ret)
		return ret;
	msleep(50);
	ret = regmap_read(map, 0, &id);
	if (!ret && id != 0x35a270)
		ret = -ENODEV;
	if (!ret)
		ret = regmap_write(map, 0x3000, d331p_amp_cfg[idx].refclk);
	if (!ret)
		ret = regmap_write(map, 0x7230, d331p_amp_cfg[idx].slot);
	for (i = 0; i < ARRAY_SIZE(d331p_amp_regs) && !ret; i++)
		ret = regmap_write_bits(map, d331p_amp_regs[i].reg,
					d331p_amp_regs[i].mask, d331p_amp_regs[i].val);
	if (ret)
		dev_err(dev, "amp %d id %#x, setup failed: %d\n", idx, id, ret);
	return ret;
}

static int d331p_codec_init(struct device *dev, struct d331p *d)
{
	int ret;

	d->tx = devm_kzalloc(dev, 32, GFP_KERNEL);
	d->rx = devm_kzalloc(dev, 32, GFP_KERNEL);
	if (!d->tx || !d->rx)
		return -ENOMEM;
	ret = d331p_reset(dev, "codec-reset", 0);
	if (ret)
		return ret;
	msleep(20);
	ret = d331p_codec_write(d->codec, d->tx, d->rx, 0x5, 0, false);
	msleep(10);
	if (!ret)
		ret = d331p_codec_write(d->codec, d->tx, d->rx, 0x20000, 0x10, true);
	if (!ret)
		ret = d331p_codec_seq(d, d331p_codec_regs, ARRAY_SIZE(d331p_codec_regs));
	return ret;
}

static void d331p_put_device(void *data)
{
	put_device(data);
}

static void d331p_amp_put(void *data)
{
	struct regmap *map = data;
	struct device *dev = regmap_get_device(map);

	regmap_exit(map);
	put_device(dev);
}

/* The codec and amps, found through the sound node's phandles. */
static int d331p_hw_init(struct device *dev, struct d331p *d)
{
	struct device_node *np;
	struct i2c_client *amp;
	struct device *codec;
	struct regmap *map;
	int ret, i;

	np = of_parse_phandle(dev->of_node, "apple,codec", 0);
	codec = np ? bus_find_device_by_of_node(&spi_bus_type, np) : NULL;
	of_node_put(np);
	if (!codec)
		return dev_err_probe(dev, -EPROBE_DEFER, "no codec yet\n");
	ret = devm_add_action_or_reset(dev, d331p_put_device, codec);
	if (ret)
		return ret;
	d->codec = to_spi_device(codec);

	for (i = 0; i < ARRAY_SIZE(d->amp); i++) {
		np = of_parse_phandle(dev->of_node, "apple,amp", i);
		if (!np)
			break;
		amp = of_find_i2c_device_by_node(np);
		of_node_put(np);
		if (!amp)
			return dev_err_probe(dev, -EPROBE_DEFER, "no amp %d yet\n", i);
		map = regmap_init_i2c(amp, &d331p_amp_regmap);
		if (IS_ERR(map)) {
			put_device(&amp->dev);
			return PTR_ERR(map);
		}
		ret = devm_add_action_or_reset(dev, d331p_amp_put, map);
		if (!ret)
			ret = d331p_amp_init(dev, map, i);
		if (ret)
			return ret;
		d->amp[i] = map;
	}
	return d331p_codec_init(dev, d);
}

static int d331p_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct snd_soc_card *card;
	struct device_node *mca;
	struct dma_chan *chan;
	struct d331p *d;
	int ret;

	card = devm_kzalloc(dev, sizeof(*card), GFP_KERNEL);
	d = devm_kzalloc(dev, sizeof(*d), GFP_KERNEL);
	if (!card || !d)
		return -ENOMEM;
	mutex_init(&d->lock);
	d->vol = 128;

	mca = of_parse_phandle(dev->of_node, "apple,mca", 0);
	if (!mca)
		return dev_err_probe(dev, -EINVAL, "missing apple,mca\n");

	/*
	 * SIO only provides the DMA channels once its firmware runs, seconds
	 * later. A card that binds before that never retries, so wait here.
	 */
	chan = of_dma_request_slave_channel(mca, "tx2a");
	if (IS_ERR(chan)) {
		of_node_put(mca);
		return dev_err_probe(dev, PTR_ERR(chan), "no SIO DMA yet\n");
	}
	dma_release_channel(chan);

	ret = d331p_hw_init(dev, d);
	if (ret) {
		of_node_put(mca);
		return ret;
	}

	/* The node reference is kept for the card's lifetime. */
	fe_cpus[0].of_node = mca;
	fe_platforms[0].of_node = mca;
	be_cpus[0].of_node = mca;

	card->dev = dev;
	snd_soc_card_set_drvdata(card, d);
	card->name = "D331p";
	card->owner = THIS_MODULE;
	card->dai_link = d331p_links;
	card->num_links = ARRAY_SIZE(d331p_links);
	card->dapm_routes = d331p_routes;
	card->num_dapm_routes = ARRAY_SIZE(d331p_routes);
	card->controls = d331p_controls;
	card->num_controls = ARRAY_SIZE(d331p_controls);

	return devm_snd_soc_register_card(dev, card);
}

static const struct of_device_id d331p_of_match[] = {
	{ .compatible = "apple,d331p-audio" },
	{ }
};
MODULE_DEVICE_TABLE(of, d331p_of_match);

static struct platform_driver d331p_driver = {
	.driver = {
		.name = "snd-soc-d331p",
		.of_match_table = d331p_of_match,
	},
	.probe = d331p_probe,
};
module_platform_driver(d331p_driver);

MODULE_AUTHOR("kiki <kieran@lavato.net>");
MODULE_DESCRIPTION("iPhone XS Max speaker machine driver");
MODULE_LICENSE("Dual MIT/GPL");
