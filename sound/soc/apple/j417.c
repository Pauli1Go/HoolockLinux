// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Machine driver for the iPad Pro 11" 2020 (J417) speakers
 *
 * One front end, MCA cluster 1, on MCA ports 1 and 2 (ADT mca1a: i2s_route
 * "aud2" to "pin1" and "pin2"). Eight CS35L91 amps listen there, four per
 * port: a tweeter and a woofer for each of the four speakers. MCA provides
 * the clocks. The ADT's audio-data for the amps gives a 256 bit frame of 16
 * bit slots; iOS plays eight channels in slots 0..7 and reads sense data
 * back in the others.
 *
 * The amps are codecs of the two back ends (cs35l91.c), the two CS37L90
 * boost converters auxiliary devices whose supply feeds every amp's output
 * (cs37l90.c). Each amp picks one slot of the frame; which one is a mixer
 * control, so userspace can turn the stereo image with the screen.
 *
 * The amps on port 2 do not see a frame pulse that is one BCLK long, so the
 * bus runs with a half frame wide pulse: I2S with the frame inverted, which
 * puts the data where DSP A has it.
 *
 * Modelled on badapple's d331p.c, Copyright (c) 2026 kiki.
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_dma.h>
#include <linux/platform_device.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

/*
 * The amps run without any speaker protection: no limiter, no thermal or
 * excursion model, no use of their voltage and current sense feedback, and
 * no crossover between tweeter and woofer. iPadOS protects the speakers in
 * software. Until Linux does too, the card only binds when asked for.
 */
static bool unsafe_speakers;
module_param(unsafe_speakers, bool, 0444);
MODULE_PARM_DESC(unsafe_speakers,
		 "Bind the speaker card although there is no speaker protection (can damage the speakers)");

/*
 * Bring-up knobs, read when the card is bound and by hw_params: set them on
 * the kernel command line or with modprobe. They are read-only at runtime,
 * since MCA's registers must never change under a running stream (that hangs
 * the SoC). The ADT's audio-data for the amps has a sync count of 1, which
 * iOS turns into a frame pulse one BCLK long: DSP A or B here.
 */
/* 0 I2S (default), 1 left justified, 2 DSP A, 3 DSP B (one BCLK frame pulse) */
static unsigned int fmt;
module_param(fmt, uint, 0444);
static bool bclk_nb;
module_param(bclk_nb, bool, 0444);
static unsigned int slots = 16;
module_param(slots, uint, 0444);
static unsigned int slot_width = 16;
module_param(slot_width, uint, 0444);
/*
 * Capture, for looking at what the amps send back (their sense channels, or
 * the playback data looped through an amp's TX source): which port's data-in
 * pin to listen on, and the first slot to record.
 */
/* the one sample rate offered; 0 offers whatever MCA can do */
static unsigned int rate = 48000;
module_param(rate, uint, 0444);
static unsigned int capport = 1;
module_param(capport, uint, 0444);
static unsigned int rxslot;
module_param(rxslot, uint, 0444);
/*
 * Playback channels offered, in slots 0..chans-1. Four: left and right for
 * the woofers (slots 0, 1) and for the tweeters (slots 2, 3), so userspace
 * can run a crossover; the amps' "ASP RX Slot" controls pick. MCA's DMA
 * adapter takes at most four.
 */
static unsigned int chans = 4;
module_param(chans, uint, 0444);

/*
 * Channel maps, so the four channel stream is not taken for surround 4.0
 * with rear speakers: the woofers are front left and right, the tweeter
 * channels have no standard position and are left unknown, so a channel
 * mixer does not upmix into them.
 */
static const struct snd_pcm_chmap_elem j417_chmaps[] = {
	{ .channels = 1, .map = { SNDRV_CHMAP_MONO } },
	{ .channels = 2, .map = { SNDRV_CHMAP_FL, SNDRV_CHMAP_FR } },
	{ .channels = 3, .map = { SNDRV_CHMAP_FL, SNDRV_CHMAP_FR,
				  SNDRV_CHMAP_UNKNOWN } },
	{ .channels = 4, .map = { SNDRV_CHMAP_FL, SNDRV_CHMAP_FR,
				  SNDRV_CHMAP_UNKNOWN, SNDRV_CHMAP_UNKNOWN } },
	{ }
};

static unsigned int j417_dai_fmt(void)
{
	static const unsigned int formats[] = {
		SND_SOC_DAIFMT_I2S, SND_SOC_DAIFMT_LEFT_J,
		SND_SOC_DAIFMT_DSP_A, SND_SOC_DAIFMT_DSP_B,
	};
	unsigned int f = SND_SOC_DAIFMT_CBC_CFC | SND_SOC_DAIFMT_GATED |
			 formats[min(fmt, 3U)];

	/* MCA wants the frame inverted for I2S only */
	if (fmt == 0)
		f |= bclk_nb ? SND_SOC_DAIFMT_NB_IF : SND_SOC_DAIFMT_IB_IF;
	else
		f |= bclk_nb ? SND_SOC_DAIFMT_NB_NF : SND_SOC_DAIFMT_IB_NF;
	return f;
}

SND_SOC_DAILINK_DEFS(fe,
	DAILINK_COMP_ARRAY(COMP_CPU("mca-pcm-1")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(be1,
	DAILINK_COMP_ARRAY(COMP_CPU("mca-i2s-1")),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(be2,
	DAILINK_COMP_ARRAY(COMP_CPU("mca-i2s-2")),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

/* sixteen 16 bit slots; the stream's channels go out in the first ones */
static int j417_fe_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu = snd_soc_rtd_to_cpu(rtd, 0);
	static unsigned int rx_mask = 3;
	/* MCA crops the mask to the stream's channels and offers its width */
	unsigned int tx_mask = GENMASK(chans - 1, 0);
	int ret;

	if (substream->stream != SNDRV_PCM_STREAM_PLAYBACK)
		rx_mask = GENMASK(params_channels(params) - 1, 0) << rxslot;
	ret = snd_soc_dai_set_tdm_slot(cpu, tx_mask, rx_mask, slots, slot_width);
	if (ret)
		return ret;
	return snd_soc_dai_set_bclk_ratio(cpu, slots * slot_width);
}

/* MCA limits a stream's channels by the mask it has when the PCM is opened */
static int j417_fe_init(struct snd_soc_pcm_runtime *rtd)
{
	return snd_soc_dai_set_tdm_slot(snd_soc_rtd_to_cpu(rtd, 0),
					GENMASK(chans - 1, 0), 3, slots, slot_width);
}

static int j417_fe_startup(struct snd_pcm_substream *substream)
{
	if (!rate)
		return 0;
	return snd_pcm_hw_constraint_single(substream->runtime,
					    SNDRV_PCM_HW_PARAM_RATE, rate);
}

static const struct snd_soc_ops j417_fe_ops = {
	.startup = j417_fe_startup,
	.hw_params = j417_fe_hw_params,
};

static struct snd_soc_dai_link j417_links[] = {
	{
		.name = "Speakers",
		.stream_name = "Speakers",
		.dynamic = 1,
		.dpcm_merged_rate = 1,
		.dpcm_merged_chan = 1,
		.dpcm_merged_format = 1,
		.ops = &j417_fe_ops,
		.init = j417_fe_init,
		SND_SOC_DAILINK_REG(fe),
	},
	{
		.name = "Speaker amps 1",
		.no_pcm = 1,
		SND_SOC_DAILINK_REG(be1),
	},
	{
		.name = "Speaker amps 2",
		.no_pcm = 1,
		SND_SOC_DAILINK_REG(be2),
	},
};

/* The front end's PCM exists only once every link is set up. */
static int j417_late_probe(struct snd_soc_card *card)
{
	struct snd_soc_pcm_runtime *rtd;

	for_each_card_rtds(card, rtd) {
		if (rtd->dai_link != &j417_links[0] || !rtd->pcm)
			continue;
		return snd_pcm_add_chmap_ctls(rtd->pcm, SNDRV_PCM_STREAM_PLAYBACK,
					      j417_chmaps, chans, 0, NULL);
	}
	return 0;
}

static struct snd_soc_dapm_route j417_routes[] = {
	{ "I2S1 TX", NULL, "PCM1 TX" },
	{ "I2S2 TX", NULL, "PCM1 TX" },
	{ "PCM1 RX", NULL, "I2S1 RX" },
};

/* the amps of one port, from a phandle list, as the codecs of its back end */
static int j417_parse_amps(struct device *dev, const char *prop,
			   struct snd_soc_dai_link *link)
{
	struct snd_soc_dai_link_component *codecs;
	int i, n;

	n = of_count_phandle_with_args(dev->of_node, prop, NULL);
	if (n <= 0)
		return dev_err_probe(dev, -EINVAL, "missing %s\n", prop);
	codecs = devm_kcalloc(dev, n, sizeof(*codecs), GFP_KERNEL);
	if (!codecs)
		return -ENOMEM;
	for (i = 0; i < n; i++) {
		codecs[i].of_node = of_parse_phandle(dev->of_node, prop, i);
		codecs[i].dai_name = "cs35l91";
	}
	link->codecs = codecs;
	link->num_codecs = n;
	return 0;
}

/*
 * The boost converters as auxiliary devices, and their supply routed to
 * every amp's speaker output. Widget names carry each device's
 * sound-name-prefix.
 */
static int j417_parse_boost(struct device *dev, struct snd_soc_card *card)
{
	struct snd_soc_dapm_route *routes;
	struct snd_soc_aux_dev *aux;
	const char *bpfx, *apfx;
	int i, j, k, n, nr;

	n = of_count_phandle_with_args(dev->of_node, "apple,boost", NULL);
	if (n <= 0)
		n = 0;
	nr = ARRAY_SIZE(j417_routes);
	for (j = 1; j <= 2; j++)
		nr += n * j417_links[j].num_codecs;
	routes = devm_kcalloc(dev, nr, sizeof(*routes), GFP_KERNEL);
	aux = devm_kcalloc(dev, n ?: 1, sizeof(*aux), GFP_KERNEL);
	if (!routes || !aux)
		return -ENOMEM;
	memcpy(routes, j417_routes, sizeof(j417_routes));
	nr = ARRAY_SIZE(j417_routes);

	for (i = 0; i < n; i++) {
		aux[i].dlc.of_node = of_parse_phandle(dev->of_node, "apple,boost", i);
		if (of_property_read_string(aux[i].dlc.of_node,
					    "sound-name-prefix", &bpfx))
			return dev_err_probe(dev, -EINVAL, "boost without prefix\n");
		for (j = 1; j <= 2; j++) {
			for (k = 0; k < j417_links[j].num_codecs; k++) {
				if (of_property_read_string(j417_links[j].codecs[k].of_node,
							    "sound-name-prefix", &apfx))
					return dev_err_probe(dev, -EINVAL,
							     "amp without prefix\n");
				routes[nr].sink = devm_kasprintf(dev, GFP_KERNEL,
								 "%s SPK", apfx);
				routes[nr].source = devm_kasprintf(dev, GFP_KERNEL,
								   "%s VBST", bpfx);
				if (!routes[nr].sink || !routes[nr].source)
					return -ENOMEM;
				nr++;
			}
		}
	}
	card->aux_dev = aux;
	card->num_aux_devs = n;
	card->dapm_routes = routes;
	card->num_dapm_routes = nr;
	return 0;
}

static int j417_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct snd_soc_card *card;
	struct device_node *mca;
	struct dma_chan *chan;
	int i, ret;

	if (!unsafe_speakers) {
		dev_warn(dev, "speakers not enabled: there is no speaker protection (no limiter, no V/I sense feedback, no crossover), so full scale audio can damage them; boot with snd_soc_j417.unsafe_speakers=1 to enable them anyway\n");
		return -ENODEV;
	}

	/* the knobs are read-only from here on: keep them in range */
	chans = clamp(chans, 1U, 4U);
	if (!slots || slots > 32)
		slots = 16;
	if (rxslot >= slots)
		rxslot = 0;

	card = devm_kzalloc(dev, sizeof(*card), GFP_KERNEL);
	if (!card)
		return -ENOMEM;

	mca = of_parse_phandle(dev->of_node, "apple,mca", 0);
	if (!mca)
		return dev_err_probe(dev, -EINVAL, "missing apple,mca\n");

	/*
	 * SIO only provides the DMA channels once its firmware runs, seconds
	 * later. A card that binds before that never retries, so wait here.
	 */
	chan = of_dma_request_slave_channel(mca, "tx1a");
	if (IS_ERR(chan)) {
		of_node_put(mca);
		return dev_err_probe(dev, PTR_ERR(chan), "no SIO DMA yet\n");
	}
	dma_release_channel(chan);

	/* after the wait, so a deferral does not take the amps' nodes again */
	ret = j417_parse_amps(dev, "apple,port1-amps", &j417_links[1]);
	if (ret)
		return ret;
	ret = j417_parse_amps(dev, "apple,port2-amps", &j417_links[2]);
	if (ret)
		return ret;

	/* The node reference is kept for the card's lifetime. */
	fe_cpus[0].of_node = mca;
	fe_platforms[0].of_node = mca;
	be1_cpus[0].of_node = mca;
	be2_cpus[0].of_node = mca;

	for (i = 0; i < ARRAY_SIZE(j417_links); i++)
		j417_links[i].dai_fmt = j417_dai_fmt();
	/* one data-in pin at a time: the other back end only plays */
	j417_links[1].playback_only = capport != 1;
	j417_links[2].playback_only = capport == 1;
	j417_routes[2].source = capport == 1 ? "I2S1 RX" : "I2S2 RX";

	card->dev = dev;
	card->name = "J417";
	card->owner = THIS_MODULE;
	card->dai_link = j417_links;
	card->num_links = ARRAY_SIZE(j417_links);
	card->late_probe = j417_late_probe;
	ret = j417_parse_boost(dev, card);
	if (ret)
		return ret;
	return devm_snd_soc_register_card(dev, card);
}

static const struct of_device_id j417_of_match[] = {
	{ .compatible = "apple,j417-audio" },
	{ }
};
MODULE_DEVICE_TABLE(of, j417_of_match);

static struct platform_driver j417_driver = {
	.driver = {
		.name = "snd-soc-j417",
		.of_match_table = j417_of_match,
	},
	.probe = j417_probe,
};
module_platform_driver(j417_driver);

MODULE_DESCRIPTION("iPad Pro 11\" 2020 speaker machine driver");
MODULE_LICENSE("Dual MIT/GPL");
