// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Microphones of the 2020 iPad Pro through the AOP audio firmware (service
 * "aop-audio", endpoint 0x29), after Asahi's snd_soc_apple_aop.
 *
 * The five PDM microphones hang off the AOP. The AP tells the AOP audio
 * firmware (iPad8bAudio, AppleAOPAudioFirmware-610.18) what to run with
 * wrapped calls (EPIC 0x20): attach the devices 'pdm0', 'hpai' and 'lpai'
 * (call 0xc3000002), set the PDM configuration with the decimator (property
 * 200 on pdm0, at most 631 bytes), the low power channels (301 on lpai),
 * and switch power with property 202 on hpai ('pw1 ' idle, 'pwrd' on,
 * 'idle' off; 48 bytes). This firmware has no property 210.
 *
 * From 'pw1 ' on the firmware runs the stream through its LEAP DSP block
 * and a DMA shim; the samples reach the AP through SIO channel 0x8d
 * (AOP_LEAP0_RX): five channels of 32 bit float at 48 kHz. The SIO needs
 * a mapping of the shim in its DART for that (device tree).
 *
 * Values from the J417 ADT (audio-pdm2, dc-800000): 800 kHz PDM clock,
 * 24 MHz PDMC/slow/fast clocks, polarity 0x00010001, 2 bytes per sample,
 * decimator 5/5/2 with latency 21 and filter lengths 17/44/84. Stage 1 is
 * a sinc^4 for 5, here computed (round((2^27 - 1) * k / 625)); stages 2
 * and 3 are those of Asahi's table (identical to the ADT's).
 *
 * Which channel is which microphone is not known, and the firmware does
 * no beamforming.
 */
#include <linux/delay.h>
#include <linux/dmaengine.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/platform_device.h>
#include <linux/soc/apple/aop.h>
#include <linux/unaligned.h>
#include <sound/core.h>
#include <sound/initval.h>
#include <sound/dmaengine_pcm.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>

#define FOURCC(a, b, c, d)	((u32)(a) << 24 | (u32)(b) << 16 | (u32)(c) << 8 | (u32)(d))

#define AUDIO_DEV_PDM0		FOURCC('p', 'd', 'm', '0')
#define AUDIO_DEV_HPAI		FOURCC('h', 'p', 'a', 'i')
#define AUDIO_DEV_LPAI		FOURCC('l', 'p', 'a', 'i')

#define CALL_ATTACH_DEVICE	0xc3000002
#define CALL_SET_PROP		0xc3000005

#define PROP_PDM_CONFIG		200
#define PROP_POWER		202
#define PROP_DECIMATOR		210
#define PROP_LPAI_CHANNELS	301

#define PSTATE_OFF		FOURCC('i', 'd', 'l', 'e')
#define PSTATE_IDLE		FOURCC('p', 'w', '1', ' ')
#define PSTATE_ON		FOURCC('p', 'w', 'r', 'd')

#define DECIM_NUM_COEFFS	120

/* The stream the AP reads (ADT "leap-mic"): five channels of float at 48 kHz. */
#define AOP_MIC_CHANNELS	5


/*
 * Stages 2 and 3 of the decimator (22 and 42 coefficients, halves of
 * symmetric FIRs), entries 36..99 of the table in Asahi's aop_audio.rs
 * (Dual MIT/GPL), the same values as in the J417 ADT (dc-800000).
 */
static const s32 aop_mic_stage23[64] = {
	9546, 44876, 133056, 301381, 558234, 866429, 1120863, 1147353,
	738432, -268914, -1887542, -3881134, -5718874, -6625661, -5743688, -2380181,
	3725543, 12206628, 22028339, 31644782, 39330626, 43601964, -1329, -62893,
	-318618, -770400, -1021722, -576072, 322646, 631607, -76800, -679048,
	-82173, 775556, 265150, -895918, -508051, 1015749, 827110, -1113223,
	-1231915, 1167852, 1730941, -1157674, -2333048, 1058391, 3050951, -840062,
	-3905181, 461005, 4928565, 139695, -6179197, -1059358, 7773076, 2480115,
	-9962241, -4805405, 13376338, 9144892, -20116321, -20158372, 43566413, 117165954,
};

struct aop_mic {
	struct device *dev;
	struct apple_aop_service *svc;
	struct dma_chan *chan;
	struct snd_card *card;
	u32 cookie;
};

/*
 * The wrapped calls, without the u32 0 that apple_aop_call() puts first.
 */
struct aop_attach {
	__le32 unk0;		/* 0xffffffff */
	__le32 calltype;
	u8 zero0[16];
	__le32 pad0;
	__le64 len;		/* 0x2c */
	__le32 dev_id;
	__le32 pad1;
} __packed;

struct aop_set_prop_hdr {
	__le32 unk0;		/* 0xffffffff */
	__le32 calltype;
	u8 zero0[16];
	__le32 pad0;
	__le32 len;		/* size of the data + 0x30 */
	__le32 pad1;
	__le32 dev_id;
	__le32 modifier;	/* the property */
	__le32 len2;		/* size of the data */
} __packed;

struct aop_decimator {
	__le32 latency;
	u8 ratio[3];
	u8 pad;
	__le32 filter_lengths;
	__le32 coeff_bulk;	/* 120 */
	__le32 coeffs[DECIM_NUM_COEFFS];
} __packed;

struct aop_pdm_config {
	__le32 bytes_per_sample;
	__le32 clock_source;
	__le32 pdm_frequency;
	__le32 pdmc_frequency;
	__le32 slow_clock_speed;
	__le32 fast_clock_speed;
	__le32 channel_polarity_select;
	u8 unk1;
	__le32 channel_phase_select;
	u8 unk2;
	struct aop_decimator decim;
	__le32 mic_turn_on_time_valid;
	__le32 mic_turn_on_time_ms;
	u8 zero0[16];
	__le32 mic_settle_time_valid;
	__le32 mic_settle_time_ms;
	u8 zero1[69];	/* the firmware takes at most 631 bytes */
} __packed;

struct aop_lpai_channels {
	__le32 enabled;
	__le32 supported;
	__le32 voice_trigger;
	__le32 history;
} __packed;

struct aop_power {
	__le32 dev_id;
	__le32 cookie;
	__le32 unk0;
	u8 zero0[8];
	__le32 target_pstate;
	__le32 unk1;
	u8 zero1[20];
} __packed;

static_assert(sizeof(struct aop_attach) == 0x2c);
static_assert(sizeof(struct aop_set_prop_hdr) == 0x30);
static_assert(sizeof(struct aop_power) == 0x30);
static_assert(sizeof(struct aop_decimator) == 16 + 4 * DECIM_NUM_COEFFS);
static_assert(sizeof(struct aop_pdm_config) == 34 + sizeof(struct aop_decimator) + 32 + 69);

static int aop_mic_wrapped(struct aop_mic *mic, const void *msg, size_t len,
			   const char *what)
{
	u32 rc = 0;
	int ret;

	ret = apple_aop_call(mic->svc, APPLE_AOP_WRAPPED_CALL, msg, len, &rc, NULL, NULL);
	/* attached before (a driver that was bound earlier): the firmware keeps it */
	if (!ret && rc == 0xe00002d5 && !strcmp(what, "attach"))
		return 0;
	if (!ret && rc)
		ret = -EIO;
	if (ret)
		dev_err(mic->dev, "%s: %d (firmware %#x)\n", what, ret, rc);
	return ret;
}

static int aop_mic_attach(struct aop_mic *mic, u32 dev_id)
{
	struct aop_attach msg = {
		.unk0 = cpu_to_le32(0xffffffff),
		.calltype = cpu_to_le32(CALL_ATTACH_DEVICE),
		.len = cpu_to_le64(0x2c),
		.dev_id = cpu_to_le32(dev_id),
	};

	return aop_mic_wrapped(mic, &msg, sizeof(msg), "attach");
}

static int aop_mic_set_prop(struct aop_mic *mic, u32 dev_id, u32 prop,
			    const void *data, size_t len)
{
	struct aop_set_prop_hdr *hdr;
	int ret;

	hdr = kzalloc(sizeof(*hdr) + len, GFP_KERNEL);
	if (!hdr)
		return -ENOMEM;
	hdr->unk0 = cpu_to_le32(0xffffffff);
	hdr->calltype = cpu_to_le32(CALL_SET_PROP);
	hdr->len = cpu_to_le32(len + 0x30);
	hdr->dev_id = cpu_to_le32(dev_id);
	hdr->modifier = cpu_to_le32(prop);
	hdr->len2 = cpu_to_le32(len);
	memcpy(hdr + 1, data, len);
	ret = aop_mic_wrapped(mic, hdr, sizeof(*hdr) + len, "set property");
	kfree(hdr);
	return ret;
}

static int aop_mic_power(struct aop_mic *mic, u32 pstate, u32 unk1)
{
	struct aop_power p = {
		.dev_id = cpu_to_le32(AUDIO_DEV_HPAI),
		.cookie = cpu_to_le32(++mic->cookie),
		.target_pstate = cpu_to_le32(pstate),
		.unk1 = cpu_to_le32(unk1),
	};

	return aop_mic_set_prop(mic, AUDIO_DEV_HPAI, PROP_POWER, &p, sizeof(p));
}

static void aop_mic_decimator(struct aop_decimator *d)
{
	static const u8 sinc4[9] = { 1, 4, 10, 20, 35, 52, 68, 80, 85 };
	int i, n = 0;

	d->latency = cpu_to_le32(21);
	d->ratio[0] = 5;
	/* sinc^4 for 5: 17 taps summing to 2^27 - 1, first half */
	for (i = 0; i < ARRAY_SIZE(sinc4); i++)
		d->coeffs[n++] = cpu_to_le32(DIV_ROUND_CLOSEST_ULL((u64)(BIT(27) - 1) *
								   sinc4[i], 625));
	d->ratio[1] = 5;
	d->ratio[2] = 2;
	d->filter_lengths = cpu_to_le32(0x00542c11);
	d->coeff_bulk = cpu_to_le32(DECIM_NUM_COEFFS);
	for (i = 0; i < 64; i++)
		d->coeffs[n++] = cpu_to_le32(aop_mic_stage23[i]);
}

static int aop_mic_setup(struct aop_mic *mic)
{
	struct aop_lpai_channels lpai = {
		.enabled = cpu_to_le32(0xf),	/* ADT audio-lp-mic-in */
		.supported = cpu_to_le32(0xf),
		.voice_trigger = cpu_to_le32(1),
		.history = cpu_to_le32(0xf),
	};
	struct aop_pdm_config *cfg;
	int ret;

	ret = aop_mic_attach(mic, AUDIO_DEV_PDM0) ?:
	      aop_mic_attach(mic, AUDIO_DEV_HPAI);
	if (!ret)
		ret = aop_mic_attach(mic, AUDIO_DEV_LPAI) ?:
		      aop_mic_set_prop(mic, AUDIO_DEV_LPAI, PROP_LPAI_CHANNELS, &lpai, sizeof(lpai));
	if (ret)
		return ret;

	cfg = kzalloc(sizeof(*cfg), GFP_KERNEL);
	if (!cfg)
		return -ENOMEM;
	cfg->bytes_per_sample = cpu_to_le32(2);
	cfg->clock_source = cpu_to_le32(FOURCC('p', 'l', 'l', ' '));
	cfg->pdm_frequency = cpu_to_le32(800000);
	cfg->pdmc_frequency = cpu_to_le32(24000000);
	cfg->slow_clock_speed = cpu_to_le32(24000000);
	cfg->fast_clock_speed = cpu_to_le32(24000000);
	cfg->channel_polarity_select = cpu_to_le32(0x00010001);
	aop_mic_decimator(&cfg->decim);
	cfg->mic_turn_on_time_valid = cpu_to_le32(1);
	cfg->mic_turn_on_time_ms = cpu_to_le32(20);
	cfg->mic_settle_time_valid = cpu_to_le32(1);
	cfg->mic_settle_time_ms = cpu_to_le32(50);

	/*
	 * The decimator is part of the PDM configuration; the iPad firmware has
	 * no separate decimator property (210 fails with "valuePtr == nullptr").
	 */
	ret = aop_mic_set_prop(mic, AUDIO_DEV_PDM0, PROP_PDM_CONFIG, cfg, sizeof(*cfg));
	kfree(cfg);
	return ret;
}

/*
 * The firmware powers the LEAP block down with a reset pulse while the LEAP
 * clock is stopped (first at its boot). After that the LEAP cores no longer
 * answer on the bus, and the firmware's next power-up hangs the AOP on its
 * first read. Reset the block once more with the clock running before every
 * power-up; the firmware switches clock and power state off again itself.
 * Registers of the T8027 mini-PMGR: LEAP clock mux, power states of the PDM
 * reference clocks (0x50, 0x58), the LEAP clock gate (0xc0), LEAP (0xc8)
 * and the audio shim (0xd0).
 */
#define LEAP_CLKCFG	0x23d240004
#define LEAP_PS		0x23d2840c8

static int aop_mic_leap_reset(struct device *dev)
{
	static const u8 pre[] = { 0x50, 0x58, 0xc0, 0xd0 };
	void __iomem *clk, *blk, *ps;
	u32 v;
	int i, ret;

	clk = ioremap_np(LEAP_CLKCFG, 4);
	blk = ioremap_np(LEAP_PS - 0xc8, 0x100);
	if (!clk || !blk) {
		ret = -ENOMEM;
		goto out;
	}
	ps = blk + 0xc8;

	writel(0x81100000, clk);
	msleep(10);
	/* PDM reference clocks, LEAP clock gate, audio shim */
	for (i = 0; i < ARRAY_SIZE(pre); i++)
		writel((readl(blk + pre[i]) & ~0xf) | 0xf, blk + pre[i]);
	writel((readl(ps) & ~0x30f) | 0xf, ps);
	ret = readl_poll_timeout(ps, v, (v & 0xf0) == 0xf0, 1000, 100000);
	if (ret) {
		dev_err(dev, "LEAP power state did not come up: %#x\n", v);
		goto out;
	}
	msleep(10);
	writel(readl(ps) | BIT(10), ps);
	writel(readl(ps) | BIT(31), ps);
	msleep(1);
	writel(readl(ps) & ~BIT(31), ps);
	writel(readl(ps) & ~BIT(10), ps);
	msleep(10);
out:
	if (clk)
		iounmap(clk);
	if (blk)
		iounmap(blk);
	return ret;
}

static int aop_mic_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params)
{
	struct aop_mic *mic = snd_pcm_substream_chip(substream);
	struct dma_slave_config cfg = {};
	int ret;

	ret = snd_hwparams_to_dma_slave_config(substream, params, &cfg);
	if (ret)
		return ret;
	cfg.src_port_window_size = 4;
	return dmaengine_slave_config(mic->chan, &cfg);
}

static int aop_mic_open(struct snd_pcm_substream *substream)
{
	struct aop_mic *mic = snd_pcm_substream_chip(substream);
	struct snd_dmaengine_dai_dma_data dma_data = {};
	struct snd_pcm_hardware hw = {
		.info = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID |
			SNDRV_PCM_INFO_INTERLEAVED,
		.formats = SNDRV_PCM_FMTBIT_FLOAT_LE,
		.rates = SNDRV_PCM_RATE_48000,
		.rate_min = 48000,
		.rate_max = 48000,
		.channels_min = AOP_MIC_CHANNELS,
		.channels_max = AOP_MIC_CHANNELS,
		.periods_min = 2,
		/* the SIO driver has 32 descriptors per channel */
		.periods_max = 16,
		.period_bytes_min = 256,
		.period_bytes_max = 0x4000,
		.buffer_bytes_max = SIZE_MAX,
		.fifo_size = 16,
	};
	int ret;

	ret = aop_mic_leap_reset(mic->dev);
	if (ret)
		return ret;
	ret = aop_mic_power(mic, PSTATE_IDLE, 0);
	if (ret)
		return ret;
	ret = snd_dmaengine_pcm_refine_runtime_hwparams(substream, &dma_data, &hw, mic->chan);
	if (ret)
		goto off;
	ret = aop_mic_power(mic, PSTATE_ON, 1);
	if (ret)
		goto off;
	substream->runtime->hw = hw;
	ret = snd_dmaengine_pcm_open(substream, mic->chan);
	if (!ret)
		return 0;
	aop_mic_power(mic, PSTATE_IDLE, 1);
off:
	aop_mic_power(mic, PSTATE_OFF, 0);
	return ret;
}

static int aop_mic_close(struct snd_pcm_substream *substream)
{
	struct aop_mic *mic = snd_pcm_substream_chip(substream);

	aop_mic_power(mic, PSTATE_IDLE, 1);
	snd_dmaengine_pcm_close(substream);
	aop_mic_power(mic, PSTATE_OFF, 0);
	return 0;
}

static int aop_mic_prepare(struct snd_pcm_substream *substream)
{
	return 0;
}

static const struct snd_pcm_ops aop_mic_ops = {
	.prepare = aop_mic_prepare,
	.open = aop_mic_open,
	.close = aop_mic_close,
	.hw_params = aop_mic_hw_params,
	.trigger = snd_dmaengine_pcm_trigger,
	.pointer = snd_dmaengine_pcm_pointer,
	.sync_stop = snd_dmaengine_pcm_sync_stop,
};

static void aop_mic_release_chan(void *chan)
{
	dma_release_channel(chan);
}

static int aop_mic_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct snd_pcm *pcm;
	struct aop_mic *mic;
	int ret;

	mic = devm_kzalloc(dev, sizeof(*mic), GFP_KERNEL);
	if (!mic)
		return -ENOMEM;
	mic->dev = dev;

	mic->svc = apple_aop_get_service(dev, "aop-audio");
	if (IS_ERR(mic->svc))
		return dev_err_probe(dev, PTR_ERR(mic->svc), "no AOP service aop-audio\n");

	mic->chan = dma_request_chan(dev, "rx");
	if (IS_ERR(mic->chan))
		return dev_err_probe(dev, PTR_ERR(mic->chan), "no DMA channel\n");
	ret = devm_add_action_or_reset(dev, aop_mic_release_chan, mic->chan);
	if (ret)
		return ret;

	ret = aop_mic_setup(mic);
	if (ret)
		return dev_err_probe(dev, ret, "AOP audio setup failed\n");
	ret = snd_devm_card_new(dev, SNDRV_DEFAULT_IDX1, "AOPMic", THIS_MODULE, 0,
				&mic->card);
	if (ret)
		return ret;
	strscpy(mic->card->driver, "apple-aop-mic", sizeof(mic->card->driver));
	strscpy(mic->card->shortname, "AOP microphones", sizeof(mic->card->shortname));
	strscpy(mic->card->longname, "Apple AOP microphones",
		sizeof(mic->card->longname));

	ret = snd_pcm_new(mic->card, "AOP mic", 0, 0, 1, &pcm);
	if (ret)
		return ret;
	pcm->private_data = mic;
	strscpy(pcm->name, "AOP microphones", sizeof(pcm->name));
	snd_pcm_set_ops(pcm, SNDRV_PCM_STREAM_CAPTURE, &aop_mic_ops);
	snd_pcm_set_managed_buffer_all(pcm, SNDRV_DMA_TYPE_DEV, mic->chan->device->dev,
				       0, 512 * 1024);

	ret = snd_card_register(mic->card);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, mic);
	return 0;
}

static const struct of_device_id aop_mic_of_match[] = {
	{ .compatible = "apple,aop-mic" },
	{ }
};
MODULE_DEVICE_TABLE(of, aop_mic_of_match);

static struct platform_driver aop_mic_driver = {
	.driver = {
		.name = "apple-aop-mic",
		.of_match_table = aop_mic_of_match,
	},
	.probe = aop_mic_probe,
};
module_platform_driver(aop_mic_driver);

MODULE_DESCRIPTION("Apple AOP microphones");
MODULE_LICENSE("Dual MIT/GPL");
