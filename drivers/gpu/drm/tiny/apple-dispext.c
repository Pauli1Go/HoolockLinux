// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Paul Praschl
 *
 * External display of the Apple A12Z (T8027): second display pipe (dispext0),
 * its DART, the Analogix DisplayPort transmitter and the LPDP PHY behind the
 * USB-C port's DisplayPort alternate mode.
 *
 * Everything here was measured on the hardware, following a userspace
 * prototype of the same sequence step by step. The device tree node
 * "apple,t8027-dispext" gives the frame interrupt and the audio DMA channel;
 * the register blocks are still fixed addresses, and the PMGR domains and the
 * video PLL are driven directly, because the chain has to be power cycled as a
 * whole and in a fixed order. Frame buffers are shown in place through the
 * pipe's DART.
 *
 * Nothing in here is specific to one monitor: modes come from the EDID, lane
 * count and rate from the DPCD and from training, timing, video clock and
 * link fill from the mode. What is fixed is what belongs to the iPad.
 */
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dmaengine.h>
#include <sound/core.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/dmaengine_pcm.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/io-pgtable.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/scatterlist.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/of_irq.h>
#include <linux/i2c.h>
#include <linux/io.h>
#include <linux/iosys-map.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/workqueue.h>

#include <drm/drm_atomic_helper.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_gem.h>
#include <drm/drm_prime.h>
#include <drm/drm_edid.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>

#define DRIVER_NAME "apple-dispext"

enum { SEQ_END, SEQ_RMW, SEQ_WR, SEQ_RD, SEQ_SLEEP, SEQ_COND };
struct dispext_seq { u8 op; u16 off; u32 mask; u32 val; };
#include "apple-dispext-seq.h"

#define PIPE_BASE	0x232000000UL	/* reads; writes land only through +0x200000 */
#define PIPE_SIZE	0x400000
#define PIPE_WR		0x200000
#define DART_BASE	0x232704000UL
#define DPTX_BASE	0x232500000UL
#define PHY_BASE	0x232580000UL
#define PMGR_PS		0x23b080300UL	/* power state words, 8 bytes per index */
#define PMGR_PLL	0x23b018000UL	/* video PLL of the external display */
#define PMGR_CLK	0x23b040000UL	/* mux 0x8c, divider 0x90 */
#define PS_FIRST	15		/* DISPEXT_FE, BE, DP_EXT, GP0, GP1, PPP, DSC */
#define PS_LAST		21
#define PS_DP		17

/*
 * Scanout memory. The pipe fetches through its DART (ADT dart-dispext0, stream
 * 0), which this driver runs in translation mode with page tables of its own:
 * the frame buffers the compositor hands over (rendered by the GPU and
 * imported, or dumb buffers) are mapped there and shown in place, no copy, as
 * iOS does it. The kernel's apple-dart driver is not used because the DART
 * sits in the display's power domains, which this driver switches by hand,
 * and loses its state with every power cycle of the chain.
 *
 * Each buffer in use gets a fixed window of the 32 bit address space the pipe
 * can reach.
 */
#define DISPEXT_SLOTS		8
#define DISPEXT_SLOT_BASE	0x10000000u
#define DISPEXT_SLOT_SIZE	0x08000000u	/* 128 MiB, a 5120x2880 buffer is 57 MiB */
/* one zeroed page mapped over a whole window: what the pipe shows while it has no frame */
#define DISPEXT_BLANK_BASE	0x08000000u

/*
 * Lanes the cable carries: two when USB3 shares the connector (multi-function
 * adapters, pin assignment D), four otherwise. 0 = take it from the Type-C
 * controller. Four lanes are untested.
 */
static unsigned int max_lanes;
module_param(max_lanes, uint, 0644);
/* Type-C controller: bus and address of the status register polled for "DP alternate mode active". */
static int hpm_bus;
module_param(hpm_bus, int, 0444);
/* bring-up aid: 0 = map only, 1 = also detect (power, AUX), 2 = everything */
static unsigned int stage = 2;
module_param(stage, uint, 0444);
/* bring-up aid: how far power-on goes (1 domains, 2 reset, 3 PHY init, 4 PHY rate, 5 transmitter) */
static unsigned int pstage = 5;
module_param(pstage, uint, 0444);
/* bring-up aid: pause in ms after each traced power-on step, so that the kernel log can be read out before the next */
static unsigned int pslow;
module_param(pslow, uint, 0444);
#define TRACE(fmt, ...) do { if (pslow) { pr_info("dispext: " fmt "\n", ##__VA_ARGS__); msleep(pslow); } } while (0)
/* symbol errors per 100 ms a freshly trained link may show before it is trained again */
static unsigned int max_link_errors = 100;
module_param(max_link_errors, uint, 0644);
/*
 * The bring-up kernel cannot unload modules. A newer build is loaded under another name after the
 * old one has been retired: it reports the display as gone, powers the chain down and never touches it again.
 */
static bool retire;
module_param(retire, bool, 0444);
/* pauses the userspace prototype had implicitly: after power-off, and between power-on and training */
static unsigned int off_ms = 500;
module_param(off_ms, uint, 0444);
static unsigned int settle_ms = 1000;
module_param(settle_ms, uint, 0444);
/*
 * Pause after each register step of the power-on sequence. The userspace prototype was slow enough to give
 * every reset pulse tens of microseconds; at kernel speed the pulses are nanoseconds.
 */
static unsigned int op_us = 100;
module_param(op_us, uint, 0444);
/*
 * Bring-up switches for the power-on sequence, changeable between attempts:
 * bit 0: start the PHY PLL before the first AUX transfer; bit 1: AUX block set up as in the userspace
 * prototype (retry register bits cleared, all transmitter channels powered) instead of Apple's values.
 */
static unsigned int compat = 3;	/* Apple's AUX values alone gave no answer from the sink */
module_param(compat, uint, 0444);
static bool force_connected;
module_param(force_connected, bool, 0644);
/*
 * The parameters above that change the power-on sequence, its pauses or the
 * retire state are read-only at runtime (set them at load time): changed
 * under a running chain they could leave it fetching from buffers that are
 * already released, or stretch an enable far beyond its deadline.
 */

struct dispext {
	struct drm_device drm;
	struct drm_simple_display_pipe pipe;
	struct drm_connector connector;
	void __iomem *d, *dart, *t, *p, *ps, *pll, *clk;
	/* DART page tables and the buffers mapped through them, under lock */
	struct io_pgtable_cfg pgt_cfg;
	struct io_pgtable_ops *pgt;
	bool dart_on;
	void *blank;
	struct dispext_slot {
		struct drm_gem_object *obj;
		size_t size;
		u64 used;
	} slots[DISPEXT_SLOTS];
	int front;			/* slot the pipe shows, -1: none */
	u64 use_count;
	u32 surface;			/* address and line length the pipe was last given */
	/*
	 * Tear free: the pipe takes a new address the moment it is committed, so
	 * the frame interrupt writes it, in the vertical blank (as apple-h11p).
	 */
	int irq;
	bool irq_on;
	spinlock_t flip_lock;
	bool flip_pending;
	u32 flip_surface, flip_stride;
	struct completion flip_done;
	unsigned int missed_irqs;
	/* audio: SIO channel into the transmitter's FIFO, see dispext_audio_hw_start() */
	struct dma_chan *audio_chan;
	struct snd_card *card;
	bool audio_on;
	unsigned int power_gen;	/* counts power cycles of the chain */
	unsigned int audio_hw_rate, audio_hw_link;
	struct device *audio_dev;
	struct snd_pcm_substream *substream;
	int cards_alive;
	bool audio_gone;
	unsigned int audio_rate, audio_channels;
	struct mutex lock;		/* hardware state */
	struct delayed_work hpd_work;
	struct i2c_adapter *hpm;
	bool powered, connected, running, usb3;
	u8 caps[16];
	u8 rate, lanes;
	u32 stride, width, height;	/* of the running scanout */
	int link_errors;
	/* end of the current enable, under lock; 0: none, see dispext_expired() */
	ktime_t deadline;
};

static struct dispext *to_dispext(struct drm_device *drm)
{
	return container_of(drm, struct dispext, drm);
}

/*
 * An enable (also the one system resume does) runs inside an atomic commit
 * with the modeset locks held. Link training with its power cycles must not
 * hold it longer than this; afterwards every AUX wait gives up at once and
 * the enable fails as a link that does not train.
 */
#define DISPEXT_ENABLE_TIMEOUT_MS	15000

static bool dispext_expired(struct dispext *x)
{
	return x->deadline && ktime_after(ktime_get(), x->deadline);
}

static void rmw(void __iomem *a, u32 mask, u32 val)
{
	writel((readl(a) & ~mask) | val, a);
}

static u32 pr(struct dispext *x, u32 off) { return readl(x->d + off); }
static void pw(struct dispext *x, u32 off, u32 v) { writel(v, x->d + PIPE_WR + off); }

static void dispext_replay(struct dispext *x, const struct dispext_seq *s)
{
	for (; s->op != SEQ_END; s++) {
		switch (s->op) {
		case SEQ_COND:
			if ((readl(x->p + s->off) & s->mask) == s->val)
				s++;	/* condition already met: skip the next operation */
			break;
		case SEQ_RMW: rmw(x->p + s->off, s->mask, s->val); break;
		case SEQ_WR: writel(s->val, x->p + s->off); break;
		case SEQ_RD: readl(x->p + s->off); break;
		case SEQ_SLEEP: usleep_range(s->val * 1000, s->val * 1000 + 200); break;
		}
		if (op_us)
			usleep_range(op_us, op_us + 50);
	}
}

/* ---- power ---- */

static void dispext_drive_levels(struct dispext *x);

static bool dispext_domains_on(struct dispext *x)
{
	return ((readl(x->ps + 8 * PS_DP) >> 4) & 0xf) == 0xf;
}

static void dispext_irq_stop(struct dispext *x);
static void dispext_audio_hw_start(struct dispext *x);
static void dispext_audio_remove(struct dispext *x);
static void dispext_audio_hotplug(struct dispext *x);
static void dispext_audio_stream_stop(struct dispext *x);

static void dispext_power_off(struct dispext *x)
{
	int i;

	/* Any access to the chain with its domains off hangs the SoC. */
	if (!dispext_domains_on(x))
		goto out;
	TRACE("power off");
	dispext_audio_stream_stop(x);
	dispext_irq_stop(x);
	writel(0xff, x->t + 0x720);
	rmw(x->p + 0x200, 0x8000, 0);
	rmw(x->p + 0x200, 3, 3);
	rmw(x->p + 0x160, 3 << 28, 0);
	for (i = PS_LAST; i >= PS_FIRST; i--) {
		void __iomem *a = x->ps + 8 * i;
		int n;

		rmw(a, 0xf, 0);
		/* wait for the actual state: touching the chain while a domain is still on its way hangs */
		for (n = 0; n < 500 && ((readl(a) >> 4) & 0xf); n++)
			usleep_range(1000, 1200);
		msleep(10);
	}
	msleep(off_ms);
out:
	x->power_gen++;
	/* also when someone else switched the domains off: nothing may touch the chain on the strength of these */
	WRITE_ONCE(x->irq_on, false);
	x->flip_pending = false;
	x->audio_on = false;
	x->dart_on = false;
	x->powered = false;
	x->running = false;
}

static void tw(struct dispext *x, u32 off, u32 mask, u32 val)
{
	rmw(x->t + off, mask, val);
	if (op_us)
		usleep_range(op_us, op_us + 50);
}

static void dispext_phy_lanes_off(struct dispext *x)
{
	int i;

	for (i = 0; i < 4; i++)
		rmw(x->p + 0x104 + 4 * i, 0, 0x100);
}

/*
 * Power, transmitter and PHY up to a working AUX channel, in the order of
 * Apple's controller (its power-on, then its AUX setup). No link rate
 * yet: all lanes off, serdes FIFO and link clock domain held in reset.
 */
static int dispext_power_on(struct dispext *x)
{
	int i, n;

	for (i = PS_FIRST; i <= PS_LAST; i++) {
		void __iomem *a = x->ps + 8 * i;

		TRACE("domain %d is %08x, switching on", i, readl(a));
		rmw(a, 0, 0xf);
		usleep_range(1000, 1200);
		for (n = 0; n < 500 && ((readl(a) >> 4) & 0xf) != 0xf; n++)
			usleep_range(1000, 1200);
		if (((readl(a) >> 4) & 0xf) != 0xf) {
			drm_err(&x->drm, "power domain %d does not come up\n", i);
			return -ETIMEDOUT;
		}
	}
	msleep(20);
	rmw(x->ps + 8 * PS_DP, 0, BIT(31));
	msleep(5);
	rmw(x->ps + 8 * PS_DP, BIT(31), 0);
	msleep(5);

	tw(x, 0x18, 0, 1);
	tw(x, 0x18, 0, 0x60);
	tw(x, 0x1c, 0, 0x87);
	tw(x, 0x1c, 0, 0x10);
	tw(x, 0x2c, ~0, 0);
	tw(x, 0x44, ~0, 0);
	tw(x, 0x608, ~0, 0);
	tw(x, 0x60c, ~0, 0);
	tw(x, 0x6c4, ~0, 0x1a5e);
	tw(x, 0x720, ~0, 0xef);
	msleep(5);
	dispext_replay(x, dispext_phy_init);
	/*
	 * The PHY PLL has to run for AUX: with the rate left for later (Apple's
	 * order, tried on the hardware) the sink did not answer. Training sets the
	 * rate again with the FIFO held in reset.
	 */
	if (compat & 1) {
		dispext_replay(x, dispext_phy_rate_14);
		for (n = 0; n < 200 && !(readl(x->p + 0x210) & 0x200); n++)
			usleep_range(1000, 1200);
	}
	dispext_phy_lanes_off(x);
	tw(x, 0x684, ~0, 0);
	tw(x, 0x20, 0, 0x200);
	tw(x, 0x720, 0x20, 0);
	tw(x, 0x18, 1, 0);
	/* AUX block: interrupts cleared, block reset pulse, no hardware retries, AUX powered */
	tw(x, 0x3dc, ~0, 3);
	tw(x, 0x1c, 0, 4);
	tw(x, 0x788, ~0, 0x80);
	if (compat & 2) {
		tw(x, 0x390, 7, 0);
		tw(x, 0x720, ~0, 0xc0);
	} else {
		tw(x, 0x390, ~0, 0x18);
		tw(x, 0x720, 0x10, 0);
	}
	tw(x, 0x1c, 4, 0);
	tw(x, 0x7a4, ~0, 0);
	tw(x, 0x7a0, ~0, 0);
	tw(x, 0x608, 0x30, 0x30);	/* hot plug input forced on: the Type-C controller is what tells us */
	x->powered = true;
	x->running = false;
	return 0;
}

/*
 * Drive levels as Apple's PHY driver programs them (setDriveSettingsGated,
 * initTrainingTable). The external PHY has no calibration table in the device
 * tree, so every swing/pre-emphasis level uses the driver's default: margin
 * 0.5, no de-emphasis. The register values follow from the impedance
 * calibration code. Left at reset (0) the lanes run at full amplitude, which
 * gave links with tens of thousands of symbol errors per second.
 * All values in quarters.
 */
static void dispext_drive_levels(struct dispext *x)
{
	u32 v = readl(x->p + 0x13c);
	u32 code = (v & BIT(12)) ? v & 0x3f : (v >> 6) & 0x3f;
	u32 legs = code + 18;
	u32 m = (legs * 4 / 2 * 2 + 1) / 2;	/* legs * 0.5 + 0.125, floored to quarters */
	u32 g0 = min(m / 4, code) * 4, r = m - g0, g1, g2, f1, f2, lane;
	int i;

	g1 = min(r / 4, 6u) * 4;
	r -= g1;
	g2 = min(r / 4, 10u) * 4;
	r -= g2;
	if (r >= 2) {
		g0 += 2;
		r -= 2;
	}
	f1 = min(r, 3u);
	r -= f1;
	f2 = min(r, 3u);
	lane = (g0 / 2) | (g1 + f1) << 16 | (g2 + f2) << 24;
	rmw(x->p + 0x15c, 0x003f3f0f, 0);
	for (i = 0; i < 4; i++)
		rmw(x->p + 0x104 + 4 * i, 0x3f3f003f, lane);
	drm_dbg(&x->drm, "calibration code %u, lane drive word %08x\n", code, lane);
}

/* ---- AUX ---- */

static int dispext_aux_once(struct dispext *x, u8 cmd, u32 addr, const u8 *out, u8 *in, int len, u8 *reply)
{
	bool rd = cmd & 1;
	u32 sta, ints;
	int i, cnt;

	writel(0x200, x->t + 0x790);
	if (!rd)
		for (i = 0; i < len; i++)
			writel(out[i], x->t + 0xc00 + 4 * i);
	writel(len ? (len - 1) & 0xff : 0, x->t + 0x794);
	writel(addr & 0xff, x->t + 0x798);
	writel((addr >> 8) & 0xff, x->t + 0x79c);
	writel(cmd << 4 | ((addr >> 16) & 0xf), x->t + 0x7a0);
	writel(3, x->t + 0x3dc);
	rmw(x->t + 0x7a4, 2, len ? 0 : 2);
	rmw(x->t + 0x7a4, 0, 1);
	for (i = 0; i < 500 && (readl(x->t + 0x7a4) & 1) && !dispext_expired(x); i++)
		usleep_range(1000, 1200);
	sta = readl(x->t + 0x780);
	ints = readl(x->t + 0x3dc);
	*reply = readl(x->t + 0x78c);
	writel(3, x->t + 0x3dc);
	if (readl(x->t + 0x7a4) & 1) {
		rmw(x->t + 0x7a4, 1, 0);
		return -ETIMEDOUT;
	}
	if ((sta & 0xf) || (ints & 1))
		return -EIO;
	if (!rd)
		return len;
	cnt = min_t(int, len, readl(x->t + 0x790) & 0x1ff);
	for (i = 0; i < cnt; i++)
		in[i] = readl(x->t + 0xc00 + 4 * i);
	return cnt;
}

static int dispext_aux(struct dispext *x, u8 cmd, u32 addr, const u8 *out, u8 *in, int len)
{
	int ret = -EIO, k;
	u8 reply = 0;

	for (k = 0; k < 8; k++) {
		if (k && dispext_expired(x))
			return -ETIMEDOUT;
		ret = dispext_aux_once(x, cmd, addr, out, in, len, &reply);
		if (ret >= 0 && !(reply & 0xf))
			return ret;
		if (ret >= 0)
			ret = -EAGAIN;	/* NACK or DEFER */
		usleep_range(2000, 2500);
	}
	return ret;
}

static int dpcd_read(struct dispext *x, u32 addr, u8 *buf, int n)
{
	int done = 0, ret;

	while (done < n) {
		ret = dispext_aux(x, 0x9, addr + done, NULL, buf + done, min(16, n - done));
		if (ret <= 0)
			return ret < 0 ? ret : -EIO;
		done += ret;
	}
	return 0;
}

static int dpcd_write(struct dispext *x, u32 addr, const u8 *buf, int n)
{
	int ret = dispext_aux(x, 0x8, addr, buf, NULL, n);

	return ret < 0 ? ret : 0;
}

/* EDID through I2C over AUX, address 0x50 */
static int dispext_edid_block(void *data, u8 *buf, unsigned int block, size_t len)
{
	struct dispext *x = data;
	u8 off = block * EDID_LENGTH, dummy, seg = block >> 1;
	size_t done = 0;
	int ret;

	if (!x->powered)
		return -ENODEV;
	if (seg)
		dispext_aux(x, 0x4, 0x30, &seg, NULL, 1);
	ret = dispext_aux(x, 0x4, 0x50, &off, NULL, 1);
	if (ret < 0)
		return ret;
	while (done < len) {
		ret = dispext_aux(x, 0x5, 0x50, NULL, buf + done, min_t(size_t, 16, len - done));
		if (ret <= 0)
			return ret < 0 ? ret : -EIO;
		done += ret;
	}
	dispext_aux_once(x, 0x1, 0x50, NULL, &dummy, 0, &dummy);	/* stop */
	return 0;
}

/* ---- link ---- */

/*
 * Answer the sink's adjust request the way Apple does: one level for all lanes
 * (the highest requested, swing lowered while swing + pre-emphasis > 3), "max
 * reached" at level 3. The default table drives every level the same, so the
 * PHY registers do not change.
 */
static void dispext_adjust(struct dispext *x, const u8 *st, u8 lanes)
{
	u8 sw = 0, pre = 0, buf[4];
	int i;

	for (i = 0; i < lanes; i++) {
		u8 a = (st[4 + i / 2] >> (4 * (i % 2))) & 0xf;

		sw = max_t(u8, sw, a & 3);
		pre = max_t(u8, pre, a >> 2);
	}
	while (sw + pre > 3)
		sw--;
	for (i = 0; i < lanes; i++)
		buf[i] = sw | (sw == 3 ? 4 : 0) | pre << 3 | (pre == 3 ? 0x20 : 0);
	dpcd_write(x, 0x103, buf, lanes);
}

/*
 * Link rate, lane count and training in the order of Apple's driver
 * (IODisplayPortFamily state machine, its link controller and training
 * pattern steps): the sink is told first, the serdes FIFO and link clock
 * domain are held in reset while the PHY changes rate and the lane count is
 * set, and the PHY lanes are switched on only once TPS1 is running.
 */
static int dispext_train(struct dispext *x, u8 rate, u8 lanes)
{
	const struct dispext_seq *rs = rate == 0x14 ? dispext_phy_rate_14 :
				       rate == 0x0a ? dispext_phy_rate_0a : dispext_phy_rate_06;
	u8 st[6], buf[5], delay = x->caps[14] & 0x7f;
	bool tps3 = x->caps[2] & 0x40, ok = false;
	int i, k, n, ret;

	/* rate */
	buf[0] = rate;
	ret = dpcd_write(x, 0x100, buf, 1);
	if (ret)
		return ret;
	tw(x, 0x1c, 0, 0x83);
	dispext_phy_lanes_off(x);
	dispext_replay(x, rs);
	for (n = 0; n < 200 && !(readl(x->p + 0x210) & 0x200); n++)
		usleep_range(1000, 1200);
	if (!(readl(x->p + 0x210) & 0x200))
		drm_warn(&x->drm, "PHY PLL not locked (%08x)\n", readl(x->p + 0x210));

	/* lane count */
	buf[0] = lanes;
	dpcd_write(x, 0x101, buf, 1);
	tw(x, 0x1c, 0, 0x83);
	tw(x, 0x684, ~0, lanes);
	tw(x, 0x720, (1u << lanes) - 1, 0);
	tw(x, 0x20, 0x200, 0);
	tw(x, 0x18, 0, 2);
	tw(x, 0x18, 2, 0);
	tw(x, 0x1c, 3, 0);

	/* enhanced framing, no downspread, 8b/10b */
	if (x->caps[2] & 0x80) {
		buf[0] = lanes | 0x80;
		dpcd_write(x, 0x101, buf, 1);
		tw(x, 0x60c, 0, 8);
	}
	buf[0] = 0;
	buf[1] = 1;
	dpcd_write(x, 0x107, buf, 2);

	/* clock recovery; the T8027 enters TPS1 as pattern 1, 2, 1 (5 ms apart) */
	writel(0x21, x->t + 0x688);
	msleep(5);
	writel(0x22, x->t + 0x688);
	msleep(5);
	writel(0x21, x->t + 0x688);
	for (i = 0; i < 4; i++)
		rmw(x->p + 0x104 + 4 * i, 0x100, i < lanes ? 0 : 0x100);
	dispext_drive_levels(x);
	memset(buf, 0, sizeof(buf));
	buf[0] = 0x21;
	dpcd_write(x, 0x102, buf, 1 + lanes);
	for (k = 0; k < 5 && !ok; k++) {
		usleep_range(1000 + 4000 * delay, 1500 + 4000 * delay);
		ret = dpcd_read(x, 0x202, st, 6);
		if (ret)
			return ret;
		ok = true;
		for (i = 0; i < lanes; i++)
			if (!((st[i / 2] >> (4 * (i % 2))) & 1))
				ok = false;
		if (ok)
			break;
		dispext_adjust(x, st, lanes);
	}
	if (!ok)
		goto fail;

	/* channel equalization */
	writel(tps3 ? 0x23 : 0x22, x->t + 0x688);
	buf[0] = tps3 ? 0x23 : 0x22;
	dpcd_write(x, 0x102, buf, 1);
	ok = false;
	for (k = 0; k < 6 && !ok; k++) {
		usleep_range(1000 + 4000 * delay, 1500 + 4000 * delay);
		ret = dpcd_read(x, 0x202, st, 6);
		if (ret)
			return ret;
		ok = st[2] & 1;
		for (i = 0; i < lanes; i++)
			if (((st[i / 2] >> (4 * (i % 2))) & 7) != 7)
				ok = false;
		if (!ok)
			dispext_adjust(x, st, lanes);
	}
fail:
	buf[0] = 0;
	dpcd_write(x, 0x102, buf, 1);
	writel(0, x->t + 0x688);
	usleep_range(2000, 2500);
	if (!ok)
		return -EAGAIN;
	x->rate = rate;
	x->lanes = lanes;
	return 0;
}

/*
 * Symbol errors the sink counts in 100 ms on the worst active lane. Training
 * results vary from run to run on this PHY (measured: a few errors per second
 * or more than 30000), so a trained link is measured before it is used.
 */
static int dispext_link_errors(struct dispext *x)
{
	u8 buf[8];
	int i, worst = 0;

	if (dpcd_read(x, 0x210, buf, 8))	/* reading clears the counters */
		return -EIO;
	msleep(100);
	if (dpcd_read(x, 0x210, buf, 8))
		return -EIO;
	for (i = 0; i < x->lanes; i++) {
		int n = buf[2 * i] | (buf[2 * i + 1] & 0x7f) << 8;

		if (buf[2 * i + 1] & 0x80)
			worst = max(worst, n);
	}
	return worst;
}

static u8 dispext_max_rate(struct dispext *x)
{
	return x->caps[1] >= 0x14 ? 0x14 : x->caps[1] >= 0x0a ? 0x0a : 0x06;
}

static u8 dispext_max_lanes(struct dispext *x)
{
	u8 n = min_t(u8, x->caps[2] & 0x1f, max_lanes ? max_lanes : x->usb3 ? 2 : 4);

	return n >= 4 ? 4 : n >= 2 ? 2 : 1;
}

/* bits per second the link carries with the given parameters (8b/10b) */
static u64 dispext_link_bps(u8 rate, u8 lanes)
{
	return (u64)rate * 27000000ULL * 8 * lanes;
}

/* Power up (from a power cycle: the chain does not take a second start) and train at one setting. */
static int dispext_link_try(struct dispext *x, u8 rate, u8 lanes)
{
	int try, ret = -EIO;

	for (try = 0; try < 3; try++) {
		if (try && dispext_expired(x))
			return ret;
		dispext_power_off(x);
		msleep(100);
		ret = dispext_power_on(x);
		if (ret)
			return ret;
		msleep(settle_ms);
		ret = dpcd_read(x, 0, x->caps, 16);
		if (ret)
			continue;
		ret = dispext_train(x, rate, lanes);
		if (!ret)
			return 0;
	}
	return ret;
}

/* ---- video clock ---- */

static int pmgr_wait(void __iomem *a, u32 bit)
{
	int n;

	for (n = 0; n < 200 && (readl(a) & bit); n++)
		usleep_range(1000, 1200);
	return (readl(a) & bit) ? -ETIMEDOUT : 0;
}

/*
 * Video PLL: out = 24 MHz * (fb + frac / 65536) / (pre * post), then the clock
 * divider. Apple's table (AppleT8027PMGR) has five rates and is used for
 * those; other rates are computed the same way inside the VCO range the table
 * spans (1188 to 1782 MHz), with the post dividers it uses (up to 7). The
 * transmitter takes two pixels per clock: hz is half the pixel clock.
 */
struct dispext_pll {
	u32 hz, fb, post, div, frac, cfg;
};

static const struct dispext_pll dispext_pll_table[] = {
	{ 148500000, 0x4a, 2, 6, 0x4000, 0x27 },
	{  74250000, 0x37, 3, 6, 0xb000, 0x26 },
	{  27000000, 0x3f, 7, 8, 0x0000, 0x27 },
	{  25000000, 0x3a, 7, 8, 0x5555, 0x26 },
	{ 297000000, 0x31, 2, 2, 0x8000, 0x26 },
};

static int dispext_pll_calc(u32 hz, struct dispext_pll *pll)
{
	u32 post, div;
	u64 vco, best = 0, t;
	int i;

	for (i = 0; i < ARRAY_SIZE(dispext_pll_table); i++) {
		if (dispext_pll_table[i].hz == hz) {
			*pll = dispext_pll_table[i];
			return 0;
		}
	}
	for (div = 2; div <= 16 && !best; div += 2) {
		for (post = 1; post <= 7; post++) {
			vco = (u64)hz * div * post;
			if (vco < 1188000000ULL || vco > 1782000000ULL)
				continue;
			if (vco > best) {
				best = vco;
				pll->post = post;
				pll->div = div;
			}
		}
	}
	if (!best)
		return -EINVAL;
	t = div64_u64(best << 16, 24000000);
	pll->hz = hz;
	pll->fb = t >> 16;
	pll->frac = t & 0xffff;
	/* loop setting: Apple's table has 0x27 for a VCO of 1512 MHz and up, 0x26 below */
	pll->cfg = best >= 1500000000ULL ? 0x27 : 0x26;
	return 0;
}

static int dispext_video_clock(struct dispext *x, u32 hz)
{
	void __iomem *A = x->clk + 0x8c, *B = x->clk + 0x90, *PL = x->pll;
	struct dispext_pll pll;
	int ret = dispext_pll_calc(hz, &pll);

	if (ret)
		return ret;
	writel((readl(A) & 0xf0ffffff) | 0x80001000, A);
	pmgr_wait(A, BIT(30));
	writel((readl(B) & 0xfffffc00) | 1 << 1 | 0xa0001000, B);
	pmgr_wait(B, BIT(30));
	if (pll.frac) {
		writel((readl(PL + 0x1c) & 0xffff0000) | pll.frac, PL + 0x1c);
		rmw(PL + 0x18, 0, 0x800);
	} else {
		rmw(PL + 0x18, 0x800, 0);
		rmw(PL + 0x1c, 0xffff, 0);
	}
	writel((readl(PL + 8) & 0xffffe080) | 1 << 8 | pll.cfg, PL + 8);
	writel(0x20000000 | pll.fb << 16 | 1 << 8 | (pll.post - 1), PL);
	rmw(PL + 0x24, 0x20000, pll.frac ? 0x20000 : 0);
	pmgr_wait(PL, BIT(25));
	rmw(PL, 0, BIT(31));
	pmgr_wait(PL, BIT(25));
	usleep_range(2000, 2500);
	writel((readl(A) & 0xf0ffffff) | 8 << 24 | 0x80001000, A);
	pmgr_wait(A, BIT(30));
	writel((readl(B) & 0xfffffc00) | pll.div << 1 | 0xa0001000, B);
	return pmgr_wait(B, BIT(30));
}

/* ---- transmitter video, pipe ---- */

struct dispext_timing {
	u32 hz, ht, ha, hs, hb, hf, vt, va, vs, vb, vf, pol;
};

static void dispext_timing_from_mode(const struct drm_display_mode *m, struct dispext_timing *tm)
{
	tm->hz = m->clock * 1000;
	tm->ht = m->htotal;
	tm->ha = m->hdisplay;
	tm->hf = m->hsync_start - m->hdisplay;
	tm->hs = m->hsync_end - m->hsync_start;
	tm->hb = m->htotal - m->hsync_end;
	tm->vt = m->vtotal;
	tm->va = m->vdisplay;
	tm->vf = m->vsync_start - m->vdisplay;
	tm->vs = m->vsync_end - m->vsync_start;
	tm->vb = m->vtotal - m->vsync_end;
	tm->pol = (m->flags & DRM_MODE_FLAG_NVSYNC ? 2 : 0) | (m->flags & DRM_MODE_FLAG_NHSYNC ? 1 : 0);
}

/* Transmitter video part as Apple's prepareVideoLink and startVideoLink write it for RGB. */
static void dispext_video_start(struct dispext *x, const struct dispext_timing *tm, unsigned int bpc)
{
	static const u32 off[] = { 0x48, 0x4c, 0x50, 0x54, 0x58, 0x5c, 0x60, 0x64, 0x68, 0x6c };
	const u32 val[] = { tm->vt, tm->va, tm->vf, tm->vs, tm->vb, tm->ht, tm->ha, tm->hf, tm->hs, tm->hb };
	u32 depth = (bpc - 6) / 2;	/* 6, 8, 10, 12 -> 0..3 */
	u64 sym = (u64)x->rate * 27000000, r;
	int i;

	writel(0, x->t + 0x2c);
	rmw(x->t + 0x44, 0x10, 0);
	rmw(x->t + 0x18, 0x60, 0);
	rmw(x->t + 0x20, 0, 0x100);
	rmw(x->t + 0x890, 1, 0);
	rmw(x->t + 0x44, 7, tm->pol);	/* bit 1: vertical sync negative (emulated), bit 0 taken as horizontal */
	for (i = 0; i < ARRAY_SIZE(off); i++)
		writel(val[i], x->t + off[i]);
	rmw(x->t + 0x44, 0, 0x10);

	/* VSC SDP: pixel encoding RGB, component depth */
	writel(0x13050700, x->t + 0x2004);
	for (i = 0x2010; i < 0x2030; i += 4)
		writel(i == 0x2020 ? depth << 8 | 5 : 0, x->t + i);
	rmw(x->t + 0x2000, 0, 5);
	for (i = 0; i < 50 && !readl(x->t + 0x3c4); i++)
		usleep_range(1000, 1200);
	/* MISC1 bit 6 (colour from the VSC SDP), MISC0 depth; input format: depth, RGB, full range */
	rmw(x->t + 0x28, 0x1ffff00, 0x1000000 | (0x4000 | depth << 5) << 8);
	rmw(x->t + 0x28, 0x80, 0);
	rmw(x->t + 0x24, 0xb7, depth << 4);
	rmw(x->t + 0x60c, 4, 0);
	writel(0, x->t + 0x70c);
	writel(0x80, x->t + 0x710);
	writel(0, x->t + 0x714);
	/* share of the link the stream fills, 16.16: low half r / 2, high half r * 0.512 */
	r = div64_u64((u64)tm->hz * bpc * 3 * 65536 + sym * x->lanes * 4, sym * x->lanes * 8);
	writel((u32)(r * 512 / 1000) << 16 | (u32)(r >> 1), x->t + 0x6e4);

	writel(div64_u64(sym * tm->ht, tm->hz) + 1, x->t + 0x160);
	rmw(x->t + 0x6c0, 0, 0x60);
	writel(tm->ha, x->t + 0x78);
	writel(tm->hf, x->t + 0x7c);
	writel(0x10, x->t + 0x3c4);
	rmw(x->t + 0x3e0, 0, 0x10);
	rmw(x->p + 0x03c, 0, 2);
	rmw(x->t + 0x20, 0, 0x80);
	rmw(x->t + 0x608, 0, 2);
	msleep(100);
}

/* ---- DART (t8020 type) in front of the pipe ---- */

#define DART_STREAM_COMMAND	0x20
#define DART_STREAM_SELECT	0x34
#define DART_ERROR		0x40
#define DART_ERROR_ADDR_LO	0x50
#define DART_STREAMS_ENABLE	0xfc
#define DART_TCR		0x100
#define DART_TTBR		0x200
#define DART_STREAMS		16
#define DART_CONFIG		0x60
/*
 * Streams that get the tables: 0 is the pipe's fetch (ADT mapper-dispext0).
 * Stream 4 would be Apple's register write engine (PIODMA), not used here.
 */
#define DART_SIDS		0x1
#define DART_BYPASS_SIDS	0x8002	/* ADT dart-dispext0 "bypass": streams 1 and 15 pass through */

/*
 * Apple's device tree marks this DART "uncacheable-page-tables": it reads its
 * tables from memory, not through the CPU caches, while io-pgtable-dart writes
 * them through the cache. So after every change the tables are cleaned to
 * memory (the DMA API does that for a device that is not coherent) before the
 * TLB is flushed. Three levels at most, a handful of pages.
 */
static void dispext_table_sync(struct dispext *x, phys_addr_t table, int levels)
{
	u64 *e = phys_to_virt(table);
	int i;

	if (levels > 1)
		for (i = 0; i < SZ_16K / 8; i++)
			if (e[i] & 1)
				dispext_table_sync(x, e[i] & GENMASK_ULL(35, 14), levels - 1);
	dma_sync_single_for_device(x->drm.dev, table, SZ_16K, DMA_TO_DEVICE);
}

static void dispext_dart_flush(struct dispext *x)
{
	u32 v;

	/* n_levels counts the TTBR register as a level */
	dispext_table_sync(x, x->pgt_cfg.apple_dart_cfg.ttbr[0], x->pgt_cfg.apple_dart_cfg.n_levels - 1);

	if (!x->dart_on)
		return;
	writel(DART_SIDS, x->dart + DART_STREAM_SELECT);
	writel(BIT(20), x->dart + DART_STREAM_COMMAND);
	if (readl_poll_timeout(x->dart + DART_STREAM_COMMAND, v, !(v & BIT(2)), 10, 10000))
		drm_warn(&x->drm, "DART does not finish the TLB flush (%08x)\n", v);
}

/* Faults the pipe ran into (nothing mapped where it fetched). Under lock, chain powered. */
static void dispext_dart_check(struct dispext *x)
{
	u32 err;

	if (!x->dart_on)
		return;
	err = readl(x->dart + DART_ERROR);
	if (!(err & BIT(31)))
		return;
	drm_warn(&x->drm, "DART fault %08x at %#x\n", err, readl(x->dart + DART_ERROR_ADDR_LO));
	writel(err, x->dart + DART_ERROR);
}

/* After every power-on of the chain: no stream translates or bypasses, then stream 0 gets our tables. */
static void dispext_dart_start(struct dispext *x)
{
	int i;

	for (i = 0; i < DART_STREAMS; i++) {
		u32 tcr = readl(x->dart + DART_TCR + 4 * i);

		/* pass-through streams keep their address byte (bits 23:16), everything else is off */
		writel(DART_BYPASS_SIDS & BIT(i) ? (tcr & 0x00ff0000) | BIT(8) : 0, x->dart + DART_TCR + 4 * i);
	}
	for (i = 0; i < DART_STREAMS * 4; i++)
		writel(0, x->dart + DART_TTBR + 4 * i);
	writel(~0, x->dart + DART_STREAMS_ENABLE);
	writel(readl(x->dart + DART_ERROR), x->dart + DART_ERROR);
	if (readl(x->dart + DART_CONFIG) & BIT(15))
		drm_warn(&x->drm, "DART is locked (%08x)\n", readl(x->dart + DART_CONFIG));
	for (i = 0; i < DART_STREAMS; i++)
		if (DART_SIDS & BIT(i))
			writel(BIT(31) | x->pgt_cfg.apple_dart_cfg.ttbr[0] >> 12, x->dart + DART_TTBR + 16 * i);
	x->dart_on = true;
	dispext_dart_flush(x);
	for (i = 0; i < DART_STREAMS; i++)
		if (DART_SIDS & BIT(i))
			writel(BIT(7), x->dart + DART_TCR + 4 * i);
}

/* io-pgtable-dart maps and unmaps at most to the end of one leaf table (32 MiB) per call. */
static void dispext_iova_unmap(struct dispext *x, u32 iova, size_t size)
{
	struct iommu_iotlb_gather gather;
	size_t n;

	iommu_iotlb_gather_init(&gather);
	while (size) {
		n = x->pgt->unmap_pages(x->pgt, iova, SZ_16K, size / SZ_16K, &gather);
		if (!n) {
			drm_warn(&x->drm, "DART tables: %zu bytes at %#x were not mapped\n", size, iova);
			break;
		}
		iova += n;
		size -= n;
	}
	dispext_dart_flush(x);
}

static int dispext_iova_map(struct dispext *x, u32 iova, phys_addr_t pa, size_t size, size_t *done)
{
	size_t n;
	int ret;

	while (size) {
		n = 0;
		/* the pipe only reads; write permission as well because "no write" reads as "no access" on some DARTs of this type */
		ret = x->pgt->map_pages(x->pgt, iova, pa, SZ_16K, size / SZ_16K, IOMMU_READ | IOMMU_WRITE,
					GFP_KERNEL, &n);
		*done += n;
		if (ret)
			return ret;
		if (!n)
			return -EIO;
		iova += n;
		pa += n;
		size -= n;
	}
	return 0;
}

static u32 dispext_slot_iova(int slot)
{
	return DISPEXT_SLOT_BASE + slot * DISPEXT_SLOT_SIZE;
}

static void dispext_slot_drop(struct dispext *x, int slot)
{
	struct dispext_slot *sl = &x->slots[slot];

	if (!sl->obj)
		return;
	dispext_iova_unmap(x, dispext_slot_iova(slot), sl->size);
	drm_gem_object_put(sl->obj);
	sl->obj = NULL;
	if (x->front == slot)
		x->front = -1;
}

static void dispext_slots_drop(struct dispext *x)
{
	int i;

	for (i = 0; i < DISPEXT_SLOTS; i++)
		dispext_slot_drop(x, i);
}

/* The window a buffer is mapped at, mapping it first if need be. Under lock. */
static int dispext_slot_get(struct dispext *x, struct drm_gem_object *obj)
{
	struct drm_gem_shmem_object *shmem = to_drm_gem_shmem_obj(obj);
	struct scatterlist *sg;
	struct sg_table *sgt;
	size_t done = 0;
	int i, slot = -1, ret;

	for (i = 0; i < DISPEXT_SLOTS; i++) {
		if (x->slots[i].obj == obj) {
			x->slots[i].used = ++x->use_count;
			return i;
		}
	}
	/* a free window, else the one not used for longest that is not on screen */
	for (i = 0; i < DISPEXT_SLOTS; i++) {
		if (i == x->front)
			continue;
		if (!x->slots[i].obj) {
			slot = i;
			break;
		}
		if (slot < 0 || x->slots[i].used < x->slots[slot].used)
			slot = i;
	}
	if (slot < 0)
		return -ENOSPC;
	dispext_slot_drop(x, slot);

	if (obj->size > DISPEXT_SLOT_SIZE)
		return -E2BIG;
	sgt = drm_gem_is_imported(obj) ? shmem->sgt : drm_gem_shmem_get_pages_sgt(shmem);
	if (IS_ERR_OR_NULL(sgt))
		return sgt ? PTR_ERR(sgt) : -EINVAL;
	for_each_sgtable_dma_sg(sgt, sg, i) {
		dma_addr_t pa = sg_dma_address(sg);
		size_t len = min_t(size_t, sg_dma_len(sg), obj->size - done);

		if (!len)
			break;
		if (!IS_ALIGNED(pa | len, SZ_16K) || (u64)pa + len > BIT_ULL(36)) {
			ret = -EINVAL;
			goto undo;
		}
		ret = dispext_iova_map(x, dispext_slot_iova(slot) + done, pa, len, &done);
		if (ret)
			goto undo;
	}
	if (done < obj->size) {
		ret = -EINVAL;
		goto undo;
	}
	drm_gem_object_get(obj);
	x->slots[slot].obj = obj;
	x->slots[slot].size = done;
	x->slots[slot].used = ++x->use_count;
	dispext_dart_flush(x);
	return slot;
undo:
	if (done)
		dispext_iova_unmap(x, dispext_slot_iova(slot), done);
	return ret;
}

/* Maps a frame buffer and says where the pipe finds it. Under lock. */
static int dispext_fb_surface(struct dispext *x, struct drm_framebuffer *fb, u32 *surface)
{
	int slot = dispext_slot_get(x, fb->obj[0]);

	if (slot < 0)
		return slot;
	*surface = dispext_slot_iova(slot) + fb->offsets[0];
	return slot;
}

static void dispext_pipe_start(struct dispext *x, const struct dispext_timing *tm, unsigned int bpc)
{
	u32 wh = tm->ha << 16 | tm->va;
	static const u32 size_regs[] = { 0x70, 0x74, 0x80, 0xa8, 0xac };
	static const u32 one_regs[] = { 0xc0, 0xc4, 0xd8, 0xdc };
	int i;

	dispext_dart_start(x);

	/* GenPipe 0: XRGB8888 from the scanout buffer, every colour stage bypassed */
	pw(x, 0x5001c, 0x057c8000);
	x->width = tm->ha;
	x->height = tm->va;
	pw(x, 0x50030, x->surface);
	pw(x, 0x50040, (x->surface + x->stride * x->height) & ~0x3f);
	pw(x, 0x50048, x->surface & ~0x7f);
	pw(x, 0x50058, x->surface & ~0x7f);
	pw(x, 0x50060, x->stride);
	pw(x, 0x50064, tm->ha);
	for (i = 0; i < ARRAY_SIZE(size_regs); i++)
		pw(x, 0x50000 + size_regs[i], wh);
	for (i = 0; i < ARRAY_SIZE(one_regs); i++)
		pw(x, 0x50000 + one_regs[i], 0x100000);
	pw(x, 0x500e0, 0x00011111);
	pw(x, 0x4603c, wh);
	/* Blend: black background, layer 0 used (as the internal pipe: 0x10 / 1) */
	pw(x, 0x60004, 1);
	pw(x, 0x60008, 0);
	pw(x, 0x6000c, 0);
	pw(x, 0x60010, 0);
	pw(x, 0x60014, 0x10);
	pw(x, 0x60018, 1);
	pw(x, 0x64004, 0);	/* colour manager off */
	/*
	 * PRC: the reset value 8 switches on a per channel curve whose table is
	 * never loaded on this pipe (scrambled colours). Apple clears it here.
	 */
	pw(x, 0x7c004, 0);
	/* Dither: size, truncation from the 12 bit pipeline to the output depth */
	pw(x, 0x8000c, tm->va << 16 | tm->ha);
	pw(x, 0x80010, 12 - bpc);
	pw(x, 0x80004, 3);
	pw(x, 0x50004, 0x80000001);
	pw(x, 0x50094, 0x101);
	msleep(100);

	/*
	 * Timing generator. 0x48828 is a hold flag: the generator has to be
	 * enabled while held and released afterwards, the other order leaves it
	 * stuck until the domains are power cycled.
	 */
	pw(x, 0x48020, 0);
	pw(x, 0x4802c, tm->va << 16 | tm->ha);
	pw(x, 0x48030, tm->vf << 16 | tm->hf);
	pw(x, 0x48034, tm->vs << 16 | tm->hs);
	pw(x, 0x48038, tm->vb << 16 | tm->hb);
	pw(x, 0x48050, 0);
	pw(x, 0x480b0, 0xfff);
	pw(x, 0x480bc, 2);
	pw(x, 0x48024, 0x3000c000);
	msleep(5);
	pw(x, 0x48024, pr(x, 0x48024) | BIT(31));
	msleep(100);
	pw(x, 0x48828, 0);
	for (i = 0; i < 500 && !(pr(x, 0x48024) & BIT(30)); i++)
		usleep_range(1000, 1200);
	pw(x, 0x50094, 0x101);
	if (!(pr(x, 0x48024) & BIT(30)))
		drm_warn(&x->drm, "timing generator did not start (%08x)\n", pr(x, 0x48024));
}

/* ---- DRM ---- */

static unsigned int dispext_bpc(struct dispext *x)
{
	/*
	 * 8 bit for every sink for now: the frame buffer is XRGB8888 and 8 bit is
	 * what has been measured. The depth dependent registers are all derived
	 * from this value (dither truncation, transmitter input, MISC0, VSC, fill).
	 */
	return 8;
}

static enum drm_mode_status dispext_mode_valid(struct drm_simple_display_pipe *pipe,
					       const struct drm_display_mode *mode)
{
	struct dispext *x = to_dispext(pipe->crtc.dev);
	u64 need = (u64)mode->clock * 1000 * dispext_bpc(x) * 3;
	struct dispext_pll pll;

	if (mode->flags & (DRM_MODE_FLAG_INTERLACE | DRM_MODE_FLAG_DBLSCAN))
		return MODE_NO_INTERLACE;
	if (mode->clock < 25000 || dispext_pll_calc(mode->clock * 500, &pll))
		return MODE_NOCLOCK;
	if (need > dispext_link_bps(dispext_max_rate(x), dispext_max_lanes(x)))
		return MODE_CLOCK_HIGH;
	return MODE_OK;
}

/*
 * What Apple's swap writes for a plane: start, end and the two addresses of the
 * (unused) compression data, the line length, then the word that says which
 * regions changed. All of it takes effect at once, hence in the vertical blank.
 */
static void dispext_write_surface(struct dispext *x, u32 surface, u32 stride)
{
	pw(x, 0x50030, surface);
	pw(x, 0x50040, (surface + stride * x->height) & ~0x3f);
	pw(x, 0x50048, surface & ~0x7f);
	pw(x, 0x50058, surface & ~0x7f);
	pw(x, 0x50060, stride);
	pw(x, 0x50094, 0x101);
}

#define PIPE_IRQ_STATUS	0x45818
#define PIPE_IRQ_ENABLE	0x4581c
#define PIPE_IRQ_FRAME	BIT(20)

static irqreturn_t dispext_irq(int irq, void *data)
{
	struct dispext *x = data;
	u32 status;

	/* the line is shared with retired builds of this module; registers only while the pipe runs */
	if (!READ_ONCE(x->irq_on))
		return IRQ_NONE;
	status = pr(x, PIPE_IRQ_STATUS) & ~1;
	if (!status)
		return IRQ_NONE;
	pw(x, PIPE_IRQ_STATUS, status);
	if (status & PIPE_IRQ_FRAME) {
		spin_lock(&x->flip_lock);
		if (x->flip_pending) {
			dispext_write_surface(x, x->flip_surface, x->flip_stride);
			x->flip_pending = false;
			complete(&x->flip_done);
		}
		spin_unlock(&x->flip_lock);
	}
	return IRQ_HANDLED;
}

static void dispext_irq_stop(struct dispext *x)
{
	if (!x->irq_on)
		return;
	pw(x, PIPE_IRQ_ENABLE, 0);
	WRITE_ONCE(x->irq_on, false);
	if (x->irq > 0)
		synchronize_irq(x->irq);
	x->flip_pending = false;
}

static bool vsync = true;
module_param(vsync, bool, 0644);

static int dispext_start_at(struct dispext *x, const struct dispext_timing *tm, unsigned int bpc,
			    u8 rate, u8 lanes)
{
	int ret = dispext_link_try(x, rate, lanes);

	if (!ret)
		ret = dispext_video_clock(x, tm->hz / 2);
	if (ret)
		return ret;
	dispext_video_start(x, tm, bpc);
	dispext_pipe_start(x, tm, bpc);
	x->link_errors = dispext_link_errors(x);
	return 0;
}

/*
 * Bring the stream up on the best link that carries the mode. Every setting
 * (highest rate and lane count first) gets up to two starts; the first one
 * whose symbol error rate, measured with the stream running, is acceptable
 * is kept. If none is, the cleanest one seen is started again: a link that
 * trains is not necessarily usable (measured: one lane with more than 30000
 * errors per second at 5.4 Gbit/s, clean at 2.7).
 */
static int dispext_start(struct dispext *x, const struct dispext_timing *tm, unsigned int bpc)
{
	static const u8 rates[] = { 0x14, 0x0a, 0x06 };
	u64 need = (u64)tm->hz * bpc * 3;
	u8 lanes, maxr = dispext_max_rate(x), best_rate = 0, best_lanes = 0;
	int r, try, ret = -ENOLINK, best = INT_MAX;
	bool up = false;	/* the last start left a stream running */

	for (lanes = dispext_max_lanes(x); lanes; lanes >>= 1) {
		for (r = 0; r < ARRAY_SIZE(rates); r++) {
			if (rates[r] > maxr || dispext_link_bps(rates[r], lanes) < need)
				continue;
			for (try = 0; try < 2; try++) {
				if (dispext_expired(x))
					goto out_of_time;
				ret = dispext_start_at(x, tm, bpc, rates[r], lanes);
				up = !ret;
				if (ret)
					break;
				drm_dbg(&x->drm, "rate %#x, %u lanes: %d symbol errors in 100 ms\n",
					rates[r], lanes, x->link_errors);
				if (x->link_errors >= 0 && x->link_errors <= max_link_errors)
					return 0;
				if (x->link_errors >= 0 && x->link_errors < best) {
					best = x->link_errors;
					best_rate = rates[r];
					best_lanes = lanes;
				}
			}
		}
	}
	if (!best_rate)
		return ret;
	if (!dispext_expired(x))
		return dispext_start_at(x, tm, bpc, best_rate, best_lanes);
out_of_time:
	/* a stream that runs is kept, even with symbol errors; otherwise the link failed */
	if (up) {
		drm_warn(&x->drm, "out of time for link training, keeping rate %#x, %u lanes\n",
			 x->rate, x->lanes);
		return 0;
	}
	return ret ? ret : -ETIMEDOUT;
}

static void dispext_enable(struct drm_simple_display_pipe *pipe, struct drm_crtc_state *crtc_state,
			   struct drm_plane_state *plane_state)
{
	struct dispext *x = to_dispext(pipe->crtc.dev);
	const struct drm_display_mode *mode = &crtc_state->adjusted_mode;
	unsigned int bpc = dispext_bpc(x);
	struct dispext_timing tm;
	int ret;

	if (stage < 2 || retire)
		return;
	dispext_timing_from_mode(mode, &tm);
	mutex_lock(&x->lock);
	x->front = -1;
	x->surface = DISPEXT_BLANK_BASE;
	x->stride = ALIGN(tm.ha * 4, 64);
	if (plane_state->fb) {
		ret = dispext_fb_surface(x, plane_state->fb, &x->surface);
		if (ret >= 0) {
			x->front = ret;
			x->stride = plane_state->fb->pitches[0];
		} else {
			drm_err(&x->drm, "cannot map the first frame: %d\n", ret);
		}
	}
	x->deadline = ktime_add_ms(ktime_get(), DISPEXT_ENABLE_TIMEOUT_MS);
	ret = dispext_start(x, &tm, bpc);
	x->deadline = 0;
	if (ret) {
		drm_err(&x->drm, "cannot start %ux%u: %d\n", tm.ha, tm.va, ret);
		dispext_slots_drop(x);
		mutex_unlock(&x->lock);
		return;
	}
	x->flip_pending = false;
	if (x->irq > 0) {
		pw(x, PIPE_IRQ_STATUS, pr(x, PIPE_IRQ_STATUS) & ~1);
		WRITE_ONCE(x->irq_on, true);
		pw(x, PIPE_IRQ_ENABLE, PIPE_IRQ_FRAME);
	}
	x->running = true;
	if (x->audio_rate)
		dispext_audio_hw_start(x);
	mutex_unlock(&x->lock);
	drm_info(&x->drm, "%ux%u, %u kHz, %u lanes at rate %#x, %u bpc, %d symbol errors in 100 ms\n",
		 tm.ha, tm.va, mode->clock, x->lanes, x->rate, bpc, x->link_errors);
}

static void dispext_disable(struct drm_simple_display_pipe *pipe)
{
	struct dispext *x = to_dispext(pipe->crtc.dev);

	mutex_lock(&x->lock);
	x->running = false;
	x->stride = 0;
	/*
	 * The stream cannot be stopped reliably, so the chain is power cycled:
	 * the monitor loses the signal instead of showing the last frame. While
	 * a display is connected it comes up again for AUX (EDID, hot plug).
	 */
	if (retire) {
		/* the chain may be a newer build's by now */
		WRITE_ONCE(x->irq_on, false);
		x->dart_on = false;
		x->audio_on = false;
		x->powered = false;
	} else if (x->powered || dispext_domains_on(x)) {
		dispext_power_off(x);
		if (x->connected && stage >= 2)
			dispext_power_on(x);
	}
	/* nothing is fetched any more: let go of the compositor's buffers */
	dispext_slots_drop(x);
	mutex_unlock(&x->lock);
}

static void dispext_update(struct drm_simple_display_pipe *pipe, struct drm_plane_state *old_state)
{
	struct dispext *x = to_dispext(pipe->crtc.dev);
	struct drm_plane_state *state = pipe->plane.state;
	unsigned long flags;
	u32 surface, stride;
	bool in_irq;
	int slot;

	if (!state->fb || retire)
		return;
	mutex_lock(&x->lock);
	if (!x->running)
		goto out;
	slot = dispext_fb_surface(x, state->fb, &surface);
	if (slot < 0) {
		drm_err_ratelimited(&x->drm, "cannot map a frame: %d\n", slot);
		goto out;
	}
	stride = state->fb->pitches[0];
	if (surface == x->surface && stride == x->stride)
		goto out;	/* drawn into the buffer on screen */

	/* switch over in the next vertical blank and wait for it, so that the old buffer is free again */
	reinit_completion(&x->flip_done);
	spin_lock_irqsave(&x->flip_lock, flags);
	x->flip_surface = surface;
	x->flip_stride = stride;
	in_irq = x->irq_on && vsync;
	x->flip_pending = in_irq;
	if (!in_irq)
		dispext_write_surface(x, surface, stride);
	spin_unlock_irqrestore(&x->flip_lock, flags);
	if (in_irq) {
		bool done;

		/* not under the lock: a frame is a long time for the audio and hot plug paths to wait */
		mutex_unlock(&x->lock);
		done = wait_for_completion_timeout(&x->flip_done, msecs_to_jiffies(100));
		mutex_lock(&x->lock);
		if (!x->running)
			goto out;	/* powered off meanwhile; that dropped the pending flip */
		if (done)
			goto flipped;
		spin_lock_irqsave(&x->flip_lock, flags);
		if (x->flip_pending) {
			dispext_write_surface(x, surface, stride);
			x->flip_pending = false;
			x->missed_irqs++;
		}
		spin_unlock_irqrestore(&x->flip_lock, flags);
		in_irq = false;
	}
	/* written in the middle of a frame: the old buffer may be read to the end of it */
	if (!in_irq)
		msleep(20);
flipped:
	x->front = slot;
	x->surface = surface;
	x->stride = stride;
out:
	mutex_unlock(&x->lock);
}

/* What the pipe can show in place: the whole buffer at the mode's size, lines a multiple of 64 bytes. */
static int dispext_check(struct drm_simple_display_pipe *pipe, struct drm_plane_state *plane_state,
			 struct drm_crtc_state *crtc_state)
{
	struct drm_framebuffer *fb = plane_state->fb;

	if (!fb)
		return 0;
	if (!IS_ALIGNED(fb->pitches[0], 64) || !IS_ALIGNED(fb->offsets[0], 64))
		return -EINVAL;
	if (plane_state->src.x1 || plane_state->src.y1 ||
	    drm_rect_width(&plane_state->src) >> 16 != crtc_state->mode.hdisplay ||
	    drm_rect_height(&plane_state->src) >> 16 != crtc_state->mode.vdisplay)
		return -EINVAL;
	if (fb->offsets[0] + (u64)fb->pitches[0] * crtc_state->mode.vdisplay > fb->obj[0]->size ||
	    fb->obj[0]->size > DISPEXT_SLOT_SIZE)
		return -EINVAL;
	return 0;
}

static const struct drm_simple_display_pipe_funcs dispext_pipe_funcs = {
	.mode_valid = dispext_mode_valid,
	.enable = dispext_enable,
	.disable = dispext_disable,
	.update = dispext_update,
	.check = dispext_check,
};

static int dispext_get_modes(struct drm_connector *connector)
{
	struct dispext *x = to_dispext(connector->dev);
	const struct drm_edid *edid = NULL;
	int n;

	mutex_lock(&x->lock);
	if (x->powered)
		edid = drm_edid_read_custom(connector, dispext_edid_block, x);
	mutex_unlock(&x->lock);
	drm_edid_connector_update(connector, edid);
	n = drm_edid_connector_add_modes(connector);
	drm_edid_free(edid);
	if (!n) {	/* no usable EDID: the DisplayPort fallback mode */
		n = drm_add_modes_noedid(connector, 640, 480);
		drm_set_preferred_mode(connector, 640, 480);
	}
	return n;
}

static int dispext_detect(struct drm_connector *connector, struct drm_modeset_acquire_ctx *ctx, bool force)
{
	struct dispext *x = to_dispext(connector->dev);

	return x->connected ? connector_status_connected : connector_status_disconnected;
}

static const struct drm_connector_helper_funcs dispext_connector_helper_funcs = {
	.get_modes = dispext_get_modes,
	.detect_ctx = dispext_detect,
};

static const struct drm_connector_funcs dispext_connector_funcs = {
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.reset = drm_atomic_helper_connector_reset,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_mode_config_funcs dispext_mode_config_funcs = {
	.fb_create = drm_gem_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

/*
 * Dumb buffers are scanned out in place too. The CPU writes them through a
 * write-combined mapping, so that what the pipe fetches is not still sitting
 * in a cache.
 */
static struct drm_gem_object *dispext_gem_create_object(struct drm_device *dev, size_t size)
{
	struct drm_gem_shmem_object *shmem = kzalloc(sizeof(*shmem), GFP_KERNEL);

	if (!shmem)
		return ERR_PTR(-ENOMEM);
	shmem->map_wc = true;
	return &shmem->base;
}

/*
 * Lines a multiple of 64 bytes, as the pipe wants them. The pages are taken and
 * mapped for DMA right away: that cleans the caches of the kernel's zeroing
 * before userspace draws through its write-combined mapping, not after.
 */
static int dispext_dumb_create(struct drm_file *file, struct drm_device *dev, struct drm_mode_create_dumb *args)
{
	struct drm_gem_shmem_object *shmem;
	struct sg_table *sgt;
	int ret;

	if (args->bpp != 32 || !args->width || !args->height)
		return -EINVAL;
	args->pitch = ALIGN(args->width * 4, 64);
	args->size = PAGE_ALIGN((u64)args->pitch * args->height);
	if (args->size > DISPEXT_SLOT_SIZE)
		return -EINVAL;
	shmem = drm_gem_shmem_create(dev, args->size);
	if (IS_ERR(shmem))
		return PTR_ERR(shmem);
	sgt = drm_gem_shmem_get_pages_sgt(shmem);
	if (IS_ERR(sgt)) {
		drm_gem_object_put(&shmem->base);
		return PTR_ERR(sgt);
	}
	ret = drm_gem_handle_create(file, &shmem->base, &args->handle);
	drm_gem_object_put(&shmem->base);
	return ret;
}

DEFINE_DRM_GEM_FOPS(dispext_fops);

static const struct drm_driver dispext_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.gem_create_object = dispext_gem_create_object,
	.gem_prime_import_sg_table = drm_gem_shmem_prime_import_sg_table,
	.dumb_create = dispext_dumb_create,
	.fops = &dispext_fops,
	.name = DRIVER_NAME,
	.desc = "Apple A12Z external display",
	.major = 1,
};

/* ---- hot plug: the Type-C controller says whether DisplayPort alternate mode is active ---- */

static bool dispext_altmode_active(struct dispext *x)
{
	u8 reg = 0x5f, buf[5] = { 0 };
	struct i2c_msg msgs[2] = {
		{ .addr = 0x38, .len = 1, .buf = &reg },
		{ .addr = 0x38, .flags = I2C_M_RD, .len = sizeof(buf), .buf = buf },
	};

	if (force_connected) {
		x->usb3 = true;
		return true;
	}
	/* the bus may come up after this driver */
	if (!x->hpm)
		x->hpm = i2c_get_adapter(hpm_bus);
	if (!x->hpm || i2c_transfer(x->hpm, msgs, 2) != 2)
		return false;
	/* data status: bit 0 connected, bit 5 USB3, bit 8 DisplayPort */
	x->usb3 = buf[1] & 0x20;
	return (buf[1] & 1) && (buf[2] & 1);
}

static void dispext_hpd_work(struct work_struct *work)
{
	struct dispext *x = container_of(work, struct dispext, hpd_work.work);
	bool now, changed = false;
	u8 sink;

	if (stage < 1) {
		schedule_delayed_work(&x->hpd_work, HZ);
		return;
	}
	TRACE("poll");
	if (retire && !x->connected) {
		/* nothing further; the chain may belong to a newer build by now, so it is left alone */
		x->powered = false;
		dispext_audio_remove(x);
		return;
	}
	now = !retire && dispext_altmode_active(x);
	TRACE("alt mode %d, connected %d", now, x->connected);

	mutex_lock(&x->lock);
	if (now && !x->connected) {
		/* power up for AUX (from a clean state) and see whether a sink answers */
		dispext_power_off(x);
		msleep(100);
		if (!dispext_power_on(x)) {
			msleep(20);
			if (!dpcd_read(x, 0, x->caps, 16) && x->caps[1]) {
				x->connected = true;
				changed = true;
			} else {
				dispext_power_off(x);
			}
		}
	} else if (!now && x->connected) {
		dispext_power_off(x);
		x->connected = false;
		changed = true;
	} else if (now && x->connected && x->powered) {
		dispext_dart_check(x);
		/* a sink that went away (monitor unplugged from the adapter) stops answering */
		if (dpcd_read(x, 0x200, &sink, 1) || !(sink & 0x3f)) {
			dispext_power_off(x);
			x->connected = false;
			changed = true;
		} else if (!x->running) {
			/*
			 * Adapters with a converter report their final capabilities
			 * only once they know the display behind them (seen: 1440p
			 * was missing after plugging); a change is a hot plug event.
			 */
			u8 caps[16];

			if (!dpcd_read(x, 0, caps, 16) && caps[1] && memcmp(caps, x->caps, 3)) {
				memcpy(x->caps, caps, 16);
				changed = true;
			}
		}
	}
	mutex_unlock(&x->lock);
	if (changed)
		drm_kms_helper_hotplug_event(&x->drm);
	dispext_audio_hotplug(x);
	schedule_delayed_work(&x->hpd_work, HZ);
}

/* ---- audio ---- */

/*
 * 0: the transmitter measures M itself, 1: fixed M/N from the link rate (the
 * two ways Apple's AppleANXDPTXAudioLinkDelegate has; which one it picks on
 * this board is not known yet).
 */
static unsigned int audio_mn;
module_param(audio_mn, uint, 0644);

/* Transmitter side of a running stream. Needs the link and video up (the packets ride in the blanking). */
static void dispext_audio_hw_start(struct dispext *x)
{
	static const u8 fs_code[][2] = {
		{ 32, 0x03 }, { 44, 0x00 }, { 48, 0x02 }, { 88, 0x08 }, { 96, 0x0a }, { 176, 0x0c }, { 192, 0x0e },
	};
	u32 fs = x->audio_rate, ch = x->audio_channels, n, i;
	u64 fls = (u64)x->rate * 27000000;
	u8 code = 0x02, cs[5];

	for (i = 0; i < ARRAY_SIZE(fs_code); i++)
		if (fs / 1000 == fs_code[i][0])
			code = fs_code[i][1];
	rmw(x->t + 0x630, 0xff000000, (ch - 1) << 24);
	rmw(x->t + 0x18, 0x10, 0);
	rmw(x->t + 0x1c, 0x08, 0);
	writel(fs, x->t + 0x82c);
	writel(fls / 2, x->t + 0x830);
	if (audio_mn) {
		n = div_u64(64 * fls, fs);
		rmw(x->t + 0x60c, 0, 0x10);
		writel(0x00, x->t + 0x748);
		writel(0x80, x->t + 0x74c);
		writel(0x00, x->t + 0x750);
	} else {
		n = 0x8000;
		rmw(x->t + 0x60c, 0x10, 0);
		rmw(x->t + 0x800, 7 << 21, 0);
		writel(2, x->t + 0x768);
		rmw(x->t + 0x760, 8, 0);
	}
	writel(n & 0xff, x->t + 0x754);
	writel((n >> 8) & 0xff, x->t + 0x758);
	writel((n >> 16) & 0xff, x->t + 0x75c);
	rmw(x->t + 0x834, 7 << 13, (ch - 1) << 13);
	writel(0x21, x->t + 0x83c);
	/* 24 bit samples */
	rmw(x->t + 0x800, 3 << 13 | 7 << 18 | 3 << 16, 2 << 13 | 1 << 18 | 2 << 16);
	/* channel status: consumer, LPCM, rate, 24 bit word, original rate */
	cs[0] = 0x04;
	cs[1] = 0x01;
	cs[2] = 0x00;
	cs[3] = code;
	cs[4] = (~code & 0xf) << 4 | 0xb;
	for (i = 0; i < 5; i++)
		writel(cs[i], x->t + 0x840 + 4 * i);
	rmw(x->t + 0x800, 0, 0x20);
	/* audio InfoFrame in packet slot 1 (slot 0 carries the VSC packet) */
	writel(0x481b8400, x->t + 0x2030 + 4);
	for (i = 0x10; i < 0x30; i += 4)
		writel(i == 0x10 ? ch - 1 : 0, x->t + 0x2030 + i);
	rmw(x->t + 0x2030, 0, 5);
	rmw(x->t + 0x800, 0, 0x200);
	rmw(x->t + 0x62c, 0, 1);
	x->audio_on = true;
	x->audio_hw_rate = fs;
	x->audio_hw_link = x->rate;
}

/*
 * Apple's stop sequence has two waits of 100 ms. They are slept without the
 * lock (frame updates take it), and each part checks that the chain is still
 * the one that was powered when the stop began. Called with the lock held.
 */
static void dispext_audio_hw_stop(struct dispext *x)
{
	unsigned int gen = x->power_gen;

	if (!x->audio_on)
		return;
	x->audio_on = false;
	if (!x->powered || !dispext_domains_on(x))
		return;
	rmw(x->t + 0x800, 0x200, 0);
	writel(0x80, x->t + 0x3cc);
	writel(0, x->t + 0x3cc);
	mutex_unlock(&x->lock);
	msleep(100);
	mutex_lock(&x->lock);
	if (gen != x->power_gen || x->audio_on || !x->powered || !dispext_domains_on(x))
		return;
	rmw(x->t + 0x62c, 1, 0);
	rmw(x->t + 0x2030, 5, 0);
	rmw(x->t + 0x18, 0, 0x10);
	rmw(x->t + 0x1c, 0, 0x08);
	mutex_unlock(&x->lock);
	msleep(100);
	mutex_lock(&x->lock);
	if (gen != x->power_gen || x->audio_on || !x->powered || !dispext_domains_on(x))
		return;
	writel(0x40, x->t + 0x3cc);
	writel(0, x->t + 0x3cc);
}

static const struct snd_pcm_hardware dispext_pcm_hw = {
	.info = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID | SNDRV_PCM_INFO_INTERLEAVED,
	.formats = SNDRV_PCM_FMTBIT_S24_LE,
	.rates = SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000,
	.rate_min = 44100,
	.rate_max = 48000,
	.channels_min = 2,
	.channels_max = 2,
	.periods_min = 2,
	.periods_max = 16,		/* apple-sio: one descriptor per period, 64 for all channels together */
	.period_bytes_min = 256,
	.period_bytes_max = 32768,
	.buffer_bytes_max = 512 * 1024,
	.fifo_size = 16,
};

/* A card that was removed (display unplugged) can still be open; its calls must not touch the current one's state. */
static bool dispext_pcm_current(struct dispext *x, struct snd_pcm_substream *ss)
{
	return READ_ONCE(x->card) == ss->pcm->card;
}

static int dispext_pcm_open(struct snd_pcm_substream *ss)
{
	struct dispext *x = snd_pcm_substream_chip(ss);
	int ret;

	if (!dispext_pcm_current(x, ss) || !x->audio_chan)
		return -ENODEV;
	ss->runtime->hw = dispext_pcm_hw;
	ret = snd_dmaengine_pcm_open(ss, x->audio_chan);
	if (!ret)
		WRITE_ONCE(x->substream, ss);
	return ret;
}

static int dispext_pcm_close(struct snd_pcm_substream *ss)
{
	struct dispext *x = snd_pcm_substream_chip(ss);

	mutex_lock(&x->lock);
	if (x->substream == ss)
		WRITE_ONCE(x->substream, NULL);
	mutex_unlock(&x->lock);
	return snd_dmaengine_pcm_close(ss);
}

/*
 * Before the chain loses power: stop the DMA into the transmitter's FIFO. The
 * stream ends as after an underrun and userspace prepares it again. Under lock.
 */
static void dispext_audio_stream_stop(struct dispext *x)
{
	struct snd_pcm_substream *ss = x->substream;

	if (ss)
		snd_pcm_stop_xrun(ss);
}

static int dispext_pcm_hw_params(struct snd_pcm_substream *ss, struct snd_pcm_hw_params *params)
{
	struct dispext *x = snd_pcm_substream_chip(ss);
	struct dma_slave_config cfg = {};
	int ret;

	ret = snd_hwparams_to_dma_slave_config(ss, params, &cfg);
	if (ret)
		return ret;
	cfg.dst_port_window_size = params_channels(params);
	ret = dmaengine_slave_config(x->audio_chan, &cfg);
	if (ret)
		return ret;
	if (!dispext_pcm_current(x, ss))
		return -ENODEV;
	x->audio_rate = params_rate(params);
	x->audio_channels = params_channels(params);
	return 0;
}

static int dispext_pcm_prepare(struct snd_pcm_substream *ss)
{
	struct dispext *x = snd_pcm_substream_chip(ss);

	mutex_lock(&x->lock);
	/* called after every underrun as well: the transmitter is set up again only if something changed */
	if (dispext_pcm_current(x, ss) && x->running && x->powered &&
	    !(x->audio_on && x->audio_hw_rate == x->audio_rate && x->audio_hw_link == x->rate)) {
		dispext_audio_hw_stop(x);
		if (x->running && x->powered && !x->audio_on)
			dispext_audio_hw_start(x);
	}
	mutex_unlock(&x->lock);
	return 0;
}

static int dispext_pcm_hw_free(struct snd_pcm_substream *ss)
{
	struct dispext *x = snd_pcm_substream_chip(ss);

	mutex_lock(&x->lock);
	if (dispext_pcm_current(x, ss)) {
		dispext_audio_hw_stop(x);
		x->audio_rate = 0;
	}
	mutex_unlock(&x->lock);
	return 0;
}

static const struct snd_pcm_ops dispext_pcm_ops = {
	.open = dispext_pcm_open,
	.close = dispext_pcm_close,
	.hw_params = dispext_pcm_hw_params,
	.hw_free = dispext_pcm_hw_free,
	.prepare = dispext_pcm_prepare,
	.trigger = snd_dmaengine_pcm_trigger,
	.sync_stop = snd_dmaengine_pcm_sync_stop,
	.pointer = snd_dmaengine_pcm_pointer,
};

static void dispext_audio_card_remove(struct dispext *x)
{
	struct snd_card *card = x->card;

	if (card) {
		WRITE_ONCE(x->card, NULL);
		snd_card_free_when_closed(card);
	}
}

/* The DMA channel goes back once no card, open or not, can use it any more. */
static void dispext_audio_chan_put(struct dispext *x)
{
	if (x->audio_gone && !x->cards_alive && x->audio_chan) {
		dma_release_channel(x->audio_chan);
		x->audio_chan = NULL;
	}
}

static void dispext_audio_card_free(struct snd_card *card)
{
	struct dispext *x = card->private_data;

	mutex_lock(&x->lock);
	x->cards_alive--;
	dispext_audio_chan_put(x);
	mutex_unlock(&x->lock);
	/* the card held the device: it may be gone (unbound) by now */
	drm_dev_put(&x->drm);
}

static void dispext_audio_remove(struct dispext *x)
{
	dispext_audio_card_remove(x);
	mutex_lock(&x->lock);
	x->audio_gone = true;
	dispext_audio_chan_put(x);
	mutex_unlock(&x->lock);
}

/* The sound card exists while a display that takes audio is connected. */
static int dispext_audio_card_add(struct dispext *x)
{
	struct snd_card *card;
	struct snd_pcm *pcm;
	int ret;

	ret = snd_card_new(x->audio_dev, -1, "HDMI", THIS_MODULE, 0, &card);
	if (ret)
		return ret;
	/* the driver name is what the ALSA use case configuration is found by */
	strscpy(card->driver, "apple-dispext");
	strscpy(card->shortname, "HDMI / DisplayPort");
	strscpy(card->longname, "External display (HDMI / DisplayPort)");
	ret = snd_pcm_new(card, "HDMI / DisplayPort", 0, 1, 0, &pcm);
	if (ret)
		goto err;
	pcm->private_data = x;
	strscpy(pcm->name, "HDMI / DisplayPort");
	snd_pcm_set_ops(pcm, SNDRV_PCM_STREAM_PLAYBACK, &dispext_pcm_ops);
	snd_pcm_set_managed_buffer_all(pcm, SNDRV_DMA_TYPE_DEV_IRAM, x->audio_chan->device->dev,
				       64 * 1024, 512 * 1024);
	card->private_data = x;
	/*
	 * A card that is still open outlives an unbind; its callbacks use x, so
	 * it keeps the device until it is freed (dispext_audio_card_free).
	 */
	drm_dev_get(&x->drm);
	card->private_free = dispext_audio_card_free;
	mutex_lock(&x->lock);
	x->cards_alive++;
	mutex_unlock(&x->lock);
	ret = snd_card_register(card);
	if (ret)
		goto err;
	WRITE_ONCE(x->card, card);
	return 0;
err:
	snd_card_free(card);
	return ret;
}

static int dispext_audio_init(struct dispext *x, struct device *dev)
{
	x->audio_chan = dma_request_chan(dev, "tx");
	if (IS_ERR(x->audio_chan)) {
		int ret = PTR_ERR(x->audio_chan);

		x->audio_chan = NULL;
		return ret;
	}
	x->audio_dev = dev;
	return 0;
}

static void dispext_audio_hotplug(struct dispext *x)
{
	bool want = x->audio_chan && !x->audio_gone && x->connected && !retire &&
		    x->connector.display_info.has_audio;

	if (want && !x->card) {
		int ret = dispext_audio_card_add(x);

		if (ret)
			drm_warn(&x->drm, "no sound card: %d\n", ret);
	} else if (!want && x->card) {
		dispext_audio_card_remove(x);
	}
}

/* ---- device ---- */

static void dispext_unmap(void *p)
{
	iounmap((void __iomem *)p);
}

static void __iomem *dispext_map(struct device *dev, phys_addr_t phys, size_t size)
{
	void __iomem *p = ioremap_np(phys, size);

	if (p && devm_add_action_or_reset(dev, dispext_unmap, (void *)p))
		return NULL;
	return p;
}

static const u32 dispext_formats[] = { DRM_FORMAT_XRGB8888 };
static const u64 dispext_modifiers[] = { DRM_FORMAT_MOD_LINEAR, DRM_FORMAT_MOD_INVALID };

static void dispext_audio_release(void *data)
{
	dispext_audio_remove(data);
}

static void dispext_free_pgt(void *data)
{
	struct dispext *x = data;

	free_io_pgtable_ops(x->pgt);
}

static int dispext_probe(struct platform_device *pdev)
{
	struct dispext *x;
	struct drm_device *drm;
	int ret;

	x = devm_drm_dev_alloc(&pdev->dev, &dispext_driver, struct dispext, drm);
	if (IS_ERR(x))
		return PTR_ERR(x);
	drm = &x->drm;
	platform_set_drvdata(pdev, x);
	ret = drmm_mutex_init(drm, &x->lock);
	if (ret)
		return ret;

	/*
	 * Apple's on-chip registers need non-posted writes (the device tree says so
	 * with "nonposted-mmio" for drivers that map through it). A write through a
	 * plain ioremap() hangs the SoC.
	 */
	x->ps = dispext_map(&pdev->dev, PMGR_PS, 0x100);
	x->pll = dispext_map(&pdev->dev, PMGR_PLL, 0x40);
	x->clk = dispext_map(&pdev->dev, PMGR_CLK, 0x100);
	x->d = dispext_map(&pdev->dev, PIPE_BASE, PIPE_SIZE);
	x->dart = dispext_map(&pdev->dev, DART_BASE, 0x4000);
	x->t = dispext_map(&pdev->dev, DPTX_BASE, 0x4000);
	x->p = dispext_map(&pdev->dev, PHY_BASE, 0x4000);
	if (!x->ps || !x->pll || !x->clk || !x->d || !x->dart || !x->t || !x->p)
		return dev_err_probe(&pdev->dev, -ENOMEM, "cannot map the registers\n");
	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(36));
	if (ret)
		return ret;
	x->front = -1;
	spin_lock_init(&x->flip_lock);
	init_completion(&x->flip_done);
	x->pgt_cfg = (struct io_pgtable_cfg){
		.pgsize_bitmap = SZ_16K,
		.ias = 32,
		.oas = 36,
		.coherent_walk = 1,
		.iommu_dev = &pdev->dev,
	};
	x->pgt = alloc_io_pgtable_ops(APPLE_DART, &x->pgt_cfg, x);
	if (!x->pgt)
		return dev_err_probe(&pdev->dev, -ENOMEM, "no DART page tables\n");
	ret = devm_add_action_or_reset(&pdev->dev, dispext_free_pgt, x);
	if (ret)
		return ret;
	if (x->pgt_cfg.apple_dart_cfg.n_ttbrs != 1)
		return dev_err_probe(&pdev->dev, -EINVAL, "unexpected DART table layout\n");
	x->blank = (void *)devm_get_free_pages(&pdev->dev, GFP_KERNEL | __GFP_ZERO, get_order(SZ_16K));
	if (!x->blank)
		return -ENOMEM;
	dma_sync_single_for_device(&pdev->dev, virt_to_phys(x->blank), SZ_16K, DMA_TO_DEVICE);
	{
		size_t done = 0, off;

		for (off = 0; off < DISPEXT_SLOT_SIZE; off += SZ_16K) {
			ret = dispext_iova_map(x, DISPEXT_BLANK_BASE + off, virt_to_phys(x->blank), SZ_16K, &done);
			if (ret)
				return dev_err_probe(&pdev->dev, ret, "cannot map the blank window\n");
		}
	}
	/* audio first: its DMA controller may not be there yet */
	ret = dispext_audio_init(x, &pdev->dev);
	if (ret == -EPROBE_DEFER)
		return ret;
	if (ret)
		drm_warn(drm, "no audio: %d\n", ret);
	/* gives the DMA channel back if probe fails; after remove it is a no-op */
	ret = devm_add_action_or_reset(&pdev->dev, dispext_audio_release, x);
	if (ret)
		return ret;
	x->irq = platform_get_irq_optional(pdev, 0);
	/* devm: also freed when a later step of probe fails */
	if (x->irq > 0 && devm_request_irq(&pdev->dev, x->irq, dispext_irq, IRQF_SHARED, DRIVER_NAME, x))
		x->irq = 0;
	if (x->irq <= 0)
		drm_warn(drm, "no frame interrupt: flips are not synchronised\n");
	drm_info(drm, "frame interrupt %d, audio %s, DART table levels %d\n", x->irq, x->audio_chan ? "yes" : "no",
		 x->pgt_cfg.apple_dart_cfg.n_levels);
	x->powered = dispext_domains_on(x);

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	drm->mode_config.min_width = 640;
	drm->mode_config.min_height = 480;
	/* ADT dispext0 framebuffer-width/-height */
	drm->mode_config.max_width = 4096;
	drm->mode_config.max_height = 2160;
	drm->mode_config.funcs = &dispext_mode_config_funcs;

	drm_connector_helper_add(&x->connector, &dispext_connector_helper_funcs);
	ret = drm_connector_init(drm, &x->connector, &dispext_connector_funcs,
				 DRM_MODE_CONNECTOR_DisplayPort);
	if (ret)
		return ret;
	x->connector.polled = DRM_CONNECTOR_POLL_HPD;

	ret = drm_simple_display_pipe_init(drm, &x->pipe, &dispext_pipe_funcs, dispext_formats,
					   ARRAY_SIZE(dispext_formats), dispext_modifiers, &x->connector);
	if (ret)
		return ret;
	drm_mode_config_reset(drm);

	ret = drm_dev_register(drm, 0);
	if (ret)
		return ret;
	INIT_DELAYED_WORK(&x->hpd_work, dispext_hpd_work);
	schedule_delayed_work(&x->hpd_work, HZ / 2);
	return 0;
}

static void dispext_remove(struct platform_device *pdev)
{
	struct dispext *x = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&x->hpd_work);
	drm_dev_unplug(&x->drm);
	drm_atomic_helper_shutdown(&x->drm);
	mutex_lock(&x->lock);
	x->connected = false;
	dispext_power_off(x);
	dispext_slots_drop(x);
	mutex_unlock(&x->lock);
	dispext_audio_remove(x);
	/* the frame interrupt is released by devm after this */
	if (x->hpm)
		i2c_put_adapter(x->hpm);
}

/*
 * System sleep: the picture goes off through the normal disable path, which
 * powers the whole chain down, and the hot plug poll stops, because it talks
 * to the Type-C controller over an I2C bus that sleeps too. Waking up starts
 * the poll again; it finds the monitor and the compositor's saved state is
 * put back.
 */
static int dispext_suspend(struct device *dev)
{
	struct dispext *x = dev_get_drvdata(dev);
	int ret;

	cancel_delayed_work_sync(&x->hpd_work);
	ret = drm_mode_config_helper_suspend(&x->drm);
	if (ret) {
		schedule_delayed_work(&x->hpd_work, HZ);
		return ret;
	}
	mutex_lock(&x->lock);
	if (x->powered)
		dispext_power_off(x);
	mutex_unlock(&x->lock);
	return 0;
}

static int dispext_resume(struct device *dev)
{
	struct dispext *x = dev_get_drvdata(dev);
	int ret = drm_mode_config_helper_resume(&x->drm);

	schedule_delayed_work(&x->hpd_work, HZ / 2);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(dispext_pm_ops, dispext_suspend, dispext_resume);

static const struct of_device_id dispext_of_match[] = {
	{ .compatible = "apple,t8027-dispext" },
	{ }
};
MODULE_DEVICE_TABLE(of, dispext_of_match);

static struct platform_driver dispext_platform_driver = {
	.probe = dispext_probe,
	.remove = dispext_remove,
	.driver = {
		.name = DRIVER_NAME,
		.of_match_table = dispext_of_match,
		.pm = pm_sleep_ptr(&dispext_pm_ops),
	},
};
module_platform_driver(dispext_platform_driver);

MODULE_DESCRIPTION("Apple A12Z external display (DisplayPort over USB-C)");
MODULE_LICENSE("GPL");
