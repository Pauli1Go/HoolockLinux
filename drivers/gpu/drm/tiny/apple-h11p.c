// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple H11P display pipe, as found on T8020
 *
 * Copyright (c) 2026 kiki <kieran@lavato.net>
 *
 * iBoot brings the panel and the pipe up and hands over a running scanout, so
 * this driver takes that over rather than programming it: the mode is
 * whatever iBoot chose, and all this does is point the plane at a buffer of
 * its own, set the stride and pixel format, and commit.
 *
 * The one thing worth knowing about the hardware is that the register window
 * is mirrored every 0x200000 and only the second copy accepts writes. Reads
 * work through either. See docs/display.md in the project.
 */

#include <linux/aperture.h>
#include <linux/delay.h>
#include <linux/backlight.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <drm/drm_modeset_helper.h>
#include <linux/dma-mapping.h>
#include <linux/hrtimer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/seq_file.h>
#include <linux/string.h>

#include <drm/clients/drm_client_setup.h>
#include <linux/bitfield.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_vblank.h>
#include <drm/drm_drv.h>
#include <drm/drm_print.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>

/* The plane fetch unit, which Apple calls GenPipe. Instances are 0x8000 apart. */
#define GP_BASE			0x50000
#define GP_CTRL			(GP_BASE + 0x004)
#define GP_FORMAT		(GP_BASE + 0x01c)
#define GP_SURFACE		(GP_BASE + 0x030)
#define GP_STRIDE		(GP_BASE + 0x060)
#define GP_DST_SIZE		(GP_BASE + 0x080)
#define GP_COMMIT		(GP_BASE + 0x094)

/* What the kext writes to commit a plane: which planes changed, plus bit 8. */
#define GP_COMMIT_PLANE0	0x101
#define GP_CTRL_ENABLE		BIT(31)

/*
 * The hardware masks both addresses to 64 bytes, and the stride has to be a
 * multiple of the same, which is why iBoot uses 4992 for a 1242 pixel line
 * rather than 4968.
 */
#define GP_SURFACE_ALIGN	64

/*
 * Format words. Bits 24-25 are the pixel size, 26-27 the channel order and
 * 13-20 a channel swizzle, from the kext. XRGB2101010 is the word iBoot
 * leaves, XRGB8888 the one the kext would write, both checked on the panel.
 */
#define GP_FORMAT_XRGB8888	0x057c8000
#define GP_FORMAT_XRGB2101010	0x03dc8000

/*
 * White point correction, a 3x3 matrix with 16 bit s3.12 entries. iBoot
 * fills it with primary-calibration-matrix from the ADT, the only color
 * block it turns on, and leaves 1 in the latch.
 */
/*
 * Interrupt status (write 1 to clear, through the write window) and enable,
 * as iOS's filter uses them. Bit 20 comes once per frame; iOS takes its
 * vblank timestamp there. iBoot leaves only bit 3, underrun, enabled.
 */
#define IRQ_STATUS		0x45818
#define IRQ_ENABLE		0x4581c
#define IRQ_VBLANK		BIT(20)

/*
 * The timing generator already runs the panel's 120 Hz timing: a frame is two
 * active subframes of 924 lines plus this many idle ones, which stretch the
 * vertical blank. iBoot writes 2 here (60 Hz) on the iPad Pro; 0 is 120 Hz,
 * 3 is 48 Hz. Bits 31:16 are status. Takes effect at the next frame, no
 * commit needed (measured on J417).
 */
#define VFTG_IDLE_SUBFRAMES	0x48050
#define VFTG_IDLE_MAX		8

/*
 * More of the timing generator, from the display coprocessor firmware ("APT",
 * a Cortex-M3 image inside AppleMobileDispH11G) that runs ProMotion on iPadOS.
 * Its subframe interrupt handler clears bit 8 of 0x4805c (write 1 to clear),
 * enabled by bit 8 of 0x48060; when it switches the interrupt on it writes
 * the line within a subframe to 0x48084 (the ADT's
 * subframe-interrupt-time-lines, 878 of 924) and 0xff0000 to 0x48094. Linux
 * leaves 0xffff and 0xff there. 0x48708 is the number of lines per subframe,
 * 0x4870c bits 15:8 the number of active subframes per frame.
 */
#define VFTG_IRQ_STATUS		0x4805c
#define VFTG_IRQ_ENABLE		0x48060
#define VFTG_SUBFRAME_IRQ	BIT(8)
#define VFTG_SUBFRAME_LINE	0x48084
#define VFTG_SUBFRAME_MASK	0x48094
#define VFTG_LINES_PER_SF	0x48708
#define VFTG_ACTIVE_SF		0x4870c
/* timing generator status; bit 16 is taken to be the panel polarity (unconfirmed) */
#define VFTG_STATUS		0x4803c
#define VFTG_STATUS_POLARITY	BIT(16)
/* the firmware's subframe interrupt line (ADT subframe-interrupt-time-lines) */
#define VFTG_FW_SUBFRAME_LINE	878

/* only traced: the second frame event in the interrupt status, the pipe's frame counter */
#define IRQ_FRAME_ALT		BIT(21)
#define PIPE_FRAME_COUNT	0x46038

/*
 * Per plane color stages, from AppleMobileDispH11G (UPBlock_GenPipe_v2). The
 * word at 0xe0 holds one bypass bit per stage and bit 0 for all of them; iBoot
 * leaves 1. The degamma stage has three tables, one per channel, of 514
 * entries: 513 evenly over 0..1 and one at 1.125, values with 24 fraction
 * bits.
 */
#define GP_COLOR_BYPASS		(GP_BASE + 0x0e0)
#define GP_BYPASS_ALL		BIT(0)
#define GP_BYPASS_CSC		BIT(4)
#define GP_BYPASS_DEGAMMA	BIT(8)
#define GP_BYPASS_MATRIX	BIT(12)
#define GP_BYPASS_REGAMMA	BIT(16)
#define GP_DEGAMMA		(GP_BASE + 0x2000)
#define GP_DEGAMMA_STEP		0x808
#define GP_DEGAMMA_ENTRIES	514

#define WPC_MATRIX		0x7801c
#define WPC_LATCH		0x7804c

/*
 * Without the rest of iOS's color pipeline colors look faded. A 1.4x
 * saturation (Rec. 709 luma) after the calibration looked right on the
 * panel, picked by eye. s3.12.
 */
static const s32 apple_h11p_saturation[9] = {
	5386, -1172, -118,
	-348, 4563, -118,
	-348, -1172, 5616,
};

/* how the length of a frame is chosen with VRR, see the vrr_strategy parameter */
enum {
	H11P_VRR_FRAME,		/* in the frame interrupt only */
	H11P_VRR_CUT,		/* longest frame, a flip in the idle part ends it */
	H11P_VRR_SUBFRAME,	/* one idle subframe at a time, as the firmware does */
};

struct apple_h11p_vrr_stats {
	u64 irqs;		/* frame interrupts */
	u64 frames;		/* frame starts reported to DRM */
	u64 late;		/* ... from the frame interrupt, the timer was late */
	u64 flips_irq;		/* flips written in the frame interrupt */
	u64 flips_cut;		/* ... in the idle part, frame ended early (strategy 1) */
	u64 flips_step;		/* ... at a subframe step (strategy 2) */
	u64 cut_deferred;	/* too close to the frame end for a cut */
	u64 too_late;		/* subframe step after its deadline */
	u64 extends;		/* idle subframes added at a step */
	u64 pre_cut;		/* flips during the scan that asked for no idle subframe */
	u64 sf_events;		/* subframe interrupts seen */
	u64 match_live;		/* interval matched the idle count in effect */
	u64 match_next;		/* ... the one written an interrupt earlier */
	u64 charge_forced;	/* frames shortened for the charge balance */
	u64 pol_flips;		/* VFTG_STATUS_POLARITY changed between frame interrupts */
	u32 hist[16];		/* frame interrupt intervals in subframes */
	u32 last_us[16];
	unsigned int last_pos;
};

/*
 * Variable refresh rate. Everything below the configuration is under
 * drm.event_lock, as the flip handoff already is.
 */
struct apple_h11p_vrr {
	/* the hardware, from probe */
	bool usable;
	u32 sf_ns;		/* one subframe */
	u32 active_sf;		/* active subframes per frame */
	u32 lines_per_sf;
	u32 fixed_idle;		/* idle subframes without VRR (apple,idle-subframes) */
	u32 dt_min_hz, dt_max_hz;
	u32 sf_line;		/* line of the subframe interrupt within a subframe, from lead_us */
	u32 sf_lead_ns;		/* from that interrupt to the end of its subframe */
	u32 sf_line_saved, sf_mask_saved;
	int sf_irq;		/* optional "subframe" interrupt, or < 0 */
	/* from the module parameters, see apple_h11p_vrr_config() */
	bool configured;
	unsigned int strategy, latch, min_hz, max_hz, phase_us, lead_us, guard_us;
	unsigned int charge_limit;	/* subframes, 0: off */
	bool want_sf_irq;
	unsigned int n_min, n_max;	/* idle subframes, n_min <= n_max <= 8 */
	u32 phase_ns, lead_ns, guard_ns;
	/* state */
	bool active;
	bool restore;		/* write fixed_idle at the next frame interrupt */
	bool sf_irq_on;		/* subframe interrupt armed */
	u64 frame;		/* frame starts reported to DRM */
	u64 irq_frame;		/* the frame the last frame interrupt belonged to */
	ktime_t irq_time;
	ktime_t idle_start;	/* end of the active subframes of the current frame */
	ktime_t next_start;	/* start of the next frame as programmed */
	ktime_t step_boundary;	/* the boundary the step timer is for */
	ktime_t decided;	/* strategy 2: boundary already decided */
	unsigned int n_cur;	/* idle subframes the current frame ends after */
	unsigned int n_hw;	/* what VFTG_IDLE_SUBFRAMES was last set to */
	unsigned int w1, w2;	/* written in the last two frame interrupts */
	bool parity;		/* polarity of the current frame, assumed to alternate */
	bool short_frame;	/* strategy 2: the current frame may not be extended */
	int charge;		/* subframes shown in one polarity minus the other */
	u32 pol_last;
	struct drm_pending_vblank_event *event;
	u64 event_frame;	/* first frame that shows the event's flip */
	ktime_t flip_time;	/* when the last flip was handed over */
	u32 cadence_ns;		/* average time between flips, 0: none */
	struct hrtimer vbl_timer;	/* start of the next frame */
	struct hrtimer step_timer;	/* strategy 2: shortly before a boundary */
	struct apple_h11p_vrr_stats st;
};

/* one change seen by the register trace in debugfs */
struct apple_h11p_trace {
	u32 t_us;
	u32 irq;		/* IRQ_STATUS; ffffffff marks the write of the cut test */
	u32 idle;		/* VFTG_IDLE_SUBFRAMES, bits 31:16 status */
	u32 vftg;		/* VFTG_IRQ_STATUS */
	u32 count;		/* PIPE_FRAME_COUNT */
};

#define H11P_TRACE_MAX		512

struct apple_h11p {
	struct drm_device drm;
	struct drm_simple_display_pipe pipe;
	struct drm_connector connector;
	struct drm_display_mode mode;
	struct dev_pm_domain_list *pds;
	void __iomem *read;
	void __iomem *write;
	struct drm_panel *panel;
	/* high bits of the physical address the pipe is fetching from */
	u32 surface_hi;
	/* what the pipe was last told, so an unchanged flip writes nothing */
	u32 live_surface;
	u32 live_stride;
	u32 live_format;
	/* frames per second the pipe really runs at, measured at probe */
	u32 refresh;
	/* a flip's event, held back for flip_delay frame interrupts */
	struct drm_pending_vblank_event *held_event;
	unsigned int held_count;
	/* a flip waiting for the frame interrupt, under event_lock */
	bool has_degamma;
	/* optional: switched with the pipe, so a blanked screen is dark */
	struct backlight_device *backlight;
	bool flip_pending;
	/* when the plane was last committed, see apple_h11p_commit_gap() */
	ktime_t last_commit;
	u32 next_surface;
	u32 next_stride;
	u32 next_format;
	/*
	 * Panel power, optional: the DisplayPort transmitter in front of the
	 * panel and the switch of the panel's supply. See apple_h11p_panel_off().
	 */
	void __iomem *tx;
	/* the six power states of the display chain, see apple_h11p_gate() */
	void __iomem *ps;
	bool gated;
	int irq;
	struct delayed_work gate_work;
	struct gpio_desc *panel_supply;
	bool panel_is_off;
	ktime_t panel_off_time;
	u8 dp_link[2];		/* DPCD 0x100, 0x101 as the boot loader set them */
	u8 dp_spread;		/* 0x107 */
	u8 dp_edp;		/* 0x10a */
	u8 dp_alpm;		/* 0x116 */
	u8 dp_agile[3];		/* 0x451..0x453 (panel vendor) */
	u32 tx_pattern;		/* transmitter pattern register in normal operation */
	/* end of the current panel power-on or probe snapshot; 0: none, see apple_h11p_expired() */
	ktime_t aux_deadline;
	/* DRM wants the frame interrupt; VRR keeps it on as well */
	bool vblank_on;
	spinlock_t mask_lock;	/* read-modify-write of IRQ_ENABLE */
	struct apple_h11p_vrr vrr;
	/* debugfs register trace */
	struct mutex trace_lock;
	struct apple_h11p_trace *trace;
	unsigned int trace_len, trace_mode, trace_delay_us;
};

/*
 * How many frame interrupts after a flip its event goes out. 1 is the next
 * one. If the commit only takes effect a frame later than that, the
 * compositor gets the old buffer back while it is still on screen and draws
 * into it, which shows as tearing; 2 covers that.
 */
static unsigned int flip_delay = 1;
module_param(flip_delay, uint, 0644);

/* read once and bounded: 0 behaves as 1, and a held event must not wait for ever */
static unsigned int apple_h11p_flip_delay(void)
{
	return clamp(READ_ONCE(flip_delay), 1U, 8U);
}

/*
 * The pipe takes a new surface address the moment it is committed, not at
 * the next frame, so a flip written in the middle of a frame tears. With this
 * set the registers are only written from the frame interrupt.
 */
static bool flip_in_irq = true;
module_param(flip_in_irq, bool, 0644);

/*
 * Variable refresh rate on the internal panel, see the VRR section below.
 * Off by default. With it on the connector reports vrr_capable, and while
 * userspace sets VRR_ENABLED on the CRTC every frame is as long as it needs
 * to be, from 2 to 2 + 8 subframes of 4.168 ms (120 to 24 Hz). All of these
 * may be changed at runtime; they are picked up at the next frame interrupt.
 */
static bool vrr;
module_param(vrr, bool, 0644);
MODULE_PARM_DESC(vrr, "Variable refresh rate on the internal panel (default: off, experimental)");

static unsigned int vrr_strategy = 1;
module_param(vrr_strategy, uint, 0644);
MODULE_PARM_DESC(vrr_strategy, "0: frame length set in the frame interrupt, 1: longest frame, a flip ends it at the next subframe boundary (default), 2: extend by one subframe at a time");

static unsigned int vrr_latch;
module_param(vrr_latch, uint, 0644);
MODULE_PARM_DESC(vrr_latch, "Strategy 0: 1 predicts the frame after the next instead (default: 0; the hardware is live, see the driver)");

static unsigned int vrr_min_hz = 24;
module_param(vrr_min_hz, uint, 0644);
MODULE_PARM_DESC(vrr_min_hz, "Lowest refresh rate with VRR (default: 24)");

static unsigned int vrr_max_hz = 120;
module_param(vrr_max_hz, uint, 0644);
MODULE_PARM_DESC(vrr_max_hz, "Highest refresh rate with VRR (default: 120)");

static unsigned int vrr_phase_us;
module_param(vrr_phase_us, uint, 0644);
MODULE_PARM_DESC(vrr_phase_us, "Time from the frame interrupt to the end of the active subframes (default: 0, measured on J417)");

static unsigned int vrr_lead_us = 700;
module_param(vrr_lead_us, uint, 0644);
MODULE_PARM_DESC(vrr_lead_us, "Strategy 2: decide this long before a subframe boundary (default: 700)");

static unsigned int vrr_guard_us = 250;
module_param(vrr_guard_us, uint, 0644);
MODULE_PARM_DESC(vrr_guard_us, "No surface or idle count write this close to a boundary (default: 250)");

static unsigned int vrr_charge_limit = 16;
module_param(vrr_charge_limit, uint, 0644);
MODULE_PARM_DESC(vrr_charge_limit, "Shorten frames of one polarity once it leads by this many subframes (default: 16, 0: off)");

static bool vrr_sf_irq;
module_param(vrr_sf_irq, bool, 0644);
MODULE_PARM_DESC(vrr_sf_irq, "Strategy 2: arm the timing generator's subframe interrupt and step on it (default: off)");

/*
 * Switching the screen off and on again quickly could leave it solid red
 * until reboot: the pipe underran at the end of a frame and stopped for good
 * (underrun status, IRQ bit 3; red is the timing generator's fill colour).
 * Apple's driver has no way out of that state short of powering the pipe
 * down, so it must not happen. Enabling used to commit the plane three times
 * in a row with 1542 table writes in between; now a commit from process
 * context keeps a frame's distance from the one before it, and enabling is
 * one commit.
 */
static unsigned int commit_gap_ms = 25;
module_param(commit_gap_ms, uint, 0644);

static void apple_h11p_commit_gap(struct apple_h11p *h11p)
{
	s64 since = ktime_ms_delta(ktime_get(), READ_ONCE(h11p->last_commit));
	unsigned int gap = min(READ_ONCE(commit_gap_ms), 200U);

	if (since >= 0 && since < gap)
		msleep(gap - since);
}

/* also called from the frame interrupt */
static void apple_h11p_commit(struct apple_h11p *h11p)
{
	writel(GP_COMMIT_PLANE0, h11p->write + GP_COMMIT);
	WRITE_ONCE(h11p->last_commit, ktime_get());
}

static void apple_h11p_write_flip(struct apple_h11p *h11p, u32 surface,
				  u32 stride, u32 format)
{
	writel(surface, h11p->write + GP_SURFACE);
	writel(stride, h11p->write + GP_STRIDE);
	writel(format, h11p->write + GP_FORMAT);
	apple_h11p_commit(h11p);

	h11p->live_surface = surface;
	h11p->live_stride = stride;
	h11p->live_format = format;
}

static struct apple_h11p *to_h11p(struct drm_device *drm)
{
	return container_of(drm, struct apple_h11p, drm);
}

static int apple_h11p_get_modes(struct drm_connector *connector)
{
	struct apple_h11p *h11p = to_h11p(connector->dev);

	/* the parameter may have changed since probe */
	drm_connector_set_vrr_capable_property(connector, h11p->vrr.usable && READ_ONCE(vrr));
	return drm_connector_helper_get_modes_fixed(connector, &h11p->mode);
}

static const struct drm_connector_helper_funcs apple_h11p_connector_helper_funcs = {
	.get_modes = apple_h11p_get_modes,
};

static const struct drm_connector_funcs apple_h11p_connector_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static void apple_h11p_flip(struct apple_h11p *h11p, struct drm_plane_state *state)
{
	dma_addr_t addr;
	u32 stride, format;

	if (!state || !state->fb)
		return;

	addr = drm_fb_dma_get_gem_addr(state->fb, state, 0);

	/*
	 * Only 32 bits of address go in, and iBoot leaves its framebuffer at
	 * physical 0x8f7cd4000 with 0xf7cd4000 in the register, so something
	 * ahead of the fetch supplies bits 35:32, the same trick the USB
	 * complex plays with its remap widget. So this is a physical address
	 * with the top nibble dropped, not an IOMMU address: dart-disp0's own
	 * TTBRs are invalid, which they could not be if the scanout used it.
	 */
	stride = state->fb->pitches[0];
	format = state->fb->format->format == DRM_FORMAT_XRGB2101010 ?
		 GP_FORMAT_XRGB2101010 : GP_FORMAT_XRGB8888;

	/*
	 * Only touch the hardware when something actually moved. fbcon renders
	 * into a shadow and every console write comes back here through the
	 * damage path, at the console's update rate, always with the same
	 * address. Reprogramming a live scanout that often corrupts the
	 * picture and eventually takes the phone down.
	 */
	if (lower_32_bits(addr) == h11p->live_surface &&
	    stride == h11p->live_stride && format == h11p->live_format)
		return;

	/*
	 * No end address. iBoot leaves 0x50040 reading zero and its own
	 * scanout works, so this does not write one either.
	 */
	apple_h11p_write_flip(h11p, lower_32_bits(addr), stride, format);

	drm_dbg_kms(&h11p->drm, "flip to 0x%08x stride %u, reads back 0x%08x\n",
		    lower_32_bits(addr), stride, readl(h11p->read + GP_SURFACE));
}

/*
 * A flip's event goes out on the next vblank. Sending it straight away, as
 * this driver first did, let the compositor render the next frame at once
 * and paced its frames by whenever the flips happened to land, which made
 * animations stutter.
 */
static void apple_h11p_send_event(struct drm_simple_display_pipe *pipe)
{
	struct drm_crtc *crtc = &pipe->crtc;
	struct drm_device *drm = crtc->dev;
	struct drm_pending_vblank_event *event;
	unsigned long flags;

	if (!crtc->state || !crtc->state->event)
		return;

	spin_lock_irqsave(&drm->event_lock, flags);
	event = crtc->state->event;
	crtc->state->event = NULL;
	if (drm_crtc_vblank_get(crtc) != 0) {
		drm_crtc_send_vblank_event(crtc, event);
	} else if (apple_h11p_flip_delay() > 1 && !to_h11p(drm)->held_event &&
		   !to_h11p(drm)->vrr.active) {
		to_h11p(drm)->held_event = event;
		to_h11p(drm)->held_count = apple_h11p_flip_delay();
	} else {
		drm_crtc_arm_vblank_event(crtc, event);
	}
	spin_unlock_irqrestore(&drm->event_lock, flags);
}

/* the frame interrupt is on while DRM wants vblanks or VRR runs or winds down */
static void apple_h11p_vblank_mask(struct apple_h11p *h11p)
{
	unsigned long flags;
	bool on;
	u32 en;

	/* the flags are read under the lock: the last caller writes the current state */
	spin_lock_irqsave(&h11p->mask_lock, flags);
	on = READ_ONCE(h11p->vblank_on) || READ_ONCE(h11p->vrr.active) ||
	     READ_ONCE(h11p->vrr.restore);
	en = readl(h11p->read + IRQ_ENABLE);
	writel(on ? en | IRQ_VBLANK : en & ~IRQ_VBLANK,
	       h11p->write + IRQ_ENABLE);
	spin_unlock_irqrestore(&h11p->mask_lock, flags);
}

static int apple_h11p_enable_vblank(struct drm_simple_display_pipe *pipe)
{
	struct apple_h11p *h11p = to_h11p(pipe->crtc.dev);

	WRITE_ONCE(h11p->vblank_on, true);
	apple_h11p_vblank_mask(h11p);
	return 0;
}

static void apple_h11p_disable_vblank(struct drm_simple_display_pipe *pipe)
{
	struct apple_h11p *h11p = to_h11p(pipe->crtc.dev);

	WRITE_ONCE(h11p->vblank_on, false);
	apple_h11p_vblank_mask(h11p);
}

/*
 * ---- variable refresh rate ----
 *
 * A frame is two active subframes of 924 lines (4.168 ms each) plus however
 * many idle subframes VFTG_IDLE_SUBFRAMES asks for, up to 8. Without VRR that
 * number is fixed (0, 120 Hz). With VRR it is chosen per frame, which is what
 * the display coprocessor does on iPadOS: once per subframe, shortly before
 * the boundary, it writes "idle subframes so far + 1" to extend the frame by
 * one more, and stops when a new frame is due. Here the main processor does
 * the same, without the coprocessor and without its panel charge and
 * overdrive compensation.
 *
 * What the timing generator does, measured on J417 with the register trace
 * in debugfs (cut test):
 *  - It compares the register at every subframe boundary ("live"): a frame
 *    with 8 asked for ends at the next boundary once a smaller count is
 *    written, even a few microseconds before that boundary.
 *  - The frame interrupt comes right at the first of these boundaries, the
 *    end of the active subframes, so that decision is already taken: with 0
 *    in the register the next frame has started (its blank lines come first,
 *    which is why a flip written in the interrupt shows in it without
 *    tearing), with more the first idle subframe runs. vrr_phase_us, the time
 *    from the interrupt to that boundary, is therefore 0.
 * So a frame can only be followed by the next one without an idle subframe
 * if the register is 0 before its interrupt.
 * The strategies:
 *  0 writes only in the frame interrupt, where flips are written anyway; the
 *    length is predicted from the time between flips, so a flip waits one
 *    frame.
 *  1 (default) asks for the longest frame and, when a flip arrives in the
 *    idle part, writes it at once and ends the frame at the next boundary.
 *    A flip that arrives while the panel is scanned writes 0, the next frame
 *    then starts at the interrupt and shows it: back to back frames, 120 Hz.
 *  2 extends one idle subframe at a time from a timer (or the subframe
 *    interrupt, vrr_sf_irq) shortly before each boundary and writes a waiting
 *    flip there instead, as the firmware does.
 *
 * DRM's vblank is moved to the start of the frame that shows a flip: a timer
 * at the programmed frame start reports the vblank and sends the flip's
 * event, so timestamps and the counter follow the real frames. If the timer
 * has not run by the next frame interrupt, that interrupt reports it (late).
 * Flips are never written while the panel is scanned out, as before.
 * debugfs has the state, statistics and a register trace for the open points.
 */

/* the idle subframes for a refresh rate, the nominal rates rounding to themselves */
static unsigned int apple_h11p_vrr_idle(struct apple_h11p_vrr *v, unsigned int hz)
{
	u64 d = (u64)hz * v->sf_ns;
	u64 total = div64_u64(NSEC_PER_SEC + d / 2, d);

	return clamp_t(u64, total, v->active_sf, v->active_sf + VFTG_IDLE_MAX) - v->active_sf;
}

static void apple_h11p_vrr_write_idle(struct apple_h11p *h11p, unsigned int n)
{
	if (n != h11p->vrr.n_hw) {
		writel(n, h11p->write + VFTG_IDLE_SUBFRAMES);
		h11p->vrr.n_hw = n;
	}
}

/* also called from an interrupt: no sleeping, the caller holds event_lock */
static void apple_h11p_vrr_sf_arm(struct apple_h11p *h11p, bool on)
{
	struct apple_h11p_vrr *v = &h11p->vrr;

	if (on == v->sf_irq_on)
		return;
	if (on) {
		v->sf_line_saved = readl(h11p->read + VFTG_SUBFRAME_LINE);
		v->sf_mask_saved = readl(h11p->read + VFTG_SUBFRAME_MASK);
		writel(v->sf_line, h11p->write + VFTG_SUBFRAME_LINE);
		writel(0xff0000, h11p->write + VFTG_SUBFRAME_MASK);
		writel(VFTG_SUBFRAME_IRQ, h11p->write + VFTG_IRQ_STATUS);
		writel(readl(h11p->read + VFTG_IRQ_ENABLE) | VFTG_SUBFRAME_IRQ,
		       h11p->write + VFTG_IRQ_ENABLE);
		WRITE_ONCE(v->sf_irq_on, true);
		if (v->sf_irq >= 0)
			enable_irq(v->sf_irq);
	} else {
		if (v->sf_irq >= 0)
			disable_irq_nosync(v->sf_irq);
		WRITE_ONCE(v->sf_irq_on, false);
		writel(readl(h11p->read + VFTG_IRQ_ENABLE) & ~VFTG_SUBFRAME_IRQ,
		       h11p->write + VFTG_IRQ_ENABLE);
		writel(VFTG_SUBFRAME_IRQ, h11p->write + VFTG_IRQ_STATUS);
		writel(v->sf_line_saved, h11p->write + VFTG_SUBFRAME_LINE);
		writel(v->sf_mask_saved, h11p->write + VFTG_SUBFRAME_MASK);
	}
}

/* take the module parameters over if any of them changed */
static void apple_h11p_vrr_config(struct apple_h11p *h11p)
{
	struct apple_h11p_vrr *v = &h11p->vrr;
	unsigned int strategy = min(READ_ONCE(vrr_strategy), 2U);
	unsigned int latch = min(READ_ONCE(vrr_latch), 1U);
	unsigned int min_hz = clamp(READ_ONCE(vrr_min_hz), v->dt_min_hz, v->dt_max_hz);
	unsigned int max_hz = clamp(READ_ONCE(vrr_max_hz), min_hz, v->dt_max_hz);
	unsigned int phase_us = min(READ_ONCE(vrr_phase_us), 20000U);
	unsigned int lead_us = min(READ_ONCE(vrr_lead_us), 100000U);
	unsigned int guard_us = min(READ_ONCE(vrr_guard_us), 100000U);
	unsigned int charge_limit = min(READ_ONCE(vrr_charge_limit), 1000U);
	bool want_sf_irq = READ_ONCE(vrr_sf_irq);

	if (v->configured && strategy == v->strategy && latch == v->latch &&
	    min_hz == v->min_hz && max_hz == v->max_hz && phase_us == v->phase_us &&
	    lead_us == v->lead_us && guard_us == v->guard_us &&
	    charge_limit == v->charge_limit && want_sf_irq == v->want_sf_irq)
		return;

	v->configured = true;
	v->strategy = strategy;
	v->latch = latch;
	v->min_hz = min_hz;
	v->max_hz = max_hz;
	v->phase_us = phase_us;
	v->lead_us = lead_us;
	v->guard_us = guard_us;
	v->charge_limit = charge_limit;
	v->want_sf_irq = want_sf_irq;

	v->n_min = apple_h11p_vrr_idle(v, max_hz);
	v->n_max = apple_h11p_vrr_idle(v, min_hz);
	if (v->n_min > v->n_max)
		v->n_min = v->n_max;
	v->phase_ns = phase_us * NSEC_PER_USEC;
	/* both have to fit into a subframe with room to spare */
	v->lead_ns = clamp_t(u32, lead_us * NSEC_PER_USEC, 100 * NSEC_PER_USEC, v->sf_ns / 2);
	v->guard_ns = clamp_t(u32, guard_us * NSEC_PER_USEC, 50 * NSEC_PER_USEC, v->sf_ns / 4);
	if (v->guard_ns >= v->lead_ns)
		v->guard_ns = v->lead_ns / 2;
	/*
	 * The subframe interrupt comes lead_us before each boundary. The
	 * firmware takes line 878 of 924 (0.21 ms before), which is too close
	 * for the main processor's interrupt latency and the guard.
	 */
	v->sf_line = v->lines_per_sf -
		     clamp_t(u32, DIV_ROUND_UP_ULL((u64)v->lead_ns * v->lines_per_sf, v->sf_ns),
			     1, v->lines_per_sf - 1);
	v->sf_lead_ns = div_u64((u64)(v->lines_per_sf - v->sf_line) * v->sf_ns,
				v->lines_per_sf);
	if (v->sf_irq_on)
		writel(v->sf_line, h11p->write + VFTG_SUBFRAME_LINE);
	v->decided = 0;
	if (strategy != H11P_VRR_SUBFRAME)
		hrtimer_try_to_cancel(&v->step_timer);
	apple_h11p_vrr_sf_arm(h11p, strategy == H11P_VRR_SUBFRAME && want_sf_irq);
}

/* a flip goes to the hardware; the frame after the current one shows it */
static void apple_h11p_vrr_flip(struct apple_h11p *h11p)
{
	struct apple_h11p_vrr *v = &h11p->vrr;

	apple_h11p_write_flip(h11p, h11p->next_surface, h11p->next_stride,
			      h11p->next_format);
	h11p->flip_pending = false;
	if (v->event && v->event_frame == U64_MAX)
		v->event_frame = v->frame + 1;
}

/* a frame has started: DRM's vblank, then the event of the flip it shows */
static void apple_h11p_vrr_frame_start(struct apple_h11p *h11p)
{
	struct drm_crtc *crtc = &h11p->pipe.crtc;
	struct apple_h11p_vrr *v = &h11p->vrr;
	unsigned long flags;

	drm_crtc_handle_vblank(crtc);
	spin_lock_irqsave(&h11p->drm.event_lock, flags);
	if (v->event && v->event_frame <= v->frame) {
		drm_crtc_send_vblank_event(crtc, v->event);
		v->event = NULL;
		drm_crtc_vblank_put(crtc);
	}
	spin_unlock_irqrestore(&h11p->drm.event_lock, flags);
}

static enum hrtimer_restart apple_h11p_vrr_vbl_timer(struct hrtimer *t)
{
	struct apple_h11p *h11p = container_of(t, struct apple_h11p, vrr.vbl_timer);
	struct apple_h11p_vrr *v = &h11p->vrr;
	unsigned long flags;
	bool start = false;

	spin_lock_irqsave(&h11p->drm.event_lock, flags);
	/*
	 * Only once per frame interrupt, and not for a frame start that has
	 * moved since the timer was set (it was set again then).
	 */
	if (v->active && v->irq_frame == v->frame &&
	    !ktime_before(ktime_get(), ktime_sub_us(v->next_start, 100))) {
		v->frame++;
		v->st.frames++;
		start = true;
	}
	spin_unlock_irqrestore(&h11p->drm.event_lock, flags);
	if (start)
		apple_h11p_vrr_frame_start(h11p);
	return HRTIMER_NORESTART;
}

static void apple_h11p_vrr_arm_step(struct apple_h11p *h11p)
{
	struct apple_h11p_vrr *v = &h11p->vrr;

	v->step_boundary = v->next_start;
	hrtimer_start(&v->step_timer, ktime_sub_ns(v->next_start, v->lead_ns),
		      HRTIMER_MODE_ABS);
}

/*
 * Strategy 2, shortly before the boundary the current frame would end at:
 * a waiting flip is written there (the frame ends and the next one shows
 * it), otherwise the frame gets one more idle subframe. The count only ever
 * grows within a frame, as with the firmware.
 */
static void apple_h11p_vrr_step(struct apple_h11p *h11p, ktime_t now, ktime_t boundary)
{
	struct apple_h11p_vrr *v = &h11p->vrr;

	if (!v->active || v->strategy != H11P_VRR_SUBFRAME || v->irq_frame != v->frame)
		return;
	if (abs(ktime_to_ns(ktime_sub(boundary, v->next_start))) > v->sf_ns / 2)
		return;
	if (v->decided == v->next_start)
		return;
	v->decided = v->next_start;
	if (ktime_to_ns(ktime_sub(v->next_start, now)) < v->guard_ns) {
		v->st.too_late++;
		return;
	}
	if (h11p->flip_pending) {
		apple_h11p_vrr_flip(h11p);
		v->st.flips_step++;
		return;
	}
	if (v->n_cur >= v->n_max || v->short_frame)
		return;
	v->n_cur++;
	apple_h11p_vrr_write_idle(h11p, v->n_cur);
	v->st.extends++;
	v->next_start = ktime_add_ns(v->next_start, v->sf_ns);
	hrtimer_start(&v->vbl_timer, v->next_start, HRTIMER_MODE_ABS);
	/* also at the last boundary: a flip that arrives until then is still written */
	apple_h11p_vrr_arm_step(h11p);
}

static enum hrtimer_restart apple_h11p_vrr_step_timer(struct hrtimer *t)
{
	struct apple_h11p *h11p = container_of(t, struct apple_h11p, vrr.step_timer);
	unsigned long flags;

	spin_lock_irqsave(&h11p->drm.event_lock, flags);
	apple_h11p_vrr_step(h11p, ktime_get(), h11p->vrr.step_boundary);
	spin_unlock_irqrestore(&h11p->drm.event_lock, flags);
	return HRTIMER_NORESTART;
}

/*
 * The subframe interrupt, wherever it arrives: on its own line from the
 * device tree, or folded into the frame interrupt. It comes sf_line lines
 * into every subframe, so the boundary is sf_lead_ns away.
 */
static bool apple_h11p_vrr_sf_event(struct apple_h11p *h11p)
{
	struct apple_h11p_vrr *v = &h11p->vrr;
	unsigned long flags;
	ktime_t now;

	if (!READ_ONCE(v->sf_irq_on) ||
	    !(readl(h11p->read + VFTG_IRQ_STATUS) & VFTG_SUBFRAME_IRQ))
		return false;
	writel(VFTG_SUBFRAME_IRQ, h11p->write + VFTG_IRQ_STATUS);
	now = ktime_get();
	spin_lock_irqsave(&h11p->drm.event_lock, flags);
	v->st.sf_events++;
	if (v->sf_irq_on)
		apple_h11p_vrr_step(h11p, now, ktime_add_ns(now, v->sf_lead_ns));
	spin_unlock_irqrestore(&h11p->drm.event_lock, flags);
	return true;
}

static irqreturn_t apple_h11p_sf_irq(int irq, void *data)
{
	return apple_h11p_vrr_sf_event(data) ? IRQ_HANDLED : IRQ_NONE;
}

/*
 * Strategy 1, a flip during the idle part: write it now and end the frame
 * at the end of the subframe running now. Near a boundary the write might
 * come after the hardware has decided, so then the frame ends one subframe
 * later, or, at its programmed end, the frame interrupt takes the flip.
 */
static void apple_h11p_vrr_cut(struct apple_h11p *h11p, ktime_t now)
{
	struct apple_h11p_vrr *v = &h11p->vrr;
	unsigned int i, target;
	ktime_t seg_end;

	/*
	 * Between a frame start and its interrupt the panel is being scanned
	 * and the flip has to wait for the interrupt. Ask for no idle
	 * subframe meanwhile, so that the next frame starts right at that
	 * interrupt and shows the flip; the timing generator decides there.
	 */
	if (v->irq_frame != v->frame || !ktime_before(now, v->next_start)) {
		ktime_t irq_due = ktime_add_ns(v->next_start, (u64)v->active_sf * v->sf_ns);

		if (v->n_min || v->n_hw == v->n_min)
			return;
		if (ktime_to_ns(ktime_sub(irq_due, now)) < v->guard_ns ||
		    ktime_to_ns(ktime_sub(irq_due, now)) > (s64)v->active_sf * v->sf_ns) {
			v->st.cut_deferred++;
			return;
		}
		apple_h11p_vrr_write_idle(h11p, v->n_min);
		v->st.pre_cut++;
		return;
	}
	if (v->strategy != H11P_VRR_CUT)
		return;
	if (ktime_before(now, v->idle_start))
		i = 0;
	else
		i = div_u64(ktime_to_ns(ktime_sub(now, v->idle_start)), v->sf_ns) + 1;
	if (i > v->n_cur)
		return;
	seg_end = ktime_add_ns(v->idle_start, (u64)i * v->sf_ns);
	target = max(i, v->n_min);
	if (ktime_to_ns(ktime_sub(seg_end, now)) < v->guard_ns) {
		if (i >= v->n_cur) {
			v->st.cut_deferred++;
			return;
		}
		target = max(i + 1, v->n_min);
	}
	apple_h11p_vrr_flip(h11p);
	v->st.flips_cut++;
	if (target < v->n_cur) {
		apple_h11p_vrr_write_idle(h11p, target);
		v->n_cur = target;
		v->next_start = ktime_add_ns(v->idle_start, (u64)target * v->sf_ns);
		hrtimer_start(&v->vbl_timer, v->next_start, HRTIMER_MODE_ABS);
	}
}

/*
 * Strategy 0: the idle subframes for a boundary whose idle part begins at
 * @idle_start, so that the frame interrupt after it comes just after the
 * next flip is expected; it is written there and shown a frame later. With
 * nothing expected the frame is as long as allowed.
 */
#define H11P_VRR_MARGIN_NS	(100 * NSEC_PER_USEC)

static unsigned int apple_h11p_vrr_predict(struct apple_h11p *h11p, ktime_t now,
					   ktime_t idle_start)
{
	struct apple_h11p_vrr *v = &h11p->vrr;
	ktime_t want;
	s64 d;

	if (!v->cadence_ns ||
	    ktime_after(now, ktime_add_ns(v->flip_time, 2ULL * v->cadence_ns)))
		return v->n_max;
	want = ktime_add_ns(v->flip_time, (u64)v->cadence_ns + H11P_VRR_MARGIN_NS + v->phase_ns);
	want = ktime_sub_ns(want, (u64)v->active_sf * v->sf_ns);
	d = ktime_to_ns(ktime_sub(want, idle_start));
	if (d <= 0)
		return v->n_min;
	return clamp_t(u64, DIV_ROUND_UP_ULL(d, v->sf_ns), v->n_min, v->n_max);
}

/* the time between flips, for the prediction above */
static void apple_h11p_vrr_note_flip(struct apple_h11p_vrr *v, ktime_t now)
{
	s64 longest = 2LL * (v->active_sf + v->n_max) * v->sf_ns;
	s64 d = ktime_to_ns(ktime_sub(now, v->flip_time));

	if (v->flip_time && d > 0 && d < longest)
		v->cadence_ns = v->cadence_ns ? (3LL * v->cadence_ns + d) / 4 : d;
	else
		v->cadence_ns = 0;
	v->flip_time = now;
}

static void apple_h11p_vrr_account(struct apple_h11p *h11p, ktime_t now)
{
	struct apple_h11p_vrr *v = &h11p->vrr;
	unsigned int sf;
	s64 d;

	v->st.irqs++;
	if (!v->irq_time)
		return;
	d = ktime_to_ns(ktime_sub(now, v->irq_time));
	if (d <= 0)
		return;
	sf = DIV_ROUND_CLOSEST_ULL(d, v->sf_ns);
	v->st.hist[min(sf, 15U)]++;
	v->st.last_us[v->st.last_pos++ % ARRAY_SIZE(v->st.last_us)] =
		min_t(s64, div_s64(d, NSEC_PER_USEC), U32_MAX);
	if (sf >= v->active_sf) {
		/* the frame that ended had n_cur idle subframes, if writes act at once */
		if (sf - v->active_sf == v->n_cur)
			v->st.match_live++;
		/* ... or what the interrupt before the last one wrote, if a frame later */
		if (sf - v->active_sf == v->w2)
			v->st.match_next++;
		/* the frame that ended had the polarity before this interrupt */
		if (sf <= v->active_sf + VFTG_IDLE_MAX + 1) {
			v->charge += v->parity ? (int)sf : -(int)sf;
			v->charge = clamp(v->charge, -4000, 4000);
		}
	}
}

/*
 * Charge balance, a stand-in for the firmware's (whose coefficients are not
 * known): an LCD inverts its polarity every frame, so frames of alternating
 * length build up a DC offset. Once the frames of one polarity lead by
 * charge_limit subframes, those frames get the shortest length until the
 * balance has turned. A short frame only repeats the picture early.
 */
static unsigned int apple_h11p_vrr_charge(struct apple_h11p_vrr *v, bool parity,
					  unsigned int n)
{
	int lead = parity ? v->charge : -v->charge;

	if (!v->charge_limit || lead < (int)v->charge_limit || n <= v->n_min)
		return n;
	v->st.charge_forced++;
	return v->n_min;
}

static void apple_h11p_vrr_start_locked(struct apple_h11p *h11p)
{
	struct apple_h11p_vrr *v = &h11p->vrr;

	v->n_hw = readl(h11p->read + VFTG_IDLE_SUBFRAMES) & 0xffff;
	v->n_cur = v->n_hw;
	v->w1 = v->n_hw;
	v->w2 = v->n_hw;
	WRITE_ONCE(v->restore, false);
	/* the first frame interrupt must not count as late */
	v->frame = 1;
	v->irq_frame = 0;
	v->irq_time = 0;
	v->decided = 0;
	v->flip_time = 0;
	v->cadence_ns = 0;
	v->charge = 0;
	v->parity = false;
	v->short_frame = false;
	v->pol_last = readl(h11p->read + VFTG_STATUS) & VFTG_STATUS_POLARITY;
	v->configured = false;
	apple_h11p_vrr_config(h11p);
	/* a flip already waiting for the frame interrupt keeps its event */
	if (h11p->held_event) {
		v->event = h11p->held_event;
		v->event_frame = h11p->flip_pending ? U64_MAX : v->frame + 1;
		h11p->held_event = NULL;
	}
	WRITE_ONCE(v->active, true);
}

/* also called from the frame interrupt: no sleeping */
static void apple_h11p_vrr_stop_locked(struct apple_h11p *h11p)
{
	struct apple_h11p_vrr *v = &h11p->vrr;

	WRITE_ONCE(v->active, false);
	hrtimer_try_to_cancel(&v->vbl_timer);
	hrtimer_try_to_cancel(&v->step_timer);
	apple_h11p_vrr_sf_arm(h11p, false);
	/* the fixed rate returns in the next frame interrupt, where the blank begins */
	WRITE_ONCE(v->restore, v->n_hw != v->fixed_idle);
	if (v->event) {
		if (h11p->flip_pending && !h11p->held_event) {
			/* the flip is not written yet: the frame interrupt does both */
			h11p->held_event = v->event;
			h11p->held_count = 1;
		} else {
			drm_crtc_send_vblank_event(&h11p->pipe.crtc, v->event);
			drm_crtc_vblank_put(&h11p->pipe.crtc);
		}
		v->event = NULL;
	}
}

/* process context, from the pipe callbacks */
static void apple_h11p_vrr_set(struct apple_h11p *h11p, bool want)
{
	struct apple_h11p_vrr *v = &h11p->vrr;
	unsigned long flags;

	want = want && v->usable && READ_ONCE(vrr);
	if (want == READ_ONCE(v->active)) {
		/*
		 * The fixed rate is still to be restored (the chain was gated
		 * before a frame interrupt came): keep the interrupt on for it.
		 */
		if (READ_ONCE(v->restore) && !h11p->gated)
			apple_h11p_vblank_mask(h11p);
		return;
	}
	spin_lock_irqsave(&h11p->drm.event_lock, flags);
	if (want)
		apple_h11p_vrr_start_locked(h11p);
	else
		apple_h11p_vrr_stop_locked(h11p);
	spin_unlock_irqrestore(&h11p->drm.event_lock, flags);
	if (!want) {
		hrtimer_cancel(&v->vbl_timer);
		hrtimer_cancel(&v->step_timer);
	}
	apple_h11p_vblank_mask(h11p);
}

/*
 * A flip with VRR running. The frame interrupt or, with strategies 1 and 2,
 * the idle part writes it; the event goes out when the frame showing it
 * starts. Returns false if this should take the path without VRR.
 */
static bool apple_h11p_vrr_update(struct apple_h11p *h11p, struct drm_plane_state *state)
{
	struct drm_crtc *crtc = &h11p->pipe.crtc;
	struct apple_h11p_vrr *v = &h11p->vrr;
	struct drm_pending_vblank_event *event;
	u32 surface, stride, format;
	unsigned long flags;
	ktime_t now;

	surface = lower_32_bits(drm_fb_dma_get_gem_addr(state->fb, state, 0));
	stride = state->fb->pitches[0];
	format = state->fb->format->format == DRM_FORMAT_XRGB2101010 ?
		 GP_FORMAT_XRGB2101010 : GP_FORMAT_XRGB8888;

	if (drm_crtc_vblank_get(crtc))
		return false;
	spin_lock_irqsave(&h11p->drm.event_lock, flags);
	if (!v->active) {
		spin_unlock_irqrestore(&h11p->drm.event_lock, flags);
		drm_crtc_vblank_put(crtc);
		return false;
	}
	now = ktime_get();
	h11p->next_surface = surface;
	h11p->next_stride = stride;
	h11p->next_format = format;
	h11p->flip_pending = surface != h11p->live_surface ||
			     stride != h11p->live_stride ||
			     format != h11p->live_format;
	if (h11p->flip_pending)
		apple_h11p_vrr_note_flip(v, now);
	/* the commit helpers wait for the last event, so there is none; be safe */
	if (v->event) {
		drm_crtc_send_vblank_event(crtc, v->event);
		drm_crtc_vblank_put(crtc);
	}
	event = crtc->state->event;
	crtc->state->event = NULL;
	v->event = event;
	v->event_frame = h11p->flip_pending ? U64_MAX : v->frame + 1;
	if (h11p->flip_pending && v->strategy != H11P_VRR_FRAME)
		apple_h11p_vrr_cut(h11p, now);
	spin_unlock_irqrestore(&h11p->drm.event_lock, flags);
	/* the reference stays with the event until it is sent */
	if (!event)
		drm_crtc_vblank_put(crtc);
	return true;
}

/*
 * The frame interrupt with VRR running: the visible lines of the current
 * frame are done. Write a waiting flip and set how long this frame (or,
 * with vrr_latch 1, the next) lasts. Returns false if VRR has stopped and the
 * interrupt takes the usual path.
 */
static bool apple_h11p_vrr_irq(struct apple_h11p *h11p)
{
	struct apple_h11p_vrr *v = &h11p->vrr;
	ktime_t now = ktime_get();
	bool late, started, wrote = false;
	unsigned long flags;
	unsigned int n;
	u32 pol;

	spin_lock_irqsave(&h11p->drm.event_lock, flags);
	if (!v->active) {
		spin_unlock_irqrestore(&h11p->drm.event_lock, flags);
		return false;
	}
	if (!READ_ONCE(vrr)) {
		apple_h11p_vrr_stop_locked(h11p);
		spin_unlock_irqrestore(&h11p->drm.event_lock, flags);
		apple_h11p_vblank_mask(h11p);
		return false;
	}
	apple_h11p_vrr_config(h11p);
	apple_h11p_vrr_account(h11p, now);
	v->parity = !v->parity;
	pol = readl(h11p->read + VFTG_STATUS) & VFTG_STATUS_POLARITY;
	if (pol != v->pol_last)
		v->st.pol_flips++;
	v->pol_last = pol;

	/*
	 * Measured on J417: the interrupt comes where the active subframes
	 * end, and the timing generator has just compared the idle count for
	 * that boundary. With 0 there the next frame has started now (and
	 * shows a flip written here, as without VRR), and what is written now
	 * is for the end of that frame. Otherwise the first idle subframe has
	 * begun and the count written now applies from the second on, at once.
	 */
	started = v->n_hw == 0;

	/* a second interrupt without a frame start: the timer missed it */
	late = v->irq_frame == v->frame;
	if (late) {
		v->frame++;
		v->st.frames++;
		v->st.late++;
		hrtimer_try_to_cancel(&v->vbl_timer);
	}
	v->irq_frame = v->frame;
	v->irq_time = now;
	v->idle_start = ktime_add_ns(now, v->phase_ns);
	v->decided = 0;
	hrtimer_try_to_cancel(&v->step_timer);

	if (h11p->flip_pending) {
		apple_h11p_vrr_flip(h11p);
		v->st.flips_irq++;
		wrote = true;
	}

	switch (v->strategy) {
	case H11P_VRR_FRAME:
		/* a count of 0 here means: one idle subframe now, the next frame starts at its interrupt */
		if (started || v->latch)
			n = apple_h11p_vrr_predict(h11p, now, ktime_add_ns(v->idle_start,
						   (u64)v->active_sf * v->sf_ns));
		else
			n = wrote ? v->n_min : apple_h11p_vrr_predict(h11p, now, v->idle_start);
		n = apple_h11p_vrr_charge(v, started ? !v->parity : v->parity, n);
		break;
	case H11P_VRR_CUT:
		/*
		 * The longest frame; a flip cuts it (apple_h11p_vrr_cut). Never
		 * 0 from here: that would start a frame nobody asked for at
		 * the next interrupt.
		 */
		n = apple_h11p_vrr_charge(v, started ? !v->parity : v->parity,
					  wrote && !started ? v->n_min : v->n_max);
		n = min(max(n, 1U), v->n_max);
		break;
	default:
		if (wrote && !started)
			n = v->n_min;
		else
			n = min(v->n_min + 1, v->n_max);
		v->short_frame = apple_h11p_vrr_charge(v, started ? !v->parity : v->parity,
						       v->n_max) != v->n_max;
		if (v->short_frame)
			n = v->n_min;
		n = min(max(n, 1U), v->n_max);
		break;
	}
	apple_h11p_vrr_write_idle(h11p, n);
	v->w2 = v->w1;
	v->w1 = n;
	if (started) {
		/* the frame that shows what was written here is running */
		v->n_cur = 0;
		v->next_start = v->idle_start;
		v->frame++;
		v->st.frames++;
	} else {
		v->n_cur = max(n, 1U);
		v->next_start = ktime_add_ns(v->idle_start, (u64)v->n_cur * v->sf_ns);
		hrtimer_start(&v->vbl_timer, v->next_start, HRTIMER_MODE_ABS);
		if (v->strategy == H11P_VRR_SUBFRAME && !wrote)
			apple_h11p_vrr_arm_step(h11p);
	}
	spin_unlock_irqrestore(&h11p->drm.event_lock, flags);

	if (late)
		apple_h11p_vrr_frame_start(h11p);
	if (started)
		apple_h11p_vrr_frame_start(h11p);
	return true;
}

static irqreturn_t apple_h11p_irq(int irq, void *data)
{
	struct apple_h11p *h11p = data;
	bool sf = apple_h11p_vrr_sf_event(h11p);
	/* bit 0 is not an event: iOS never clears it */
	u32 status = readl(h11p->read + IRQ_STATUS) & ~1;

	if (!status)
		return sf ? IRQ_HANDLED : IRQ_NONE;
	writel(status, h11p->write + IRQ_STATUS);
	if (status & IRQ_VBLANK) {
		struct drm_crtc *crtc = &h11p->pipe.crtc;
		bool restored = false;
		unsigned long flags;

		if (READ_ONCE(h11p->vrr.active) && apple_h11p_vrr_irq(h11p))
			return IRQ_HANDLED;

		drm_crtc_handle_vblank(crtc);
		spin_lock_irqsave(&h11p->drm.event_lock, flags);
		/* back from VRR: the fixed rate, now that the blank has begun */
		if (h11p->vrr.restore && !h11p->vrr.active) {
			writel(h11p->vrr.fixed_idle, h11p->write + VFTG_IDLE_SUBFRAMES);
			h11p->vrr.n_hw = h11p->vrr.fixed_idle;
			WRITE_ONCE(h11p->vrr.restore, false);
			restored = true;
		}
		if (h11p->flip_pending) {
			apple_h11p_write_flip(h11p, h11p->next_surface,
					      h11p->next_stride,
					      h11p->next_format);
			h11p->flip_pending = false;
		}
		if (h11p->held_event && --h11p->held_count == 0) {
			drm_crtc_send_vblank_event(crtc, h11p->held_event);
			h11p->held_event = NULL;
			drm_crtc_vblank_put(crtc);
		}
		spin_unlock_irqrestore(&h11p->drm.event_lock, flags);
		if (restored)
			apple_h11p_vblank_mask(h11p);
	}
	return IRQ_HANDLED;
}

/*
 * A blank screen still has the pipe fetching the whole framebuffer 60 times a
 * second. Stopping the plane saves about 140 mW with the screen off.
 */
/* sRGB to linear */
static const u32 apple_h11p_srgb_degamma[GP_DEGAMMA_ENTRIES] = {
	0x0000000, 0x00009e8, 0x00013d0, 0x0001db9, 0x00027a1, 0x0003189,
	0x0003b71, 0x000455a, 0x0004f42, 0x000592a, 0x0006312, 0x0006cfa,
	0x00076e3, 0x00080cb, 0x0008ab3, 0x000949b, 0x0009e84, 0x000a86c,
	0x000b254, 0x000bc3c, 0x000c624, 0x000d01c, 0x000da6a, 0x000e503,
	0x000efe7, 0x000fb17, 0x0010693, 0x001125d, 0x0011e74, 0x0012ad9,
	0x001378c, 0x001448f, 0x00151e2, 0x0015f85, 0x0016d78, 0x0017bbe,
	0x0018a55, 0x001993e, 0x001a87a, 0x001b80a, 0x001c7ee, 0x001d826,
	0x001e8b3, 0x001f995, 0x0020acd, 0x0021c5c, 0x0022e42, 0x002407e,
	0x0025313, 0x0026600, 0x0027945, 0x0028ce4, 0x002a0dc, 0x002b52e,
	0x002c9db, 0x002dee3, 0x002f446, 0x0030a06, 0x0032021, 0x0033699,
	0x0034d6e, 0x00364a1, 0x0037c32, 0x0039421, 0x003ac6f, 0x003c51c,
	0x003de29, 0x003f796, 0x0041163, 0x0042b92, 0x0044621, 0x0046113,
	0x0047c66, 0x004981c, 0x004b434, 0x004d0b0, 0x004ed90, 0x0050ad3,
	0x005287b, 0x0054688, 0x00564fa, 0x00583d1, 0x005a30f, 0x005c2b2,
	0x005e2bd, 0x006032e, 0x0062407, 0x0064547, 0x00666f0, 0x0068901,
	0x006ab7b, 0x006ce5e, 0x006f1aa, 0x0071561, 0x0073982, 0x0075e0d,
	0x0078303, 0x007a865, 0x007ce32, 0x007f46c, 0x0081b11, 0x0084223,
	0x00869a3, 0x008918f, 0x008b9ea, 0x008e2b2, 0x0090be9, 0x009358e,
	0x0095fa2, 0x0098a26, 0x009b519, 0x009e07d, 0x00a0c50, 0x00a3895,
	0x00a654a, 0x00a9270, 0x00ac008, 0x00aee12, 0x00b1c8f, 0x00b4b7d,
	0x00b7adf, 0x00baab4, 0x00bdafc, 0x00c0bb8, 0x00c3ce8, 0x00c6e8c,
	0x00ca0a5, 0x00cd334, 0x00d0637, 0x00d39b0, 0x00d6d9f, 0x00da204,
	0x00dd6e0, 0x00e0c33, 0x00e41fc, 0x00e783d, 0x00eaef6, 0x00ee627,
	0x00f1dcf, 0x00f55f1, 0x00f8e8b, 0x00fc79f, 0x010012c, 0x0103b32,
	0x01075b3, 0x010b0ae, 0x010ec23, 0x0112814, 0x011647f, 0x011a166,
	0x011dec9, 0x0121ca7, 0x0125b02, 0x01299d9, 0x012d92e, 0x01318ff,
	0x013594d, 0x0139a1a, 0x013db64, 0x0141d2c, 0x0145f73, 0x014a238,
	0x014e57d, 0x0152940, 0x0156d83, 0x015b246, 0x015f789, 0x0163d4d,
	0x0168391, 0x016ca55, 0x017119b, 0x0175962, 0x017a1ab, 0x017ea76,
	0x01833c3, 0x0187d92, 0x018c7e4, 0x01912b9, 0x0195e11, 0x019a9ec,
	0x019f64b, 0x01a432e, 0x01a9096, 0x01ade81, 0x01b2cf2, 0x01b7be7,
	0x01bcb62, 0x01c1b62, 0x01c6be7, 0x01cbcf3, 0x01d0e85, 0x01d609d,
	0x01db33c, 0x01e0662, 0x01e5a0f, 0x01eae43, 0x01f02ff, 0x01f5843,
	0x01fae0f, 0x0200464, 0x0205b41, 0x020b2a7, 0x0210a96, 0x021630e,
	0x021bc10, 0x022159c, 0x0226fb2, 0x022ca52, 0x023257d, 0x0238133,
	0x023dd73, 0x0243a3f, 0x0249796, 0x024f579, 0x02553e8, 0x025b2e3,
	0x026126b, 0x026727f, 0x026d320, 0x027344e, 0x0279609, 0x027f852,
	0x0285b28, 0x028be8d, 0x0292280, 0x0298701, 0x029ec11, 0x02a51b0,
	0x02ab7de, 0x02b1e9c, 0x02b85e9, 0x02bedc5, 0x02c5632, 0x02cbf2f,
	0x02d28bd, 0x02d92db, 0x02dfd8a, 0x02e68ca, 0x02ed49c, 0x02f40ff,
	0x02fadf4, 0x0301b7b, 0x0308994, 0x030f840, 0x031677e, 0x031d74f,
	0x03247b3, 0x032b8ab, 0x0332a36, 0x0339c55, 0x0340f07, 0x034824e,
	0x034f62a, 0x0356a99, 0x035df9e, 0x0365538, 0x036cb66, 0x037422b,
	0x037b985, 0x0383174, 0x038a9fa, 0x0392316, 0x0399cc9, 0x03a1712,
	0x03a91f2, 0x03b0d69, 0x03b8978, 0x03c061e, 0x03c835c, 0x03d0131,
	0x03d7f9f, 0x03dfea5, 0x03e7e44, 0x03efe7b, 0x03f7f4c, 0x04000b5,
	0x04082b8, 0x0410554, 0x041888a, 0x0420c5a, 0x04290c5, 0x04315c9,
	0x0439b68, 0x04421a2, 0x044a877, 0x0452fe7, 0x045b7f2, 0x0464099,
	0x046c9dc, 0x04753ba, 0x047de35, 0x048694c, 0x048f500, 0x0498150,
	0x04a0e3d, 0x04a9bc8, 0x04b29ef, 0x04bb8b4, 0x04c4817, 0x04cd818,
	0x04d68b7, 0x04df9f4, 0x04e8bd0, 0x04f1e4a, 0x04fb163, 0x050451c,
	0x050d973, 0x0516e6a, 0x0520401, 0x0529a37, 0x053310d, 0x053c884,
	0x054609b, 0x054f952, 0x05592ab, 0x0562ca4, 0x056c73e, 0x057627a,
	0x057fe57, 0x0589ad6, 0x05937f7, 0x059d5ba, 0x05a741f, 0x05b1326,
	0x05bb2d1, 0x05c531e, 0x05cf40e, 0x05d95a1, 0x05e37d8, 0x05edab2,
	0x05f7e30, 0x0602252, 0x060c717, 0x0616c82, 0x0621290, 0x062b944,
	0x063609c, 0x0640899, 0x064b13b, 0x0655a83, 0x0660470, 0x066af03,
	0x0675a3c, 0x068061c, 0x068b2a1, 0x0695fcd, 0x06a0d9f, 0x06abc18,
	0x06b6b39, 0x06c1b00, 0x06ccb6f, 0x06d7c85, 0x06e2e43, 0x06ee0a9,
	0x06f93b7, 0x070476d, 0x070fbcb, 0x071b0d2, 0x0726682, 0x0731cdb,
	0x073d3dd, 0x0748b88, 0x07543dd, 0x075fcdb, 0x076b683, 0x07770d5,
	0x0782bd2, 0x078e778, 0x079a3c9, 0x07a60c5, 0x07b1e6b, 0x07bdcbd,
	0x07c9bba, 0x07d5b62, 0x07e1bb5, 0x07edcb5, 0x07f9e60, 0x08060b7,
	0x08123ba, 0x081e76a, 0x082abc7, 0x08370d0, 0x0843686, 0x084fce9,
	0x085c3f9, 0x0868bb7, 0x0875422, 0x0881d3b, 0x088e702, 0x089b176,
	0x08a7c9a, 0x08b486b, 0x08c14eb, 0x08ce21a, 0x08daff8, 0x08e7e85,
	0x08f4dc1, 0x0901dac, 0x090ee47, 0x091bf92, 0x092918c, 0x0936437,
	0x0943792, 0x0950b9d, 0x095e059, 0x096b5c5, 0x0978be3, 0x09862b1,
	0x0993a31, 0x09a1262, 0x09aeb44, 0x09bc4d8, 0x09c9f1e, 0x09d7a16,
	0x09e55c0, 0x09f321d, 0x0a00f2c, 0x0a0ecee, 0x0a1cb62, 0x0a2aa8a,
	0x0a38a64, 0x0a46af2, 0x0a54c34, 0x0a62e29, 0x0a710d2, 0x0a7f42e,
	0x0a8d83f, 0x0a9bd04, 0x0aaa27e, 0x0ab88ac, 0x0ac6f8f, 0x0ad5726,
	0x0ae3f73, 0x0af2875, 0x0b0122c, 0x0b0fc99, 0x0b1e7bc, 0x0b2d394,
	0x0b3c022, 0x0b4ad67, 0x0b59b62, 0x0b68a13, 0x0b7797b, 0x0b86999,
	0x0b95a6f, 0x0ba4bfc, 0x0bb3e3f, 0x0bc313b, 0x0bd24ed, 0x0be1958,
	0x0bf0e7a, 0x0c00455, 0x0c0fae7, 0x0c1f232, 0x0c2ea35, 0x0c3e2f1,
	0x0c4dc66, 0x0c5d693, 0x0c6d17a, 0x0c7cd1a, 0x0c8c973, 0x0c9c686,
	0x0cac453, 0x0cbc2d9, 0x0ccc21a, 0x0cdc214, 0x0cec2c9, 0x0cfc438,
	0x0d0c662, 0x0d1c947, 0x0d2cce6, 0x0d3d141, 0x0d4d656, 0x0d5dc27,
	0x0d6e2b4, 0x0d7e9fc, 0x0d8f200, 0x0d9fac0, 0x0db043c, 0x0dc0e75,
	0x0dd1969, 0x0de251b, 0x0df3189, 0x0e03eb3, 0x0e14c9b, 0x0e25b40,
	0x0e36aa2, 0x0e47ac2, 0x0e58b9f, 0x0e69d3a, 0x0e7af93, 0x0e8c2aa,
	0x0e9d67e, 0x0eaeb12, 0x0ec0063, 0x0ed1674, 0x0ee2d43, 0x0ef44d1,
	0x0f05d1e, 0x0f1762a, 0x0f28ff5, 0x0f3aa80, 0x0f4c5cb, 0x0f5e1d5,
	0x0f6fea0, 0x0f81c2a, 0x0f93a75, 0x0fa597f, 0x0fb794b, 0x0fc99d7,
	0x0fdbb24, 0x0fedd31, 0x1000000, 0x14eed74,
};

/*
 * With every color stage bypassed the panel's light output is linear in the
 * pixel value (measured on the iPad: a 50% checkerboard matches gray 128),
 * so sRGB content looks washed out. Decoding it in the plane fixes that.
 */
static bool degamma = true;

static void apple_h11p_set_degamma(struct apple_h11p *h11p)
{
	int n, i;

	if (!h11p->has_degamma)
		return;

	if (!degamma) {
		writel(GP_BYPASS_ALL, h11p->write + GP_COLOR_BYPASS);
	} else {
		for (n = 0; n < 3; n++)
			for (i = 0; i < GP_DEGAMMA_ENTRIES; i++)
				writel(apple_h11p_srgb_degamma[i],
				       h11p->write + GP_DEGAMMA +
				       n * GP_DEGAMMA_STEP + 4 * i);
		writel(GP_BYPASS_CSC | GP_BYPASS_MATRIX | GP_BYPASS_REGAMMA,
		       h11p->write + GP_COLOR_BYPASS);
	}
	apple_h11p_commit(h11p);
}

/*
 * Read-only at runtime: rewriting the tables from sysfs would race the frame
 * interrupt's commits and the clock gating of the chain. Set it on the
 * kernel command line instead.
 */
module_param(degamma, bool, 0444);
MODULE_PARM_DESC(degamma, "Decode sRGB in the plane on linear panels (default: on)");

static void apple_h11p_scanout(struct apple_h11p *h11p, bool on)
{
	u32 ctrl = readl(h11p->read + GP_CTRL);

	writel(on ? ctrl | GP_CTRL_ENABLE : ctrl & ~GP_CTRL_ENABLE,
	       h11p->write + GP_CTRL);
}

/*
 * ---- panel power ----
 *
 * The panel (timing controller, drivers) is by far the largest consumer
 * left when the screen is dark: about 1.6 W. Its supply is a switch behind
 * the SMC. The pipe and the transmitter keep running while it is off (they
 * need a full cold start otherwise, and a pipe whose output stalls freezes
 * until its domains are cycled), so the transmitter is told that the panel
 * is still plugged; without that it stops taking pixels when the panel's
 * hot plug line drops.
 *
 * When the supply returns the timing controller has forgotten its link
 * configuration. It is written again as the boot loader left it, including
 * the link power management bit without which the link never stays up, then
 * the training patterns are sent by time. The panel supports training
 * without the AUX handshake (DPCD 0x003 bit 6) and reports symbol lock only
 * once the patterns are over, so the status is polled afterwards.
 */
#define TX_SYS_CTL_3	0x608	/* bit 6 hot plug state, bits 5:4 force it */
#define TX_PATTERN	0x688	/* bits 1:0 training pattern, bit 5 scrambling off */

static bool panel_power = true;
module_param(panel_power, bool, 0644);
MODULE_PARM_DESC(panel_power, "Switch the panel supply off while the screen is off");

/* test knobs: wait between the plane-off commit and the supply, leave the plane on */
static unsigned int panel_off_delay_ms = 50;
module_param(panel_off_delay_ms, uint, 0644);
static bool panel_keep_scanout = true;
module_param(panel_keep_scanout, bool, 0644);

/*
 * Bringing the panel back runs inside an atomic commit with the modeset locks
 * held. However the AUX channel misbehaves, it must not take longer than this
 * in total; afterwards every AUX wait gives up at once and the power-on
 * reports a failed link.
 */
#define H11P_PANEL_ON_TIMEOUT_MS	5000

static bool apple_h11p_expired(struct apple_h11p *h11p)
{
	return h11p->aux_deadline && ktime_after(ktime_get(), h11p->aux_deadline);
}

static int apple_h11p_aux_once(struct apple_h11p *h11p, u8 cmd, u32 addr,
			       const u8 *out, u8 *in, int len, u8 *reply)
{
	void __iomem *t = h11p->tx;
	bool rd = cmd & 1;
	u32 sta, ints;
	int i, cnt;

	writel(0x200, t + 0x790);
	if (!rd)
		for (i = 0; i < len; i++)
			writel(out[i], t + 0xc00 + 4 * i);
	writel(len ? (len - 1) & 0xff : 0, t + 0x794);
	writel(addr & 0xff, t + 0x798);
	writel((addr >> 8) & 0xff, t + 0x79c);
	writel(cmd << 4 | ((addr >> 16) & 0xf), t + 0x7a0);
	writel(3, t + 0x3dc);
	writel((readl(t + 0x7a4) & ~2) | (len ? 0 : 2), t + 0x7a4);
	writel(readl(t + 0x7a4) | 1, t + 0x7a4);
	for (i = 0; i < 500 && (readl(t + 0x7a4) & 1) && !apple_h11p_expired(h11p); i++)
		usleep_range(1000, 1200);
	sta = readl(t + 0x780);
	ints = readl(t + 0x3dc);
	*reply = readl(t + 0x78c);
	writel(3, t + 0x3dc);
	if (readl(t + 0x7a4) & 1) {
		writel(readl(t + 0x7a4) & ~1, t + 0x7a4);
		return -ETIMEDOUT;
	}
	if ((sta & 0xf) || (ints & 1))
		return -EIO;
	if (!rd)
		return len;
	cnt = min_t(int, len, readl(t + 0x790) & 0x1ff);
	for (i = 0; i < cnt; i++)
		in[i] = readl(t + 0xc00 + 4 * i);
	return cnt;
}

static int apple_h11p_aux(struct apple_h11p *h11p, u8 cmd, u32 addr,
			  const u8 *out, u8 *in, int len)
{
	int ret = -EIO, k;
	u8 reply = 0;

	for (k = 0; k < 8; k++) {
		if (k && apple_h11p_expired(h11p))
			return -ETIMEDOUT;
		ret = apple_h11p_aux_once(h11p, cmd, addr, out, in, len, &reply);
		if (ret >= 0 && !(reply & 0xf))
			return ret == len ? 0 : -EIO;
		if (ret >= 0)
			ret = -EAGAIN;	/* NACK or DEFER */
		usleep_range(2000, 2500);
	}
	return ret;
}

static int apple_h11p_dpcd_read(struct apple_h11p *h11p, u32 addr, u8 *buf, int n)
{
	return apple_h11p_aux(h11p, 0x9, addr, NULL, buf, n);
}

static int apple_h11p_dpcd_write(struct apple_h11p *h11p, u32 addr, const u8 *buf, int n)
{
	return apple_h11p_aux(h11p, 0x8, addr, buf, NULL, n);
}

static int apple_h11p_dpcd_writeb(struct apple_h11p *h11p, u32 addr, u8 v)
{
	return apple_h11p_dpcd_write(h11p, addr, &v, 1);
}

/* all four lanes locked and aligned, and the panel takes the stream */
static bool apple_h11p_link_ok(struct apple_h11p *h11p)
{
	u8 st[4];

	if (apple_h11p_dpcd_read(h11p, 0x202, st, 4))
		return false;
	return st[0] == 0x77 && st[1] == 0x77 && (st[2] & 1) && (st[3] & 1);
}

/* What the boot loader configured, read once while the link it trained is up. */
static int apple_h11p_panel_snapshot(struct apple_h11p *h11p)
{
	int ret;

	if (!apple_h11p_link_ok(h11p))
		return -ENOLINK;
	ret = apple_h11p_dpcd_read(h11p, 0x100, h11p->dp_link, 2);
	if (!ret)
		ret = apple_h11p_dpcd_read(h11p, 0x107, &h11p->dp_spread, 1);
	if (!ret)
		ret = apple_h11p_dpcd_read(h11p, 0x10a, &h11p->dp_edp, 1);
	if (!ret)
		ret = apple_h11p_dpcd_read(h11p, 0x116, &h11p->dp_alpm, 1);
	if (!ret)
		ret = apple_h11p_dpcd_read(h11p, 0x451, h11p->dp_agile, 3);
	h11p->tx_pattern = readl(h11p->tx + TX_PATTERN) & ~0x2fu;
	return ret;
}

static int apple_h11p_panel_link(struct apple_h11p *h11p)
{
	void __iomem *t = h11p->tx;
	int ret, i;
	u8 v;

	/* the timing controller answers a few milliseconds after its supply is back */
	for (i = 0; i < 100; i++) {
		ret = apple_h11p_dpcd_read(h11p, 0x000, &v, 1);
		if (!ret || apple_h11p_expired(h11p))
			break;
		usleep_range(5000, 6000);
	}
	if (ret)
		return ret;
	ret = apple_h11p_dpcd_writeb(h11p, 0x600, 1);
	if (!ret)
		ret = apple_h11p_dpcd_write(h11p, 0x100, h11p->dp_link, 2);
	if (!ret)
		ret = apple_h11p_dpcd_writeb(h11p, 0x107, h11p->dp_spread);
	if (!ret)
		ret = apple_h11p_dpcd_writeb(h11p, 0x10a, h11p->dp_edp);
	if (!ret)
		ret = apple_h11p_dpcd_writeb(h11p, 0x116, h11p->dp_alpm);
	if (!ret)
		ret = apple_h11p_dpcd_writeb(h11p, 0x451, h11p->dp_agile[0]);
	if (!ret)
		ret = apple_h11p_dpcd_writeb(h11p, 0x453, h11p->dp_agile[2]);
	if (ret)
		return ret;
	writel(h11p->tx_pattern | 0x21, t + TX_PATTERN);
	usleep_range(2000, 2500);
	writel(h11p->tx_pattern | 0x22, t + TX_PATTERN);
	usleep_range(2000, 2500);
	writel(h11p->tx_pattern, t + TX_PATTERN);
	for (i = 0; i < 40; i++) {
		usleep_range(10000, 11000);
		if (apple_h11p_link_ok(h11p))
			return 0;
		if (apple_h11p_expired(h11p))
			return -ETIMEDOUT;
	}
	return -ENOLINK;
}

/*
 * With the panel off nothing needs the pipe or the transmitter, and they
 * draw another 0.25 W. Their power states are set to "clock gated", not
 * "power gated": everything keeps its registers and tables (several of
 * which cannot be read back to be restored) and the pipe simply carries on
 * when the clocks return. Only the transmitter's serializer has to be reset
 * then, otherwise the link never trains. No register of the chain may be
 * touched while it is gated.
 */
static bool panel_gate = true;
module_param(panel_gate, bool, 0644);
MODULE_PARM_DESC(panel_gate, "Clock gate the display chain while the panel is off");

/*
 * Gating waits a moment after the screen went dark, so that a quick off/on
 * does not stop and restart the chain, and pauses after each state.
 */
static unsigned int gate_delay_ms = 1500;
module_param(gate_delay_ms, uint, 0644);
static unsigned int gate_step_ms = 20;
module_param(gate_step_ms, uint, 0644);

/* the two above, bounded: a mistyped value must not stall commits or suspend */
static unsigned int apple_h11p_gate_delay_ms(void)
{
	return min(READ_ONCE(gate_delay_ms), 10000U);
}

static unsigned int apple_h11p_gate_step_ms(void)
{
	return min(READ_ONCE(gate_step_ms), 1000U);
}

static void apple_h11p_unmap(void *p)
{
	iounmap((void __iomem *)p);
}

/* front end, back end, transmitter, layer 0, layer 1, post processing; parents first */
#define H11P_PS_COUNT	6

static void apple_h11p_ps_set(struct apple_h11p *h11p, int idx, u32 state)
{
	void __iomem *a = h11p->ps + 8 * idx;
	int i;

	writel((readl(a) & ~0xfu) | state, a);
	for (i = 0; i < 200 && ((readl(a) >> 4) & 0xf) != state; i++)
		usleep_range(500, 600);
	if (((readl(a) >> 4) & 0xf) != state)
		dev_warn(h11p->drm.dev, "power state %d stays at %08x\n", idx, readl(a));
	if (apple_h11p_gate_step_ms())
		msleep(apple_h11p_gate_step_ms());
}

/*
 * The chain may only lose its clocks at rest. If the timing generator still
 * runs, the pipe underruns in the middle of a frame and the transmitter
 * loses its video input; the link trains afterwards and the frame counter
 * runs, but the panel shows stripes until the next boot. The order is the one
 * the vendor driver uses before it powers the chain down: the transmitter
 * stops taking video, then the timing generator stops.
 */
#define TX_VIDEO_CTL_1	0x020	/* bit 7 video enable */
#define TX_ALPM_CTL_1	0x110	/* bits 6:4 link power management on */
#define TX_INT_STA_1	0x3c4	/* bit 4 line sync missing, write 1 to clear */
#define TX_INT_MASK_1	0x3e0
#define VFTG_CTRL	0x48024	/* 31 enable, 30 running, 29 set with enable, 15 update strobe */

static void apple_h11p_vftg(struct apple_h11p *h11p, bool on)
{
	u32 v = readl(h11p->read + VFTG_CTRL) & 0xffff3fff;

	v = on ? v | 0xa0000000 : v & 0x7fffffff;
	writel(v | 0x8000, h11p->write + VFTG_CTRL);
	if (readl_poll_timeout(h11p->read + VFTG_CTRL, v, !(v & 0x8000), 500, 50000) ||
	    (!on && readl_poll_timeout(h11p->read + VFTG_CTRL, v, !(v & BIT(30)), 500, 50000)))
		dev_warn(h11p->drm.dev, "timing generator did not %s (%08x)\n", on ? "start" : "stop", v);
}

static void apple_h11p_video_stop(struct apple_h11p *h11p)
{
	writel(readl(h11p->tx + TX_INT_MASK_1) & ~0x10u, h11p->tx + TX_INT_MASK_1);
	writel(readl(h11p->tx + TX_SYS_CTL_3) & ~2u, h11p->tx + TX_SYS_CTL_3);
	writel(readl(h11p->tx + TX_VIDEO_CTL_1) & ~0x80u, h11p->tx + TX_VIDEO_CTL_1);
	apple_h11p_vftg(h11p, false);
}

static void apple_h11p_video_start(struct apple_h11p *h11p)
{
	static const u16 alpm[] = { 0x120, 0x124, 0x130, 0x154, 0x114 };
	u32 ctl = readl(h11p->tx + TX_ALPM_CTL_1);
	int i;

	/*
	 * The serializer reset puts the transmitter's copies of the link power
	 * management timings (0x158, 0x15c) back to their defaults. They are
	 * taken over again when the function is switched on; with the defaults
	 * the panel shows stripes although the link is up.
	 */
	writel((ctl & ~0xf0u) | 0x80, h11p->tx + TX_ALPM_CTL_1);
	msleep(20);
	for (i = 0; i < ARRAY_SIZE(alpm); i++)
		writel(readl(h11p->tx + alpm[i]), h11p->tx + alpm[i]);
	writel(ctl, h11p->tx + TX_ALPM_CTL_1);
	msleep(20);
	apple_h11p_vftg(h11p, true);
	writel(0x10, h11p->tx + TX_INT_STA_1);
	writel(readl(h11p->tx + TX_INT_MASK_1) | 0x10, h11p->tx + TX_INT_MASK_1);
	writel(readl(h11p->tx + TX_VIDEO_CTL_1) | 0x80, h11p->tx + TX_VIDEO_CTL_1);
	writel(readl(h11p->tx + TX_SYS_CTL_3) | 2, h11p->tx + TX_SYS_CTL_3);
}

static void apple_h11p_gate(struct apple_h11p *h11p)
{
	int i;

	if (!h11p->ps || !panel_gate || h11p->gated)
		return;
	disable_irq(h11p->irq);
	h11p->gated = true;
	apple_h11p_video_stop(h11p);
	for (i = H11P_PS_COUNT - 1; i >= 0; i--)
		apple_h11p_ps_set(h11p, i, 4);
}

static void apple_h11p_ungate(struct apple_h11p *h11p)
{
	int i;

	if (!h11p->gated)
		return;
	for (i = 0; i < H11P_PS_COUNT; i++)
		apple_h11p_ps_set(h11p, i, 0xf);
	msleep(20);
	writel(readl(h11p->tx + 0x18) | 2, h11p->tx + 0x18);
	usleep_range(1000, 1200);
	writel(readl(h11p->tx + 0x18) & ~2u, h11p->tx + 0x18);
	usleep_range(1000, 1200);
	apple_h11p_video_start(h11p);
	h11p->gated = false;
	enable_irq(h11p->irq);
}

static void apple_h11p_gate_work(struct work_struct *work)
{
	struct apple_h11p *h11p = container_of(to_delayed_work(work), struct apple_h11p, gate_work);

	apple_h11p_gate(h11p);
}

static void apple_h11p_panel_off(struct apple_h11p *h11p)
{
	if (!h11p->panel_supply || !panel_power || h11p->panel_is_off)
		return;
	writel(readl(h11p->tx + TX_SYS_CTL_3) | 0x30, h11p->tx + TX_SYS_CTL_3);
	gpiod_set_value_cansleep(h11p->panel_supply, 0);
	h11p->panel_off_time = ktime_get();
	h11p->panel_is_off = true;
	if (h11p->ps && panel_gate)
		schedule_delayed_work(&h11p->gate_work,
				      msecs_to_jiffies(apple_h11p_gate_delay_ms()));
}

static void apple_h11p_panel_on(struct apple_h11p *h11p)
{
	ktime_t t0;
	int ret = 0, try;
	s64 off;

	if (!h11p->panel_is_off)
		return;
	h11p->aux_deadline = ktime_add_ms(ktime_get(), H11P_PANEL_ON_TIMEOUT_MS);
	cancel_delayed_work_sync(&h11p->gate_work);
	apple_h11p_ungate(h11p);
	for (try = 0; try < 3; try++) {
		/* out of time: report the last failure, the supply is switched on below */
		if (try && apple_h11p_expired(h11p))
			break;
		/* the supply has to be off for half a second before it may return */
		off = ktime_ms_delta(ktime_get(), h11p->panel_off_time);
		if (off < 500)
			msleep(500 - off);
		gpiod_set_value_cansleep(h11p->panel_supply, 1);
		t0 = ktime_get();
		ret = apple_h11p_panel_link(h11p);
		if (!ret) {
			dev_dbg(h11p->drm.dev, "panel link up %lld ms after its supply (try %d)\n",
				ktime_ms_delta(ktime_get(), t0), try);
			break;
		}
		dev_warn(h11p->drm.dev, "panel link did not come up (%d), try %d\n", ret, try);
		gpiod_set_value_cansleep(h11p->panel_supply, 0);
		h11p->panel_off_time = ktime_get();
	}
	if (ret)	/* leave it powered: a later training attempt may still work */
		gpiod_set_value_cansleep(h11p->panel_supply, 1);
	h11p->aux_deadline = 0;
	h11p->panel_is_off = false;
}

/*
 * For unbind and reboot: whoever drives the display next (a rebound driver,
 * a kexec'd kernel) must not find the chain clock gated, the panel without
 * supply or the interrupt disabled. Ungating also re-enables the interrupt.
 */
static void apple_h11p_restore_chain(struct apple_h11p *h11p)
{
	cancel_delayed_work_sync(&h11p->gate_work);
	apple_h11p_panel_on(h11p);
}

/* The tables and the bypass word stay as they are while the plane is off; this is for testing only. */
static bool degamma_on_enable;
module_param(degamma_on_enable, bool, 0644);

static void apple_h11p_pipe_enable(struct drm_simple_display_pipe *pipe,
				   struct drm_crtc_state *crtc_state,
				   struct drm_plane_state *plane_state)
{
	struct apple_h11p *h11p = to_h11p(pipe->crtc.dev);

	u32 surface = h11p->live_surface, stride = h11p->live_stride;
	u32 format = h11p->live_format;

	if (plane_state && plane_state->fb) {
		surface = lower_32_bits(drm_fb_dma_get_gem_addr(plane_state->fb, plane_state, 0));
		stride = plane_state->fb->pitches[0];
		format = plane_state->fb->format->format == DRM_FORMAT_XRGB2101010 ?
			 GP_FORMAT_XRGB2101010 : GP_FORMAT_XRGB8888;
	}
	apple_h11p_panel_on(h11p);
	/* plane on and what it shows in a single commit, a frame after the last one */
	apple_h11p_commit_gap(h11p);
	if (degamma_on_enable) {
		apple_h11p_set_degamma(h11p);
		apple_h11p_commit_gap(h11p);
	}
	apple_h11p_scanout(h11p, true);
	if (plane_state && plane_state->fb)
		apple_h11p_write_flip(h11p, surface, stride, format);
	else
		apple_h11p_commit(h11p);
	/* the frame interrupt may commit a flip as soon as vblank is on */
	apple_h11p_commit_gap(h11p);
	drm_panel_enable(h11p->panel);
	backlight_enable(h11p->backlight);
	drm_crtc_vblank_on(&pipe->crtc);
	apple_h11p_send_event(pipe);
	apple_h11p_vrr_set(h11p, crtc_state->vrr_enabled);
}

/*
 * Turning the panel off is what makes the screen go dark when the compositor
 * blanks it. Without it the last frame stays lit and the phone looks frozen.
 */
static void apple_h11p_pipe_disable(struct drm_simple_display_pipe *pipe)
{
	struct apple_h11p *h11p = to_h11p(pipe->crtc.dev);

	/* a VRR event whose flip is not written yet becomes held_event, sent below */
	apple_h11p_vrr_set(h11p, false);
	spin_lock_irq(&h11p->drm.event_lock);
	h11p->flip_pending = false;
	if (h11p->held_event) {
		drm_crtc_send_vblank_event(&pipe->crtc, h11p->held_event);
		h11p->held_event = NULL;
		drm_crtc_vblank_put(&pipe->crtc);
	}
	spin_unlock_irq(&h11p->drm.event_lock);
	drm_crtc_vblank_off(&pipe->crtc);
	backlight_disable(h11p->backlight);
	drm_panel_disable(h11p->panel);
	/* the frame interrupt may just have committed a flip */
	apple_h11p_commit_gap(h11p);
	if (!(panel_keep_scanout && h11p->panel_supply && panel_power)) {
		apple_h11p_scanout(h11p, false);
		apple_h11p_commit(h11p);
	}
	/* only where the supply is really switched below */
	if (h11p->panel_supply && panel_power && panel_off_delay_ms)
		msleep(min(READ_ONCE(panel_off_delay_ms), 1000U));
	apple_h11p_panel_off(h11p);
}

static void apple_h11p_pipe_update(struct drm_simple_display_pipe *pipe,
				   struct drm_plane_state *old_state)
{
	struct apple_h11p *h11p = to_h11p(pipe->crtc.dev);

	struct drm_plane_state *state = pipe->plane.state;
	struct drm_crtc *crtc = &pipe->crtc;
	unsigned long flags;

	/* nothing may touch the chain once it is (about to be) gated; enable writes the buffer */
	if (h11p->gated || h11p->panel_is_off) {
		apple_h11p_send_event(pipe);
		return;
	}

	/* VRR follows the CRTC's VRR_ENABLED, which commits it with a plane update */
	apple_h11p_vrr_set(h11p, crtc->state->active && crtc->state->vrr_enabled);
	if (READ_ONCE(h11p->vrr.active) && state && state->fb && crtc->state->active &&
	    apple_h11p_vrr_update(h11p, state))
		return;

	/*
	 * Hand the flip to the frame interrupt, which writes it and sends the
	 * event. Without a running vblank, or with the previous event still
	 * held, fall back to writing now.
	 */
	if (flip_in_irq && state && state->fb && crtc->state->active &&
	    drm_crtc_vblank_get(crtc) == 0) {
		spin_lock_irqsave(&h11p->drm.event_lock, flags);
		if (!h11p->held_event) {
			h11p->next_surface = lower_32_bits(
				drm_fb_dma_get_gem_addr(state->fb, state, 0));
			h11p->next_stride = state->fb->pitches[0];
			h11p->next_format =
				state->fb->format->format == DRM_FORMAT_XRGB2101010 ?
				GP_FORMAT_XRGB2101010 : GP_FORMAT_XRGB8888;
			h11p->flip_pending =
				h11p->next_surface != h11p->live_surface ||
				h11p->next_stride != h11p->live_stride ||
				h11p->next_format != h11p->live_format;
			if (crtc->state->event) {
				h11p->held_event = crtc->state->event;
				h11p->held_count = apple_h11p_flip_delay();
				crtc->state->event = NULL;
				spin_unlock_irqrestore(&h11p->drm.event_lock, flags);
				return;
			}
			spin_unlock_irqrestore(&h11p->drm.event_lock, flags);
			drm_crtc_vblank_put(crtc);
			return;
		}
		spin_unlock_irqrestore(&h11p->drm.event_lock, flags);
		drm_crtc_vblank_put(crtc);
	}

	apple_h11p_flip(h11p, pipe->plane.state);
	apple_h11p_send_event(pipe);
}

static int apple_h11p_pipe_check(struct drm_simple_display_pipe *pipe,
				 struct drm_plane_state *plane_state,
				 struct drm_crtc_state *crtc_state)
{
	struct apple_h11p *h11p = to_h11p(pipe->crtc.dev);
	struct drm_framebuffer *fb = plane_state->fb;
	dma_addr_t addr;

	if (!fb)
		return 0;

	addr = drm_fb_dma_get_gem_addr(fb, plane_state, 0);

	/*
	 * Whatever supplies the high bits is set for the window iBoot's own
	 * framebuffer lives in, so a buffer outside it would be fetched from
	 * the wrong place entirely.
	 */
	if ((addr >> 32) != (h11p->surface_hi))
		return -EINVAL;
	if (!IS_ALIGNED(addr, GP_SURFACE_ALIGN))
		return -EINVAL;
	if (!IS_ALIGNED(fb->pitches[0], GP_SURFACE_ALIGN))
		return -EINVAL;

	return 0;
}

static const struct drm_simple_display_pipe_funcs apple_h11p_pipe_funcs = {
	.enable = apple_h11p_pipe_enable,
	.disable = apple_h11p_pipe_disable,
	.update = apple_h11p_pipe_update,
	.check = apple_h11p_pipe_check,
	.enable_vblank = apple_h11p_enable_vblank,
	.disable_vblank = apple_h11p_disable_vblank,
	/*
	 * No .prepare_fb: the default waits on the implicit fence, which is
	 * all a contiguous buffer the hardware scans directly needs.
	 */
};

static const u32 apple_h11p_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_XRGB2101010,
};

static const struct drm_mode_config_funcs apple_h11p_mode_config_funcs = {
	/*
	 * The dirty variant is load bearing even though the hardware scans
	 * this buffer directly: fbdev renders into a shadow and only the
	 * damage path copies it across. Without it the console draws into
	 * nothing and the panel stays black.
	 */
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

/*
 * The default dumb buffer pitch is the line length with no rounding, and this
 * hardware wants it aligned like the addresses are.
 */
static int apple_h11p_dumb_create(struct drm_file *file_priv,
				  struct drm_device *drm,
				  struct drm_mode_create_dumb *args)
{
	args->pitch = ALIGN(DIV_ROUND_UP(args->width * args->bpp, 8),
			    GP_SURFACE_ALIGN);
	args->size = args->pitch * args->height;

	return drm_gem_dma_dumb_create_internal(file_priv, drm, args);
}

/*
 * Without this the driver has no fops, and drm_fbdev_dma_fb_open() goes
 * straight through driver->fops->owner and oopses the moment anything opens
 * the framebuffer. fbcon does exactly that when it binds, which is why every
 * boot that took the console died there.
 */
DEFINE_DRM_GEM_DMA_FOPS(apple_h11p_fops);

#ifdef CONFIG_DEBUG_FS
/* refresh rate in mHz of a frame with n idle subframes */
static u32 apple_h11p_vrr_mhz(struct apple_h11p_vrr *v, unsigned int n)
{
	return div64_u64(1000ULL * NSEC_PER_SEC, (u64)(v->active_sf + n) * v->sf_ns);
}

static int apple_h11p_vrr_state_show(struct seq_file *m, void *unused)
{
	struct apple_h11p *h11p = m->private;
	struct apple_h11p_vrr *v = &h11p->vrr;
	struct apple_h11p_vrr_stats st;
	unsigned int strategy, latch, n_min, n_max, n_cur, n_hw, cadence, limit, i;
	bool active, sf_on;
	int charge;
	u64 frame;

	if (!v->usable) {
		seq_puts(m, "not usable on this pipe (see the kernel log)\n");
		return 0;
	}
	spin_lock_irq(&h11p->drm.event_lock);
	active = v->active;
	strategy = v->strategy;
	latch = v->latch;
	n_min = v->n_min;
	n_max = v->n_max;
	n_cur = v->n_cur;
	n_hw = v->n_hw;
	cadence = v->cadence_ns;
	sf_on = v->sf_irq_on;
	frame = v->frame;
	charge = v->charge;
	limit = v->charge_limit;
	st = v->st;
	spin_unlock_irq(&h11p->drm.event_lock);

	seq_printf(m, "vrr %d (capable %d), active %d\n", READ_ONCE(vrr),
		   v->usable && READ_ONCE(vrr), active);
	seq_printf(m, "subframe %u ns, %u active, %u lines, subframe irq line %u (%s)\n",
		   v->sf_ns, v->active_sf, v->lines_per_sf, v->sf_line,
		   v->sf_irq >= 0 ? "own interrupt" : "no own interrupt");
	seq_printf(m, "strategy %u, latch %u, idle %u..%u (%u..%u mHz), phase %u us, lead %u us, guard %u us, subframe irq %s\n",
		   strategy, latch, n_min, n_max, apple_h11p_vrr_mhz(v, n_max),
		   apple_h11p_vrr_mhz(v, n_min), v->phase_us, v->lead_us, v->guard_us,
		   sf_on ? "armed" : "off");
	seq_printf(m, "now: idle %u (%u mHz), register %u, flip cadence %u us, frame %llu\n",
		   n_cur, apple_h11p_vrr_mhz(v, n_cur), n_hw, cadence / 1000, frame);
	seq_printf(m, "irqs %llu frames %llu late %llu\n", st.irqs, st.frames, st.late);
	seq_printf(m, "flips: irq %llu cut %llu step %llu, during scan %llu, cut deferred %llu, step too late %llu, extends %llu, subframe events %llu\n",
		   st.flips_irq, st.flips_cut, st.flips_step, st.pre_cut, st.cut_deferred,
		   st.too_late, st.extends, st.sf_events);
	seq_printf(m, "interval matches: live %llu next %llu\n", st.match_live, st.match_next);
	seq_printf(m, "charge %d subframes (limit %u), frames shortened %llu, polarity bit flips %llu\n",
		   charge, limit, st.charge_forced, st.pol_flips);
	seq_puts(m, "interval histogram (subframes: count):");
	for (i = 0; i < ARRAY_SIZE(st.hist); i++)
		if (st.hist[i])
			seq_printf(m, " %u%s:%u", i,
				   i == ARRAY_SIZE(st.hist) - 1 ? "+" : "", st.hist[i]);
	seq_puts(m, "\nlast intervals (us):");
	for (i = 0; i < ARRAY_SIZE(st.last_us); i++)
		seq_printf(m, " %u", st.last_us[(st.last_pos + i) % ARRAY_SIZE(st.last_us)]);
	seq_putc(m, '\n');
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(apple_h11p_vrr_state);

/*
 * Register trace for the open questions, VRR off only. Write "<mode> [ms]
 * [delay_us]": the frame interrupt is held off for up to 200 ms while the
 * interrupt status, the idle count register, the timing generator's
 * interrupt status and the pipe's frame counter are polled, and every change
 * is recorded. Mode 1 also arms the subframe interrupt line meanwhile. Mode 2
 * is the cut test: idle count 8, and delay_us after the second frame event 0
 * is written; the time to the next frame event shows whether and where that
 * cuts the frame. The compositor misses up to 200 ms of vblanks. Read the
 * result back.
 */
static int apple_h11p_trace_run(struct apple_h11p *h11p, unsigned int mode,
				unsigned int ms, unsigned int delay_us)
{
	struct drm_device *drm = &h11p->drm;
	u32 irq, idle, vf, count, last_irq = ~0u, last_idle = ~0u, last_vf = ~0u, last_count = ~0u;
	u32 saved_idle = 0, saved_line = 0, saved_mask = 0, saved_en = 0;
	struct apple_h11p_trace *tr;
	unsigned int len = 0, edges = 0;
	ktime_t t0, now, cut_at = 0;
	bool cut_done = false;
	int ret = 0;

	mutex_lock(&h11p->trace_lock);
	if (!h11p->trace) {
		h11p->trace = drmm_kcalloc(drm, H11P_TRACE_MAX, sizeof(*h11p->trace), GFP_KERNEL);
		if (!h11p->trace) {
			mutex_unlock(&h11p->trace_lock);
			return -ENOMEM;
		}
	}
	tr = h11p->trace;
	/* no commit, so no gating and no flips, while this runs */
	drm_modeset_lock_all(drm);
	/* a nonblocking commit already queued would still run: let it finish first */
	if (h11p->pipe.crtc.state && h11p->pipe.crtc.state->commit) {
		ret = drm_crtc_commit_wait(h11p->pipe.crtc.state->commit);
		if (ret)
			goto out;
	}
	if (!h11p->vrr.lines_per_sf || h11p->gated || h11p->panel_is_off ||
	    READ_ONCE(h11p->vrr.active) || READ_ONCE(h11p->vrr.restore) ||
	    !h11p->pipe.crtc.state || !h11p->pipe.crtc.state->active) {
		ret = -EBUSY;
		goto out;
	}
	disable_irq(h11p->irq);
	if (mode == 1) {
		/* exactly as the firmware arms it */
		saved_line = readl(h11p->read + VFTG_SUBFRAME_LINE);
		saved_mask = readl(h11p->read + VFTG_SUBFRAME_MASK);
		saved_en = readl(h11p->read + VFTG_IRQ_ENABLE);
		writel(min_t(u32, VFTG_FW_SUBFRAME_LINE, h11p->vrr.lines_per_sf - 1),
		       h11p->write + VFTG_SUBFRAME_LINE);
		writel(0xff0000, h11p->write + VFTG_SUBFRAME_MASK);
		writel(VFTG_SUBFRAME_IRQ, h11p->write + VFTG_IRQ_STATUS);
		writel(saved_en | VFTG_SUBFRAME_IRQ, h11p->write + VFTG_IRQ_ENABLE);
	}
	if (mode == 2) {
		saved_idle = readl(h11p->read + VFTG_IDLE_SUBFRAMES) & 0xffff;
		writel(VFTG_IDLE_MAX, h11p->write + VFTG_IDLE_SUBFRAMES);
	}
	writel(VFTG_SUBFRAME_IRQ, h11p->write + VFTG_IRQ_STATUS);
	writel(IRQ_VBLANK | IRQ_FRAME_ALT, h11p->write + IRQ_STATUS);
	t0 = ktime_get();
	do {
		now = ktime_get();
		irq = readl(h11p->read + IRQ_STATUS);
		idle = readl(h11p->read + VFTG_IDLE_SUBFRAMES);
		vf = readl(h11p->read + VFTG_IRQ_STATUS);
		count = readl(h11p->read + PIPE_FRAME_COUNT);
		if ((irq != last_irq || idle != last_idle || vf != last_vf ||
		     count != last_count) && len < H11P_TRACE_MAX)
			tr[len++] = (struct apple_h11p_trace) {
				.t_us = ktime_us_delta(now, t0),
				.irq = irq, .idle = idle, .vftg = vf, .count = count,
			};
		last_irq = irq;
		last_idle = idle;
		last_vf = vf;
		last_count = count;
		/* clear the events, so that the next one shows as a change */
		if (irq & (IRQ_VBLANK | IRQ_FRAME_ALT)) {
			writel(irq & (IRQ_VBLANK | IRQ_FRAME_ALT), h11p->write + IRQ_STATUS);
			if ((irq & IRQ_VBLANK) && ++edges == 2 && mode == 2)
				cut_at = ktime_add_us(now, delay_us);
		}
		if (vf & VFTG_SUBFRAME_IRQ)
			writel(VFTG_SUBFRAME_IRQ, h11p->write + VFTG_IRQ_STATUS);
		if (cut_at && !cut_done && !ktime_before(now, cut_at)) {
			writel(0, h11p->write + VFTG_IDLE_SUBFRAMES);
			cut_done = true;
			if (len < H11P_TRACE_MAX)
				tr[len++] = (struct apple_h11p_trace) {
					.t_us = ktime_us_delta(ktime_get(), t0), .irq = ~0u,
				};
		}
		cpu_relax();
	} while (ktime_us_delta(now, t0) < ms * USEC_PER_MSEC);
	if (mode == 2)
		writel(saved_idle, h11p->write + VFTG_IDLE_SUBFRAMES);
	if (mode == 1) {
		writel(saved_en, h11p->write + VFTG_IRQ_ENABLE);
		writel(saved_line, h11p->write + VFTG_SUBFRAME_LINE);
		writel(saved_mask, h11p->write + VFTG_SUBFRAME_MASK);
	}
	writel(VFTG_SUBFRAME_IRQ, h11p->write + VFTG_IRQ_STATUS);
	writel(IRQ_VBLANK | IRQ_FRAME_ALT, h11p->write + IRQ_STATUS);
	enable_irq(h11p->irq);
	h11p->trace_len = len;
	h11p->trace_mode = mode;
	h11p->trace_delay_us = delay_us;
out:
	drm_modeset_unlock_all(drm);
	mutex_unlock(&h11p->trace_lock);
	return ret;
}

static int apple_h11p_trace_show(struct seq_file *m, void *unused)
{
	struct apple_h11p *h11p = m->private;
	struct apple_h11p_trace *tr;
	u32 last_edge = 0;
	unsigned int i;

	mutex_lock(&h11p->trace_lock);
	tr = h11p->trace;
	seq_printf(m, "# mode %u, delay %u us, %u changes\n", h11p->trace_mode,
		   h11p->trace_delay_us, tr ? h11p->trace_len : 0);
	seq_puts(m, "# t_us irq_status idle_reg vftg_status frame_count [frame event: +us since the last]\n");
	for (i = 0; tr && i < h11p->trace_len; i++) {
		seq_printf(m, "%8u %08x %08x %08x %08x", tr[i].t_us, tr[i].irq, tr[i].idle,
			   tr[i].vftg, tr[i].count);
		if (tr[i].irq == ~0u) {
			seq_puts(m, " cut written");
		} else if (tr[i].irq & IRQ_VBLANK) {
			if (last_edge)
				seq_printf(m, " frame +%u", tr[i].t_us - last_edge);
			last_edge = tr[i].t_us;
		}
		seq_putc(m, '\n');
	}
	mutex_unlock(&h11p->trace_lock);
	return 0;
}

static int apple_h11p_trace_open(struct inode *inode, struct file *file)
{
	return single_open(file, apple_h11p_trace_show, inode->i_private);
}

static ssize_t apple_h11p_trace_write(struct file *file, const char __user *ubuf,
				      size_t len, loff_t *ppos)
{
	struct apple_h11p *h11p = ((struct seq_file *)file->private_data)->private;
	unsigned int mode = 0, ms = 50, delay_us = 0;
	char *buf;
	int ret;

	buf = memdup_user_nul(ubuf, min_t(size_t, len, 63));
	if (IS_ERR(buf))
		return PTR_ERR(buf);
	ret = sscanf(buf, "%u %u %u", &mode, &ms, &delay_us);
	kfree(buf);
	if (ret < 1 || mode > 2)
		return -EINVAL;
	ret = apple_h11p_trace_run(h11p, mode, clamp(ms, 1U, 200U), min(delay_us, 45000U));
	return ret ?: len;
}

static const struct file_operations apple_h11p_trace_fops = {
	.owner = THIS_MODULE,
	.open = apple_h11p_trace_open,
	.read = seq_read,
	.write = apple_h11p_trace_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static void apple_h11p_debugfs_init(struct drm_minor *minor)
{
	struct apple_h11p *h11p = to_h11p(minor->dev);

	debugfs_create_file("vrr_state", 0444, minor->debugfs_root, h11p,
			    &apple_h11p_vrr_state_fops);
	debugfs_create_file("vrr_trace", 0600, minor->debugfs_root, h11p,
			    &apple_h11p_trace_fops);
}
#endif

static const struct drm_driver apple_h11p_driver = {
	.fops = &apple_h11p_fops,
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.name = "apple-h11p",
	.desc = "Apple H11P display pipe",
	.major = 0,
	.minor = 1,
#ifdef CONFIG_DEBUG_FS
	.debugfs_init = apple_h11p_debugfs_init,
#endif
	DRM_FBDEV_DMA_DRIVER_OPS,
	DRM_GEM_DMA_DRIVER_OPS_VMAP_WITH_DUMB_CREATE(apple_h11p_dumb_create),
};

/*
 * Take the mode from the registers iBoot programmed. Only the visible size is
 * real: the blanking and the clock are made up, because nothing here ever
 * programs the timing, and they exist so userspace has a mode to look at.
 */
/*
 * Builds on what iBoot left, so it must run once per boot. The driver is
 * built in, so it does.
 */
static void apple_h11p_boost_color(struct apple_h11p *h11p)
{
	s32 cal[9];
	int r, c, k;

	for (k = 0; k < 9; k++)
		cal[k] = (s16)readl(h11p->read + WPC_MATRIX + 4 * k);

	for (r = 0; r < 3; r++) {
		for (c = 0; c < 3; c++) {
			s32 v = 0;

			for (k = 0; k < 3; k++)
				v += cal[r * 3 + k] * apple_h11p_saturation[k * 3 + c];
			writel((u16)DIV_ROUND_CLOSEST(v, 4096),
			       h11p->write + WPC_MATRIX + 4 * (r * 3 + c));
		}
	}
	writel(1, h11p->write + WPC_LATCH);
}

/*
 * The status bit for the frame interrupt latches whether or not it is enabled,
 * so the refresh rate iBoot set up can be timed before the interrupt is
 * requested: clear it, wait for it, a few times over. T8027 (iPad Pro, 120 Hz
 * panel) is why this is not a constant.
 */
static u32 apple_h11p_measure_refresh(struct apple_h11p *h11p)
{
	ktime_t t0 = 0, t;
	u32 v;
	int i, ret;

	for (i = 0; i < 9; i++) {
		writel(IRQ_VBLANK, h11p->write + IRQ_STATUS);
		ret = readl_poll_timeout(h11p->read + IRQ_STATUS, v,
					 v & IRQ_VBLANK, 50, 100000);
		if (ret)
			return 60;
		t = ktime_get();
		if (i == 0)
			t0 = t;
	}
	t = ktime_sub(t, t0);
	if (!ktime_to_ns(t))
		return 60;
	return DIV_ROUND_CLOSEST_ULL(8ULL * NSEC_PER_SEC, ktime_to_ns(t));
}

static void apple_h11p_read_mode(struct apple_h11p *h11p)
{
	u32 size = readl(h11p->read + GP_DST_SIZE);
	u32 width = size >> 16;
	u32 height = size & 0xffff;

	h11p->mode = (struct drm_display_mode) {
		.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
		.clock = width * height * h11p->refresh / 1000,
		.hdisplay = width,
		.hsync_start = width,
		.hsync_end = width,
		.htotal = width,
		.vdisplay = height,
		.vsync_start = height,
		.vsync_end = height,
		.vtotal = height,
	};

	drm_mode_set_name(&h11p->mode);
}

/*
 * The surface register holds 32 bits and the pipe fetches from a 36 bit
 * address, so the high bits come from somewhere this driver does not program.
 * Rather than assume, take them from the framebuffer iBoot handed over, and
 * check the low half against what the pipe is really fetching. If those two
 * disagree then this reasoning is wrong and scanning out of our own buffer
 * would put the display somewhere unpredictable, so refuse instead.
 */
static int apple_h11p_read_surface_hi(struct apple_h11p *h11p)
{
	struct device_node *fb;
	struct resource res;
	u32 live;
	int ret;

	/*
	 * By compatible, not by path: the loader renames the node to
	 * framebuffer@<address>, so "/chosen/framebuffer" does not match it.
	 */
	fb = of_find_compatible_node(NULL, NULL, "simple-framebuffer");
	if (!fb)
		return -ENODEV;

	ret = of_address_to_resource(fb, 0, &res);
	of_node_put(fb);
	if (ret)
		return ret;

	/*
	 * A loader that keeps a notch out of the framebuffer hands it over
	 * further in than the pipe's own base, never behind it. All this
	 * needs is the high half, which the register cannot hold.
	 */
	live = readl(h11p->read + GP_SURFACE);
	if (lower_32_bits(res.start) < live) {
		drm_err(&h11p->drm,
			"framebuffer %pa is behind the scanout at 0x%08x\n",
			&res.start, live);
		return -ERANGE;
	}

	h11p->surface_hi = upper_32_bits(res.start);

	return 0;
}

/*
 * What VRR needs from the timing generator, read after the fixed idle count
 * is in place and the rate is measured. Anything unexpected leaves VRR off.
 * Optional device tree properties: apple,subframe-duration-nclks (24 MHz
 * ticks, ADT subframe-duration-nclks, default 100040), apple,vrr-range
 * (lowest and highest rate, default 24 120) and an interrupt named
 * "subframe".
 */
static void apple_h11p_vrr_init(struct apple_h11p *h11p, struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	struct apple_h11p_vrr *v = &h11p->vrr;
	u32 nclks = 100040, range[2] = { 24, 120 };
	u64 expect;
	int irq, ret;

	hrtimer_setup(&v->vbl_timer, apple_h11p_vrr_vbl_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_ABS);
	hrtimer_setup(&v->step_timer, apple_h11p_vrr_step_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_ABS);
	v->sf_irq = -ENXIO;
	of_property_read_u32(np, "apple,subframe-duration-nclks", &nclks);
	of_property_read_u32_array(np, "apple,vrr-range", range, 2);
	v->dt_min_hz = clamp(range[0], 1U, 240U);
	v->dt_max_hz = clamp(range[1], v->dt_min_hz, 240U);
	v->sf_ns = div_u64((u64)nclks * NSEC_PER_USEC, 24);
	v->active_sf = (readl(h11p->read + VFTG_ACTIVE_SF) >> 8) & 0xff;
	v->lines_per_sf = readl(h11p->read + VFTG_LINES_PER_SF) & 0xffff;
	v->fixed_idle = readl(h11p->read + VFTG_IDLE_SUBFRAMES) & 0xffff;
	v->n_hw = v->fixed_idle;

	if (!v->active_sf || v->active_sf > 4 || v->fixed_idle > VFTG_IDLE_MAX ||
	    v->sf_ns < 1000000 || v->sf_ns > 20000000 || v->lines_per_sf < 2) {
		dev_info(&pdev->dev, "no VRR: %u active, %u idle, %u lines, %u ns per subframe\n",
			 v->active_sf, v->fixed_idle, v->lines_per_sf, v->sf_ns);
		return;
	}
	/* the measured rate has to be the one this timing gives */
	expect = div64_u64(NSEC_PER_SEC + (u64)(v->active_sf + v->fixed_idle) * v->sf_ns / 2,
			   (u64)(v->active_sf + v->fixed_idle) * v->sf_ns);
	if (abs((int)h11p->refresh - (int)expect) > 2) {
		dev_info(&pdev->dev, "no VRR: %u Hz measured, %llu Hz expected\n",
			 h11p->refresh, expect);
		return;
	}
	irq = platform_get_irq_byname_optional(pdev, "subframe");
	if (irq > 0) {
		ret = devm_request_irq(&pdev->dev, irq, apple_h11p_sf_irq, IRQF_NO_AUTOEN,
				       "apple-h11p-subframe", h11p);
		if (ret)
			dev_warn(&pdev->dev, "subframe interrupt %d: %d\n", irq, ret);
		else
			v->sf_irq = irq;
	}
	v->usable = true;
}

/*
 * Leaving for good (remove, shutdown): the fixed idle count goes back now,
 * there may be no frame interrupt left to do it. Whoever takes the display
 * over next expects the rate the firmware set.
 */
static void apple_h11p_vrr_restore_now(struct apple_h11p *h11p)
{
	struct apple_h11p_vrr *v = &h11p->vrr;
	unsigned long flags;

	spin_lock_irqsave(&h11p->drm.event_lock, flags);
	if (v->usable && !v->active && v->n_hw != v->fixed_idle) {
		writel(v->fixed_idle, h11p->write + VFTG_IDLE_SUBFRAMES);
		v->n_hw = v->fixed_idle;
	}
	WRITE_ONCE(v->restore, false);
	spin_unlock_irqrestore(&h11p->drm.event_lock, flags);
}

static const struct dev_pm_domain_attach_data apple_h11p_pd_data = {
	.pd_flags = PD_FLAG_DEV_LINK_ON,
};

static int apple_h11p_probe(struct platform_device *pdev)
{
	struct apple_h11p *h11p;
	struct drm_device *drm;
	struct device_node *np;
	u32 idle;
	int ret;

	h11p = devm_drm_dev_alloc(&pdev->dev, &apple_h11p_driver,
				  struct apple_h11p, drm);
	if (IS_ERR(h11p))
		return PTR_ERR(h11p);

	/*
	 * The iPad's eDP panel has no driver: iBoot trains the link and it
	 * stays up, so a pipe without a panel just leaves it alone.
	 */
	np = of_parse_phandle(pdev->dev.of_node, "panel", 0);
	if (np) {
		h11p->panel = of_drm_find_panel(np);
		of_node_put(np);
		if (IS_ERR(h11p->panel))
			return dev_err_probe(&pdev->dev, PTR_ERR(h11p->panel),
					     "no panel\n");
	}

	h11p->backlight = devm_of_find_backlight(&pdev->dev);
	if (IS_ERR(h11p->backlight))
		return dev_err_probe(&pdev->dev, PTR_ERR(h11p->backlight),
				     "no backlight\n");

	drm = &h11p->drm;
	platform_set_drvdata(pdev, h11p);

	h11p->read = devm_platform_ioremap_resource_byname(pdev, "read");
	if (IS_ERR(h11p->read))
		return PTR_ERR(h11p->read);

	h11p->write = devm_platform_ioremap_resource_byname(pdev, "write");
	if (IS_ERR(h11p->write))
		return PTR_ERR(h11p->write);

	/*
	 * Panel power is optional: it needs the transmitter's registers, the
	 * supply switch and a link whose configuration can be read back (done
	 * further down). The switch sits behind the SMC, which may come up after
	 * this driver, so it is taken here, before anything is written and
	 * before simpledrm is removed: a deferral leaves the screen as it is.
	 * Any other error only turns the feature off.
	 */
	if (platform_get_resource_byname(pdev, IORESOURCE_MEM, "dptx")) {
		void __iomem *tx = devm_platform_ioremap_resource_byname(pdev, "dptx");

		if (IS_ERR(tx)) {
			dev_warn(&pdev->dev, "no transmitter registers (%d), no panel power\n",
				 (int)PTR_ERR(tx));
		} else {
			h11p->tx = tx;
			h11p->panel_supply = devm_gpiod_get_optional(&pdev->dev, "panel-supply",
								     GPIOD_OUT_HIGH);
			if (IS_ERR(h11p->panel_supply)) {
				ret = PTR_ERR(h11p->panel_supply);
				h11p->panel_supply = NULL;
				if (ret == -EPROBE_DEFER)
					return dev_err_probe(&pdev->dev, ret, "no panel supply switch\n");
				dev_warn(&pdev->dev, "no panel supply switch (%d), no panel power\n", ret);
			}
		}
	}

	/*
	 * Every disp0 domain is already on, left that way by iBoot, and until
	 * now simpledrm was what kept them there. It goes away further down,
	 * so this has to hold them before that happens, and attaching is not
	 * holding: without PD_FLAG_DEV_LINK_ON the links are made inactive,
	 * nothing ever resumes them because this device never uses runtime
	 * PM, and the domains go off the moment simpledrm lets go. That was
	 * the black panel. simpledrm gets the same effect by adding its links
	 * with DL_FLAG_RPM_ACTIVE itself.
	 */
	ret = devm_pm_domain_attach_list(&pdev->dev, &apple_h11p_pd_data,
					 &h11p->pds);
	if (ret < 0)
		return dev_err_probe(&pdev->dev, ret, "no power domains\n");

	/*
	 * DRAM starts at 0x800000000 on this phone, so a 32 bit mask, which is
	 * what a platform device gets by default, can allocate nothing at all
	 * and every buffer comes back as -ENOMEM. 36 bits covers DRAM, and
	 * since all of it is inside the 0x8 window, every allocation lands
	 * where the pipe's spliced high bits point anyway.
	 */
	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(36));
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "no 36 bit DMA\n");

	/*
	 * On T8027 DRAM crosses from the 0x8 into the 0x9 window, so buffers
	 * must come from a pool inside the window the pipe's high bits point
	 * at. The device tree gives one through memory-region.
	 */
	if (of_property_present(pdev->dev.of_node, "memory-region")) {
		ret = of_reserved_mem_device_init(&pdev->dev);
		if (ret)
			return dev_err_probe(&pdev->dev, ret, "no buffer pool\n");
	}

	ret = apple_h11p_read_surface_hi(h11p);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "cannot tell where the pipe is fetching from\n");

	h11p->has_degamma = of_property_read_bool(pdev->dev.of_node,
						  "apple,linear-panel");
	apple_h11p_set_degamma(h11p);
	if (!of_property_read_u32(pdev->dev.of_node, "apple,idle-subframes",
				  &idle) && idle <= 8) {
		writel(idle, h11p->write + VFTG_IDLE_SUBFRAMES);
		msleep(50);
	}
	h11p->refresh = apple_h11p_measure_refresh(h11p);
	apple_h11p_read_mode(h11p);
	spin_lock_init(&h11p->mask_lock);
	ret = drmm_mutex_init(drm, &h11p->trace_lock);
	if (ret)
		return ret;
	apple_h11p_vrr_init(h11p, pdev);
	if (!of_property_read_bool(pdev->dev.of_node, "apple,no-color-boost"))
		apple_h11p_boost_color(h11p);
	drm_info(drm, "%ux%u@%u, surface high bits 0x%x\n", h11p->mode.hdisplay,
		 h11p->mode.vdisplay, h11p->refresh, h11p->surface_hi);

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	drm->mode_config.min_width = h11p->mode.hdisplay;
	drm->mode_config.max_width = h11p->mode.hdisplay;
	drm->mode_config.min_height = h11p->mode.vdisplay;
	drm->mode_config.max_height = h11p->mode.vdisplay;
	drm->mode_config.funcs = &apple_h11p_mode_config_funcs;

	drm_connector_helper_add(&h11p->connector,
				 &apple_h11p_connector_helper_funcs);
	ret = drm_connector_init(drm, &h11p->connector,
				 &apple_h11p_connector_funcs,
				 h11p->panel ? DRM_MODE_CONNECTOR_DSI :
					       DRM_MODE_CONNECTOR_eDP);
	if (ret)
		return ret;

	ret = drm_connector_attach_vrr_capable_property(&h11p->connector);
	if (ret)
		return ret;
	drm_connector_set_vrr_capable_property(&h11p->connector, h11p->vrr.usable && vrr);

	/*
	 * The 10 bit word iBoot leaves is not plain XRGB2101010 on the iPad:
	 * dark colors come out black, as they would with Apple's extended
	 * range encoding, where black is 384. Offer 8 bit only there.
	 */
	ret = drm_simple_display_pipe_init(drm, &h11p->pipe, &apple_h11p_pipe_funcs,
					   apple_h11p_formats,
					   of_property_read_bool(pdev->dev.of_node,
								 "apple,no-xrgb2101010") ?
					   1 : ARRAY_SIZE(apple_h11p_formats), NULL,
					   &h11p->connector);
	if (ret)
		return ret;

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;

	ret = platform_get_irq(pdev, 0);
	if (ret < 0)
		return ret;
	h11p->irq = ret;
	INIT_DELAYED_WORK(&h11p->gate_work, apple_h11p_gate_work);
	ret = devm_request_irq(&pdev->dev, ret, apple_h11p_irq, 0,
			       dev_name(&pdev->dev), h11p);
	if (ret)
		return ret;

	drm_mode_config_reset(drm);

	/*
	 * simpledrm is on the same framebuffer, so it has to go before this
	 * driver registers or the two of them fight over the screen.
	 */
	ret = aperture_remove_all_conflicting_devices(apple_h11p_driver.name);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "could not take the screen\n");

	/* panel power, see the top of probe: the boot loader's link configuration */
	if (h11p->panel_supply) {
		h11p->aux_deadline = ktime_add_ms(ktime_get(), H11P_PANEL_ON_TIMEOUT_MS);
		ret = apple_h11p_panel_snapshot(h11p);
		h11p->aux_deadline = 0;
		if (ret) {
			dev_warn(&pdev->dev, "panel link not readable (%d), its supply stays on\n", ret);
			h11p->panel_supply = NULL;
		} else {
			struct resource *r = platform_get_resource_byname(pdev, IORESOURCE_MEM, "ps");

			/*
			 * Inside the power manager's register block, so not claimed.
			 * Non-posted like all MMIO of this SoC: a write through a
			 * plain ioremap() hangs the machine.
			 */
			if (r && resource_size(r) >= 8 * H11P_PS_COUNT) {
				h11p->ps = ioremap_np(r->start, resource_size(r));
				if (h11p->ps && devm_add_action_or_reset(&pdev->dev, apple_h11p_unmap,
									  (void *)h11p->ps))
					h11p->ps = NULL;
			}
			dev_info(&pdev->dev, "panel power: link %02x %02x, alpm %02x%s\n",
				 h11p->dp_link[0], h11p->dp_link[1], h11p->dp_alpm,
				 h11p->ps ? ", chain clock gating" : "");
		}
	}

	ret = drm_dev_register(drm, 0);
	if (ret)
		return ret;

	drm_client_setup(drm, NULL);

	return 0;
}

static void apple_h11p_remove(struct platform_device *pdev)
{
	struct apple_h11p *h11p = platform_get_drvdata(pdev);

	drm_dev_unplug(&h11p->drm);
	drm_atomic_helper_shutdown(&h11p->drm);
	/* disabling the pipe stopped VRR; no timer may outlive the device */
	hrtimer_cancel(&h11p->vrr.vbl_timer);
	hrtimer_cancel(&h11p->vrr.step_timer);
	apple_h11p_restore_chain(h11p);
	apple_h11p_vrr_restore_now(h11p);
	/*
	 * The plane may have been left fetching for the panel power path; the
	 * buffers go away with the device, so stop it as a disable without
	 * panel power does.
	 */
	apple_h11p_commit_gap(h11p);
	apple_h11p_scanout(h11p, false);
	apple_h11p_commit(h11p);
}

static void apple_h11p_shutdown(struct platform_device *pdev)
{
	struct apple_h11p *h11p = platform_get_drvdata(pdev);

	/* hand over a chain that is clocked, with the panel powered */
	if (h11p) {
		apple_h11p_vrr_set(h11p, false);
		apple_h11p_restore_chain(h11p);
		apple_h11p_vrr_restore_now(h11p);
	}
}

static int apple_h11p_suspend(struct device *dev)
{
	struct apple_h11p *h11p = dev_get_drvdata(dev);
	int ret = drm_mode_config_helper_suspend(&h11p->drm);

	/* the chain should sleep too: do now what the delayed work would have done later */
	if (!ret && cancel_delayed_work_sync(&h11p->gate_work)) {
		msleep(apple_h11p_gate_delay_ms());
		apple_h11p_gate(h11p);
	}
	return ret;
}

static int apple_h11p_resume(struct device *dev)
{
	struct apple_h11p *h11p = dev_get_drvdata(dev);

	return drm_mode_config_helper_resume(&h11p->drm);
}

static DEFINE_SIMPLE_DEV_PM_OPS(apple_h11p_pm_ops, apple_h11p_suspend, apple_h11p_resume);

static const struct of_device_id apple_h11p_of_table[] = {
	{ .compatible = "apple,t8020-display-pipe" },
	{}
};
MODULE_DEVICE_TABLE(of, apple_h11p_of_table);

static struct platform_driver apple_h11p_platform_driver = {
	.probe = apple_h11p_probe,
	.remove = apple_h11p_remove,
	.shutdown = apple_h11p_shutdown,
	.driver = {
		.name = "apple-h11p",
		.of_match_table = apple_h11p_of_table,
		.pm = pm_sleep_ptr(&apple_h11p_pm_ops),
	},
};
module_platform_driver(apple_h11p_platform_driver);

MODULE_DESCRIPTION("Apple H11P display pipe");
MODULE_LICENSE("GPL");
